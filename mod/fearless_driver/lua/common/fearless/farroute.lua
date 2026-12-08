-- fearless/farroute: BeamNG.Earth's full GPS route as the continuation of
-- the local GPS path (docs/v0.3.4-topspeed-plan.md 3.9, docs/api-notes.md
-- 11b). Pure maths, no game globals: GE passes beamngEarth_api in (tests a
-- fake). GE loads it with require("fearless/farroute").
--
-- On BeamNG.Earth the local routePlanner.path only covers ~1 km around the
-- car, so a 2.6 km window would end there and bind the top speed. The local
-- path stays the truth near the car (z, half-widths); Earth's route only
-- continues it: the local end is projected onto Earth's polyline and the
-- points after it are appended, shifted by the join's lateral offset. Earth's
-- route has no height, so z continues the local end's grade. Any doubt (old
-- API, no route, no join, an error) leaves the local route as it is: a
-- shorter window only lowers the speed.
local M = {}

M.JOIN_TOL = 20        -- m: the local end at most this far from Earth's polyline
M.JOIN_DOT = 0.7       -- direction agreement of the joined Earth segment
M.BACKTRACK = 300      -- m: a later join may fall back at most this far along the route
M.GOAL_NEAR = 50       -- m: a local end at distToTarget ~0 joining Earth's route this near its end (along it) = the real goal
M.FRAME_TOL = 0.5      -- m: point 1 converted again farther than this = new frame
M.MIN_STEP = 1         -- m: appended points closer to the previous one are dropped
M.DIR_MIN = 1          -- m: the local end's direction from a point at least this far back
M.GRADE_LEN = 80       -- m: the local end's grade over this much of its end
M.GRADE_MIN_LEN = 10   -- m: shorter local routes continue flat
M.GRADE_MAX = 0.08
M.ERR_LEN = 80         -- characters of an error kept for the log
-- repair (q110)
M.CAR_TOL = 10         -- m: the car at most this far from the polyline (else repair does nothing)
M.LEG_MIN = 40         -- m: only legs longer than this can be BAD
M.LEG_DEV = 8          -- m: the polyline between a leg's ends departs from it by more than this = BAD
M.REJOIN_TOL = 8       -- m: a later local point this near the polyline ends the replaced stretch
M.ASIDE = 6            -- m: a local path beginning farther than this from the polyline is on another road
M.ASIDE_ARC = 100      -- m: how much of the local path's beginning the aside rule looks at
M.FILL_STEP = 10       -- m: the most between the Earth points that replace a stretch
M.OFF_NEAR = 4         -- m: a rejoin point farther from the polyline needs the local road's own known offset
M.OFF_SAME = 1.5       -- m: offsets this near each other are the same
M.OFF_GROW = 2         -- m: after the rejoin the offset may grow by this (the polyline is simplified to 4 m)
M.FOLLOW = 30          -- m: how far the local path must follow the polyline after a rejoin ...
M.FOLLOW_STEP = 10     -- m: ... looked at this often
M.CORNER = math.cos(math.rad(15)) -- a polyline vertex turning this much is a point of the Earth run
M.CORNER_GAP = 3       -- m: no grid point this near such a vertex
M.CAR_BACK = 60        -- m: the car's progress search window, behind and ahead of the last progress
M.CAR_FWD = 250

local sqrt, max, min, ceil, floor, huge, abs = math.sqrt, math.max, math.min, math.ceil, math.floor, math.huge, math.abs

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- Cache of the current routeVersion: ll = valid {lat, lon} points, xy =
-- their game coordinates ({x, y}) with cumulative 2D arc length s, joinS =
-- the last join's s on this version and frame (the car's progress); repS =
-- the same for repair (q110), kept apart so repair never disturbs joinS.
-- frames counts the conversions (never reset): with the version it names the
-- coordinates of repair's points (q110).
local cache = {}
local rebases = 0
local frames = 0

-- Map or mission change: nothing of the old route is valid.
function M.reset()
  cache = {}
  rebases = 0
end

-- The coordinate frame changed (onBeamNGEarthRebased): reconvert on the next call.
function M.invalidate()
  cache.xy = nil
end

local function errText(e)
  local s = tostring(e)
  if #s > M.ERR_LEN then s = s:sub(1, M.ERR_LEN) end
  return s
end

-- API 1.x with route geometry and the coordinate transform, else a reason.
local function gate(api)
  if type(api) ~= "table" then return "no_api" end
  if type(api.version) ~= "function" or type(api.has) ~= "function" or type(api.gps) ~= "function"
    or type(api.gpsRoute) ~= "function" or type(api.toGame) ~= "function" then return "old_api" end
  local major = api.version()
  if major ~= 1 then return "old_api" end
  if api.has("routeGeometry") ~= true or api.has("transform") ~= true then return "old_api" end
  return nil
end

-- The route's valid {lat, lon} points (arrays, or lat/lon fields).
local function latLons(route)
  local out = {}
  local pts = type(route) == "table" and route.points
  if type(pts) ~= "table" then return out end
  for i = 1, #pts do
    local p = pts[i]
    if type(p) == "table" then
      local lat, lon = p[1] or p.lat, p[2] or p.lon
      if finite(lat) and finite(lon) then out[#out + 1] = {lat, lon} end
    end
  end
  return out
end

local function toXY(api, ll)
  local x, y = api.toGame(ll[1], ll[2], 0)
  if finite(x) and finite(y) then return x, y end
  return nil
end

-- (q110) The arc lengths of the vertices where the polyline turns by CORNER or
-- more, MIN_STEP apart: found once, so every window has the same ones.
local function corners(xy, s)
  local out, ux, uy = {}, nil, nil
  for i = 1, #xy - 1 do
    local l = s[i + 1] - s[i]
    if l > 1e-3 then
      local vx, vy = (xy[i + 1].x - xy[i].x) / l, (xy[i + 1].y - xy[i].y) / l
      if ux and ux * vx + uy * vy <= M.CORNER and s[i] - (out[#out] or -huge) >= M.MIN_STEP then out[#out + 1] = s[i] end
      ux, uy = vx, vy
    end
  end
  return out
end

-- Converts every cached point (a throw goes to the caller's pcall).
local function convert(api)
  local xy, s, prev, first = {}, {}, nil, nil
  for _, ll in ipairs(cache.ll) do
    local x, y = toXY(api, ll)
    if x then
      first = first or ll
      local acc = 0
      if prev then
        local dx, dy = x - prev.x, y - prev.y
        acc = s[#s] + sqrt(dx * dx + dy * dy)
      end
      prev = {x = x, y = y}
      xy[#xy + 1], s[#s + 1] = prev, acc
    end
  end
  -- the frame check reconverts the point that became xy[1]; a new frame
  -- starts the progress anew
  cache.xy, cache.s, cache.first, cache.joinS, cache.repS = xy, s, first, nil, nil
  cache.corners = corners(xy, s)
  frames = frames + 1
end

-- Fetches (only on a new routeVersion) and converts Earth's route. Returns a
-- reason or nil when cache.xy holds at least 2 points.
local function refresh(api)
  local g = api.gps()
  local version = type(g) == "table" and g.routeVersion or nil
  if version == nil then
    cache = {}
    return "no_route"
  end
  if version ~= cache.version or cache.ll == nil then
    -- gpsRoute deep-copies up to 6 000 points: only once per version (a
    -- route still being planned returns nil and is asked again).
    local route = api.gpsRoute()
    cache = {version = version}
    if route == nil then return "no_route" end
    cache.ll = latLons(route)
  end
  if #cache.ll < 2 then return "no_route" end
  if cache.xy then
    -- Frame check: point 1 converted again must land where it did.
    local x, y = toXY(api, cache.first)
    local p = cache.xy[1]
    if not x or (x - p.x) * (x - p.x) + (y - p.y) * (y - p.y) > M.FRAME_TOL * M.FRAME_TOL then
      cache.xy = nil
      rebases = rebases + 1
    end
  end
  if not cache.xy then convert(api) end
  if #cache.xy < 2 then
    cache.xy = nil -- toGame gave no usable points: try again next time
    return "no_route"
  end
  return nil
end

local function dist3(a, b)
  local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
  return sqrt(dx * dx + dy * dy + dz * dz)
end

local function dist2(ax, ay, bx, by)
  local dx, dy = bx - ax, by - ay
  return sqrt(dx * dx + dy * dy)
end

-- The local route's valid points, its 3D length, end E, end direction (2D
-- unit) and grade over its last GRADE_LEN m (clamped).
local function localEnd(route)
  local r = {}
  for i = 1, #route do
    local p = route[i]
    if type(p) == "table" and finite(p.x) and finite(p.y) then
      r[#r + 1] = {x = p.x, y = p.y, z = finite(p.z) and p.z or 0}
    end
  end
  if #r < 2 then return nil end
  local len = 0
  for i = 2, #r do len = len + dist3(r[i - 1], r[i]) end
  local E = r[#r]
  local ux, uy = nil, nil
  for i = #r - 1, 1, -1 do
    local d = dist2(r[i].x, r[i].y, E.x, E.y)
    if d >= M.DIR_MIN then
      ux, uy = (E.x - r[i].x) / d, (E.y - r[i].y) / d
      break
    end
  end
  if not ux then return nil end
  local arc, grade, i = 0, 0, #r
  while i > 1 and arc < M.GRADE_LEN do
    arc = arc + dist2(r[i - 1].x, r[i - 1].y, r[i].x, r[i].y)
    i = i - 1
  end
  if arc >= M.GRADE_MIN_LEN then grade = max(-M.GRADE_MAX, min(M.GRADE_MAX, (E.z - r[i].z) / arc)) end
  return {len = len, E = E, ux = ux, uy = uy, grade = grade}
end

-- Earth's segment the local end joins: nearest within JOIN_TOL with the
-- direction dot >= JOIN_DOT; after a join on this version and frame only
-- candidates at most BACKTRACK m behind it (a route passing near itself:
-- none = no join, never the driven part again). tailS: only candidates at
-- or beyond that s, the backtrack filter aside (the goal test).
local function join(e, tailS)
  local xy, s, E = cache.xy, cache.s, e.E
  local best, bestFwd = nil, nil
  for i = 1, #xy - 1 do
    local a, b = xy[i], xy[i + 1]
    local sx, sy = b.x - a.x, b.y - a.y
    local l = sqrt(sx * sx + sy * sy)
    if l > 1e-3 and (sx * e.ux + sy * e.uy) / l >= M.JOIN_DOT then
      local t = max(0, min(1, ((E.x - a.x) * sx + (E.y - a.y) * sy) / (l * l)))
      local qx, qy = a.x + sx * t, a.y + sy * t
      local d = dist2(qx, qy, E.x, E.y)
      if d <= M.JOIN_TOL then
        local c = {i = i, qx = qx, qy = qy, d = d, s = s[i] + l * t}
        if (not tailS or c.s >= tailS) and (not best or d < best.d) then best = c end
        if cache.joinS and c.s >= cache.joinS - M.BACKTRACK and (not bestFwd or d < bestFwd.d) then bestFwd = c end
      end
    end
  end
  if cache.joinS and not tailS then return bestFwd end
  return best
end

local function extendChecked(route, len, api, info, localGoal)
  local reason = gate(api)
  if reason then return reason end
  reason = refresh(api)
  info.version = cache.version
  if reason then return reason end
  local e = localEnd(route)
  if not e then return "no_join" end
  -- distToTarget ~0 is also the replan transient before addRest: the local
  -- end is the goal only where it joins Earth's route within GOAL_NEAR m of
  -- the destination along it (a route may pass that point earlier, and the
  -- nearest join would skip the stop; mere proximity could be another road)
  if localGoal and join(e, cache.s[#cache.s] - M.GOAL_NEAR) then return "goal" end
  local j = join(e)
  if not j then return "no_join" end
  cache.joinS = j.s
  local out = {}
  for i = 1, #route do out[i] = route[i] end
  local xy, s, E = cache.xy, cache.s, e.E
  local ox, oy = E.x - j.qx, E.y - j.qy
  local total, prev, goal = e.len, E, false
  for k = j.i + 1, #xy do
    local p = {x = xy[k].x + ox, y = xy[k].y + oy, z = E.z + e.grade * (s[k] - j.s)}
    local d = dist3(prev, p)
    if d >= M.MIN_STEP then
      out[#out + 1] = p
      total, prev = total + d, p
    end
    if k == #xy then goal = true end
    if total > len then break end
  end
  info.source, info.far_m, info.join_d, info.goal = "earth", total - e.len, j.d, goal
  info.route = out
  return nil
end

-- route: the local route {x, y, z, hw} from the car's place (fearless/main
-- windowRoute); len: metres the window needs. api: beamngEarth_api or nil.
-- opts.localGoal: the local end's distToTarget says it is the goal.
-- Returns the route (extended when Earth's route continues it) and
-- info = {source = "earth"|"local", reason = nil|"no_api"|"old_api"|
-- "no_route"|"no_join"|"goal"|"error", version, far_m, join_d, rebases,
-- goal, err}. goal: the window reaches Earth's last point, the real
-- destination; reason "goal": Earth's destination is the local end.
-- Appended points have no hw (fearless/window fills it from the last local
-- point).
function M.extend(route, len, api, opts)
  local info = {source = "local"}
  if type(route) ~= "table" then
    info.reason, info.rebases = "no_join", rebases
    return route, info
  end
  local localGoal = type(opts) == "table" and opts.localGoal == true
  local ok, reason = pcall(extendChecked, route, finite(len) and len or 0, api, info, localGoal)
  info.rebases = rebases
  if not ok then
    info.reason, info.err, info.source, info.route = "error", errText(reason), "local", nil
    return route, info
  end
  local out = info.route
  info.route = nil
  if reason then
    info.reason = reason
    return route, info
  end
  return out, info
end

-- repair (q110) ---------------------------------------------------------------

-- The segment (1 .. #xy - 1) holding arc length sv.
local function segIndex(sv)
  local s = cache.s
  local lo, hi = 1, #s - 1
  if sv <= s[1] then return 1 end
  while lo < hi do
    local mid = floor((lo + hi + 1) / 2)
    if s[mid] <= sv then lo = mid else hi = mid - 1 end
  end
  return lo
end

-- The point on the polyline at arc length sv (clamped).
local function pointAt(sv)
  local xy, s = cache.xy, cache.s
  local i = segIndex(sv)
  local l = s[i + 1] - s[i]
  local t = l > 1e-9 and max(0, min(1, (sv - s[i]) / l)) or 0
  local a, b = xy[i], xy[i + 1]
  return a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t
end

-- (q110) The point at arc length s of the polyline the last repair used (nil
-- without one, or s off its ends).
function M.at(s)
  if not (cache.xy and cache.s and #cache.s >= 2 and finite(s)) or s < 0 or s > cache.s[#cache.s] then return nil end
  return pointAt(s)
end

-- (q110) The corners' arc lengths within lo..hi, ascending.
function M.corners(lo, hi)
  local out = {}
  for _, v in ipairs(cache.corners or {}) do
    if v > hi then break end
    if v >= lo then out[#out + 1] = v end
  end
  return out
end

-- Nearest polyline point to (x, y) among the segments holding arc length
-- sLo..sHi: distance and arc length (nil when none). No allocation.
local function nearest(x, y, sLo, sHi)
  local xy, s = cache.xy, cache.s
  local bd, bs = huge, nil
  for i = segIndex(sLo), segIndex(sHi) do
    local l = s[i + 1] - s[i]
    if l > 1e-6 then
      local a, b = xy[i], xy[i + 1]
      local sx, sy = b.x - a.x, b.y - a.y
      local t = max(0, min(1, ((x - a.x) * sx + (y - a.y) * sy) / (l * l)))
      local dx, dy = a.x + sx * t - x, a.y + sy * t - y
      local d2 = dx * dx + dy * dy
      if d2 < bd then bd, bs = d2, s[i] + l * t end
    end
  end
  if not bs then return nil end
  return sqrt(bd), bs
end

-- (q110) As nearest, but of a route passing (x, y) more than once (a loop, out
-- and back) the pass nearest to the expected arc length sExp, not the
-- nearest in space. A pass: the segments in a row within tol, ended by a
-- vertex farther off. ux, uy (optional): only segments in that direction.
local function passAt(x, y, sLo, sHi, tol, sExp, ux, uy)
  local xy, s = cache.xy, cache.s
  local bd, bs, pd, ps = nil, nil, huge, nil
  local function close()
    if ps and (not bs or abs(ps - sExp) < abs(bs - sExp)) then bd, bs = pd, ps end
    pd, ps = huge, nil
  end
  for i = segIndex(sLo), segIndex(sHi) do
    local l = s[i + 1] - s[i]
    if l > 1e-6 then
      local a, b = xy[i], xy[i + 1]
      if dist2(a.x, a.y, x, y) > tol then close() end
      local sx, sy = b.x - a.x, b.y - a.y
      if not ux or (sx * ux + sy * uy) / l >= M.JOIN_DOT then
        local t = max(0, min(1, ((x - a.x) * sx + (y - a.y) * sy) / (l * l)))
        local d = dist2(a.x + sx * t, a.y + sy * t, x, y)
        if d <= tol and d < pd then pd, ps = d, s[i] + l * t end
      end
    end
  end
  close()
  return bd, bs
end

-- (q110) d with the side of the polyline at arc length sv that (x, y) lies on (left +).
local function signed(d, x, y, sv)
  local i = segIndex(sv)
  local a, b = cache.xy[i], cache.xy[i + 1]
  return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x) < 0 and -d or d
end

local function devSeg(px, py, ax, ay, bx, by)
  local sx, sy = bx - ax, by - ay
  local l2 = sx * sx + sy * sy
  local t = 0
  if l2 > 1e-9 then t = max(0, min(1, ((px - ax) * sx + (py - ay) * sy) / l2)) end
  local dx, dy = ax + sx * t - px, ay + sy * t - py
  return sqrt(dx * dx + dy * dy)
end

-- Is the leg a (on the polyline at sa) -> b BAD: the polyline between the
-- ends departs from it by more than LEG_DEV. db, sb: b's distance from the
-- polyline and its arc length there (db = huge: not on it); an end not on
-- it (> JOIN_TOL) or lying behind a: the polyline within the leg's length
-- len from sa is tested, its end point included.
local function legBad(ax, ay, sa, bx, by, db, sb, len)
  local xy, s = cache.xy, cache.s
  local onEnd = db <= M.JOIN_TOL and sb > sa
  local hi = onEnd and sb or sa + len
  if hi > s[#s] then hi = s[#s] end
  local i = segIndex(sa) + 1
  while i <= #s and s[i] < hi do
    if s[i] > sa and devSeg(xy[i].x, xy[i].y, ax, ay, bx, by) > M.LEG_DEV then return true end
    i = i + 1
  end
  local mx, my = pointAt((sa + hi) / 2)
  if devSeg(mx, my, ax, ay, bx, by) > M.LEG_DEV then return true end
  if onEnd then return false end
  local ex, ey = pointAt(hi)
  return devSeg(ex, ey, ax, ay, bx, by) > M.LEG_DEV
end

-- The best polyline segment for the car among segments i0..i1: nearest
-- within CAR_TOL, direction within JOIN_DOT of the car's, arc length >= minS.
local function scanCar(i0, i1, x, y, ux, uy, minS)
  local xy, s = cache.xy, cache.s
  local bd, bs = M.CAR_TOL * M.CAR_TOL, nil
  for i = i0, i1 do
    local l = s[i + 1] - s[i]
    if l > 1e-3 then
      local a, b = xy[i], xy[i + 1]
      local sx, sy = b.x - a.x, b.y - a.y
      if (sx * ux + sy * uy) / l >= M.JOIN_DOT then
        local t = max(0, min(1, ((x - a.x) * sx + (y - a.y) * sy) / (l * l)))
        local dx, dy = a.x + sx * t - x, a.y + sy * t - y
        local d2 = dx * dx + dy * dy
        local cs = s[i] + l * t
        if d2 <= bd and (not minS or cs >= minS) then bd, bs = d2, cs end
      end
    end
  end
  if not bs then return nil end
  return bs, sqrt(bd)
end

-- The car's arc length on the polyline: around the last progress first,
-- then everywhere; only places at most BACKTRACK m behind the progress (a
-- route passing near itself: the driven part is not the car's place).
local function locateCar(car)
  local progress = cache.repS
  local minS = progress and progress - M.BACKTRACK
  if progress then
    local sc, d = scanCar(segIndex(progress - M.CAR_BACK), segIndex(progress + M.CAR_FWD), car.x, car.y, car.ux, car.uy, minS)
    if sc then return sc, d end
  end
  return scanCar(1, #cache.s - 1, car.x, car.y, car.ux, car.uy, minS)
end

local function localArc(route)
  local len = 0
  for i = 2, #route do len = len + dist2(route[i - 1].x, route[i - 1].y, route[i].x, route[i].y) end
  return len
end

local function repairChecked(route, api, car, opts, info)
  local reason = gate(api)
  if reason then return reason end
  reason = refresh(api)
  info.version, info.frame = cache.version, frames
  if reason then return reason end
  if type(car) ~= "table" or not (finite(car.x) and finite(car.y) and finite(car.ux) and finite(car.uy)) then return "no_car" end
  local n = #route
  if n < 1 then return "no_local" end
  for i = 1, n do
    local p = route[i]
    if type(p) ~= "table" or not (finite(p.x) and finite(p.y)) then return "bad_route" end
  end
  local s0, d0 = locateCar(car)
  if not s0 then return "off_route" end
  cache.repS = s0
  info.carS, info.carD = s0, d0

  -- do the local points from j on stay within ASIDE of the polyline for
  -- ASIDE_ARC m (gap: how far the path up to j may lie along the polyline)?
  local function stays(j, gap)
    local arc, prev = 0, route[j]
    for k = j, n do
      local p = route[k]
      arc = arc + dist2(prev.x, prev.y, p.x, p.y)
      prev = p
      if k > j and arc > M.ASIDE_ARC then break end
      local d, sp = nearest(p.x, p.y, s0 - 30, s0 + 2 * (gap + arc) + 100)
      if k > j and sp and sp >= cache.s[#cache.s] - 1 then break end -- (past the polyline's end)
      if d and d > M.ASIDE then return false end
    end
    return true
  end

  -- D: the local path begins on another road: its first point is not at the
  -- car, and its first ASIDE_ARC m do not all run along the polyline
  local why, startIdx, sStart, at
  local p1 = route[1]
  local dcar = dist2(car.x, car.y, p1.x, p1.y)
  if dcar > M.ASIDE then
    if not stays(1, dcar) then why, startIdx, sStart, at = "aside", 0, s0, 0 end
  end

  -- A: the first BAD leg (the car -> point 1 counts when point 1 is away)
  if not why then
    -- the points are projected only where a long leg needs them (a dense
    -- local path costs nothing); ts = the last confirmed place, arcC = the
    -- local arc since it
    local px, py, ps = car.x, car.y, s0
    local ts, arcC, tot = s0, 0, 0
    for k = 1, n do
      local b = route[k]
      local len = dist2(px, py, b.x, b.y)
      if len > M.LEG_MIN then
        if not ps then
          local _, sa = passAt(px, py, ts - 15, ts + 2 * arcC + 100, M.JOIN_TOL, ts + arcC)
          ps = sa
        end
        if ps then
          local db, sb = passAt(b.x, b.y, ps - 15, ps + 2 * len + 100, M.JOIN_TOL, ps + len)
          db = db or huge
          if legBad(px, py, ps, b.x, b.y, db, sb or ps, len) then
            why, startIdx, sStart, at = k == 1 and "first_leg" or "leg", k - 1, ps, tot
            break
          end
          if db <= M.JOIN_TOL and sb >= ps - 15 then ts, arcC, ps = sb, 0, sb else ts, arcC, ps = ps, len, nil end
          tot, px, py = tot + len, b.x, b.y
        else
          arcC, tot, px, py = arcC + len, tot + len, b.x, b.y
        end
      else
        arcC, tot, px, py, ps = arcC + len, tot + len, b.x, b.y, nil
      end
    end
  end
  if not why then return "no_bad" end

  -- (opts.headDrop) the points kept before the stretch are all at the car:
  -- its own place, projected onto the bad leg it is leaving: not kept
  local from = startIdx + 1
  -- the local road's own offset from the polyline: known from a node before the bad leg
  local oRef
  if startIdx >= 2 then
    local p, x, y = route[startIdx], pointAt(sStart)
    oRef = signed(dist2(p.x, p.y, x, y), p.x, p.y, sStart)
  end
  if startIdx >= 1 and type(opts) == "table" and finite(opts.headDrop) and at <= opts.headDrop then
    startIdx, sStart = 0, s0
  end

  -- does the local path from point j (at sj, oj m beside the polyline) run
  -- along the polyline for FOLLOW m (or to either one's end), its offset not
  -- growing; over OFF_NEAR only the road's known offset, and constant (the
  -- other carriageway runs along it too)?
  local function follows(j, sj, oj)
    local far = abs(oj) > M.OFF_NEAR
    if far and not (oRef and abs(oj - oRef) <= M.OFF_SAME) then return false end
    local arc, want, sp = 0, M.FOLLOW_STEP, sj
    for k = j, n - 1 do
      local a, b = route[k], route[k + 1]
      local len = dist2(a.x, a.y, b.x, b.y)
      while len > 1e-6 and want <= arc + len do
        local t = (want - arc) / len
        local x, y = a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t
        local d, sq = nearest(x, y, sp, sp + 3 * M.FOLLOW_STEP)
        if not d or sq >= cache.s[#cache.s] - 1 then return true end
        local o = signed(d, x, y, sq)
        if sq - sp < 0.5 * M.FOLLOW_STEP or abs(o) > abs(oj) + M.OFF_GROW or (far and abs(o - oj) > M.OFF_SAME) then
          return false
        end
        sp, want = sq, want + M.FOLLOW_STEP
        if want > M.FOLLOW then return true end
      end
      arc = arc + len
    end
    return true
  end

  -- the polyline's place beside point j, in the local path's direction there
  -- (none at the local path's end or past the polyline's)
  local function rejoinAt(j, arc, tol)
    local p, ux, uy = route[j], nil, nil
    for k = j + 1, n do
      local l = dist2(p.x, p.y, route[k].x, route[k].y)
      if l >= M.DIR_MIN then
        ux, uy = (route[k].x - p.x) / l, (route[k].y - p.y) / l
        break
      end
    end
    local lo, hi = sStart - 15, sStart + 2 * arc + 150
    local d, sj = passAt(p.x, p.y, lo, hi, tol, sStart + arc, ux, uy)
    if not d and ux then
      d, sj = passAt(p.x, p.y, lo, hi, tol, sStart + arc)
      if d and sj < cache.s[#cache.s] - 1 then d = nil end
    end
    return d, sj
  end

  -- the stretch ends at the first later local point back on the polyline
  -- whose next leg is good and which goes on along it
  local tol = why == "aside" and M.ASIDE or M.REJOIN_TOL
  local rej, sRej
  local prev, arc2 = startIdx >= 1 and route[startIdx] or car, 0
  for j = from, n do
    local pj = route[j]
    arc2 = arc2 + dist2(prev.x, prev.y, pj.x, pj.y)
    prev = pj
    local d, sj = rejoinAt(j, arc2, tol)
    if d and sj > sStart + 1 then
      local good = follows(j, sj, signed(d, pj.x, pj.y, sj)) and (why ~= "aside" or stays(j, dcar + arc2))
      if good and j < n then
        local q = route[j + 1]
        local len = dist2(pj.x, pj.y, q.x, q.y)
        if len > M.LEG_MIN then
          local dq, sq = passAt(q.x, q.y, sj - 15, sj + 2 * len + 100, M.JOIN_TOL, sj + len)
          good = not legBad(pj.x, pj.y, sj, q.x, q.y, dq or huge, sq or sj, len)
        end
      end
      if good then rej, sRej = j, sj break end
    end
  end

  local reach = type(opts) == "table" and finite(opts.len) and opts.len or max(localArc(route), 200)
  local sLast, step = cache.s[#cache.s], M.FILL_STEP
  -- (without a rejoin the run ends on the grid too, or at the route's end)
  local sEnd = rej and sRej or min(ceil((sStart + reach) / step - 1e-6) * step, sLast)
  local total = sEnd - sStart
  if total < 1 then return "no_fill" end
  local z0 = (startIdx >= 1 and route[startIdx] or route[1]).z
  z0 = finite(z0) and z0 or (finite(car.z) and car.z or 0)
  local z1 = rej and finite(route[rej].z) and route[rej].z or z0

  -- the Earth points lie on a fixed grid of the polyline (every FILL_STEP m
  -- of s) and at its corners, so that every window gives the same ones; only
  -- the first (at the car's place) and the route's end are elsewhere
  local out, loc, ss = {}, {}, {}
  for i = 1, startIdx do out[i], loc[i] = route[i], i end
  local nOut, nEarth = startIdx, 0
  local function put(sv)
    local x, y = pointAt(sv)
    nOut, nEarth = nOut + 1, nEarth + 1
    out[nOut], ss[nOut] = {x = x, y = y, z = z0 + (z1 - z0) * (sv - sStart) / total}, sv
  end
  if startIdx == 0 then put(sStart) end
  local function inner(sv) if sv >= sStart + M.MIN_STEP and sv <= sEnd - M.MIN_STEP then put(sv) end end
  local cor, c = M.corners(sStart - M.CORNER_GAP, sEnd + M.CORNER_GAP), 1
  for k = ceil(sStart / step), floor(sEnd / step) do
    while cor[c] and cor[c] <= k * step do
      inner(cor[c])
      c = c + 1
    end
    if not (cor[c - 1] and k * step - cor[c - 1] < M.CORNER_GAP or cor[c] and cor[c] - k * step < M.CORNER_GAP) then
      inner(k * step)
    end
  end
  while cor[c] do
    inner(cor[c])
    c = c + 1
  end
  if not rej then put(sEnd) end
  info.first, info.last = nEarth > 0 and startIdx + 1 or nil, nEarth > 0 and nOut or nil
  local dropped = (rej or n + 1) - 1 - startIdx
  if rej then
    for j = rej, n do nOut = nOut + 1; out[nOut], loc[nOut] = route[j], j end
  end
  info.fixed, info.n, info.dropped, info.at, info.why = true, nEarth, dropped, at, why
  info.loc, info.s, info.rejoin = loc, ss, rej
  info.route = out
  return nil
end

-- (q110) Repairs a local route that leaves the road. route: the local points
-- {x, y, z, hw} from the car's place (windowRoute's out); api:
-- beamngEarth_api or nil; car: {x, y, ux, uy[, z]} (game frame, ux/uy the
-- unit heading); opts.len: metres Earth's line is laid when the local path
-- does not come back (default: the local route's length, >= 200);
-- opts.headDrop: local points within this many m of the car before the bad
-- leg go too (the planner's first point, the car projected onto that leg).
-- Uses the
-- cached polyline (the same single gpsRoute per routeVersion as extend) and
-- its own progress (cache.repS), so extend's joinS is never disturbed.
--
-- Only with the car within CAR_TOL of the polyline, a segment whose
-- direction is within JOIN_DOT of the car's, and at most BACKTRACK m behind
-- the last progress. A leg is BAD when longer than LEG_MIN and Earth's
-- polyline between its ends departs from it by more than LEG_DEV (an end
-- not on the polyline: when the polyline leaves it within the leg's length);
-- the car -> point 1 leg counts when point 1 is away from the car. A local
-- path whose first point is not at the car and whose first ASIDE_ARC m do
-- not all lie within ASIDE of the polyline is on another road: BAD from its
-- first point, short legs too (why "aside"; it is rejoined only where it
-- stays on the polyline for ASIDE_ARC m). From the first bad leg on Earth's
-- points (on a grid every FILL_STEP m of the polyline and at its corners, the first at the
-- car's place when the whole path is bad) replace the local points until a later local point is within
-- REJOIN_TOL (ASIDE for "aside") of the polyline with a good next leg and
-- runs along it for FOLLOW m, its offset not growing (over OFF_NEAR: the
-- offset the local road had before the bad leg, constant; not the other
-- carriageway), else for opts.len. Good local points are kept.
--
-- Returns out, info. Nothing to repair (any doubt: no api, no route, the car
-- off the polyline, no bad leg): out == route (the same table) and info =
-- {fixed = false, n = 0, reason = "no_api"|"old_api"|"no_route"|"no_car"|
-- "no_local"|"bad_route"|"off_route"|"no_bad"|"no_fill"|"error", version,
-- frame, carS, carD, err}; nothing is allocated per polyline point. Repaired:
-- fixed = true, out a new list, in order and aligned with info.loc / info.s:
-- info.loc[i] = the index of the original local point out[i] is (the same
-- table; node arrays follow it), or nil for an Earth point, whose place on
-- the polyline is info.s[i] (metres from its start; with info.version and
-- info.frame it keys a cache; it has x, y, z (the local z interpolated
-- flat-to-rejoin, no hw: the wiring takes terrain heights and centres the
-- run) and no node). info.n = Earth points, info.dropped = local points
-- replaced, info.at = m along the local route from the car to the first bad
-- leg's start, info.why = "first_leg"|"leg"|"aside", info.first / info.last
-- = out indices of the (contiguous) Earth run, info.rejoin = the original
-- index where the local path continues (nil: Earth's line ran to the end),
-- info.carS = the car's place on the polyline.
function M.repair(route, api, car, opts)
  local info = {fixed = false, n = 0}
  if type(route) ~= "table" then
    info.reason = "no_local"
    return route, info
  end
  local ok, reason = pcall(repairChecked, route, api, car, opts, info)
  if not ok then
    info.reason, info.err, info.fixed, info.n = "error", errText(reason), false, 0
    info.route, info.loc, info.s = nil, nil, nil
    return route, info
  end
  local out = info.route
  info.route = nil
  if reason then
    info.reason = reason
    return route, info
  end
  return out, info
end

return M
