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

local sqrt, max, min = math.sqrt, math.max, math.min

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- Cache of the current routeVersion: ll = valid {lat, lon} points, xy =
-- their game coordinates ({x, y}) with cumulative 2D arc length s, joinS =
-- the last join's s on this version and frame (the car's progress).
local cache = {}
local rebases = 0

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
  cache.xy, cache.s, cache.first, cache.joinS = xy, s, first, nil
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

return M
