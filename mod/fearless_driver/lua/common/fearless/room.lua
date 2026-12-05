-- fearless/room: the profiling space check, pure (no game API;
-- docs/v0.3.7-profiling-plan.md 3.2 with 10.7 overriding its corridors;
-- docs/briefs/task-9.3-design.md 1). The GE profiler (9.3) scans the start
-- pose's surroundings with static rays over several frames, then picks the
-- session's manoeuvres from what fits.
--
-- Local frame of the start pose: x forward, y left (as maneuver.footprint);
-- world = x0 + x * f + y * l with l = (-fy, fx).
--
--   * ROOM.new(pose, priors) -> scanner sc. pose = {x, y, z, fx, fy} (world,
--     z the ground under the car; f the heading, normalised here), priors as
--     maneuver's p.
--   * ROOM.step(sc, cast, budget) -> done (bool): runs the scan until budget
--     rays were cast this call (never more). cast(o, d, len) -> distance
--     (>= len: no hit), o and d tables {x, y, z}, d unit. sc.rays counts all
--     rays. An error inside the scan ends it with why "error".
--   * ROOM.result(sc) -> nil until done, then {ok, why ("no_room" | "slope" |
--     "no_ground" | "error"; nil when ok), err (error only), L (m of free
--     straight), m1 (bool), m3 = {[r] = {side, clear}}, plans (the session's
--     first list, maneuver.plans order), rays, t (step calls)}.
--   * ROOM.plansFor(sc, p, m1Res, m2aRes) -> the plans still to drive: M1
--     (when it fits and m1Res is nil), M2a (L allows it, m2aRes nil), M2b
--     (with m2aRes.brakeA), M3 for the radii that fit and are >= 1.5 / kappa
--     (kappa = m1Res.steer.kappaMax or p.kappaMax). p nil = the scanner's
--     priors.
--
-- Scan order: the M2 straight (L), M1's corridor, then every M3 radius: a
-- radial sweep from each side's centre orders the sides (larger clear first,
-- tie left), the first side whose corridor is clear is kept.
--
-- A corridor (footprint samples + its stop reserve, half width hw): down rays
-- on a grid (stations, cached per CELL and shared by all corridors) must find
-- ground, a height span < HEIGHT_MAX and neighbour slopes < SLOPE_MAX; then
-- horizontal rays at RAY_H above the stations' ground along lanes across
-- [-hw, hw] (spacing <= carWidth) segment by segment (<= SEG_MAX), and one
-- cross ray per segment. A hit more than GROUND_TOL above the ground there is
-- an obstacle; lower is the ground itself.
local MAN = require("fearless/maneuver")

local ROOM = {}

local abs, max, min, sqrt, floor, ceil, cos, sin, pi = math.abs, math.max, math.min, math.sqrt, math.floor,
  math.ceil, math.cos, math.sin, math.pi

-- Constants ------------------------------------------------------------------------------

ROOM.GRID = 5                    -- m between down rays
ROOM.GRID_FINE = 2.5             -- m: M1 and M3 r <= FINE_R_MAX
ROOM.FINE_R_MAX = 40
-- M1 is open steering: its path depends on the car's real G0, which the car
-- measures only when it starts. The prior g0 is a guess (lock / ratio), so M1
-- is checked on a ladder of g0 shares around it (the paths between two rungs
-- stay close to one of them at this step); the contiguous fitting range from
-- the prior goes to the plan as g0Min / g0Max (vprofile skips M1 outside it).
ROOM.M1_G0_LO, ROOM.M1_G0_HI, ROOM.M1_G0_STEP = 0.75, 1.25, 0.05
ROOM.RAY_H = {0.5, 1.0}          -- m above the ground: horizontal rays
ROOM.GROUND_TOL = 0.2            -- m: a hit this close to the ground is the ground
ROOM.HEIGHT_MAX = 0.5            -- m: the corridor's height span stays under this
ROOM.SLOPE_MAX = math.tan(2 * pi / 180) -- neighbour stations' slope stays under this
ROOM.DOWN_FROM = 10              -- m above the start's z: down rays start here ...
ROOM.DOWN_LEN = 30               -- ... and are this long
ROOM.SEG_MAX = 2                 -- m: horizontal ray segments along the path ...
ROOM.SEG_OVERLAP = 0.25          -- ... each this much longer: a ray starting inside a solid misses it
ROOM.CELL = 0.5                  -- m: the station cache's cell
ROOM.M2_SCAN_V = 50              -- m/s: the straight is scanned for M2 at this speed
ROOM.M2_LANES_MIN = 3
ROOM.RADIAL_STEP = 10            -- degrees between radial rays
ROOM.RADIAL_EXTRA = 20           -- m past r + hw
ROOM.LANE_FALLBACK = 1           -- m: lane spacing without a car width

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- Rays -----------------------------------------------------------------------------------

-- Every ray goes through here: yields once this step's budget is spent.
local function ray(sc, o, d, len)
  if sc.used >= sc.budget then coroutine.yield() end
  sc.used, sc.rays = sc.used + 1, sc.rays + 1
  local t = sc.cast(o, d, len)
  if not num(t) then return len end
  return t
end

local function world(sc, x, y, z)
  local P = sc.pose
  return {x = P.x + x * P.fx - y * P.fy, y = P.y + x * P.fy + y * P.fx, z = z}
end

-- The ray from local (x1, y1, z1) to (x2, y2, z2), over m longer: distance
-- to a hit or nil, and the length (without over).
local function segment(sc, x1, y1, z1, x2, y2, z2, over)
  local o, e = world(sc, x1, y1, z1), world(sc, x2, y2, z2)
  local dx, dy, dz = e.x - o.x, e.y - o.y, e.z - o.z
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  if len < 1e-6 then return nil, len end
  local full = len + (over or 0)
  local t = ray(sc, o, {x = dx / len, y = dy / len, z = dz / len}, full)
  if t < full then return t, len end
  return nil, len
end

-- The ground under local (x, y): z or false (no ground). Cached per CELL.
local function ground(sc, x, y)
  local cx, cy = floor(x / ROOM.CELL + 0.5), floor(y / ROOM.CELL + 0.5)
  local key = cx .. ":" .. cy
  local g = sc.stations[key]
  if g ~= nil then return g end
  local z0 = sc.pose.z + ROOM.DOWN_FROM
  local t = ray(sc, world(sc, cx * ROOM.CELL, cy * ROOM.CELL, z0), {x = 0, y = 0, z = -1}, ROOM.DOWN_LEN)
  g = t < ROOM.DOWN_LEN and z0 - t or false
  sc.stations[key] = g
  return g
end

-- Paths ----------------------------------------------------------------------------------

-- Points every step of arc length along pts ({x, y, heading}), the end
-- included: {x, y, h, s}.
local function resample(pts, step)
  local cum = {0}
  for i = 2, #pts do
    cum[i] = cum[i - 1] + sqrt((pts[i].x - pts[i - 1].x) ^ 2 + (pts[i].y - pts[i - 1].y) ^ 2)
  end
  local total, out, i = cum[#pts], {}, 1
  local n = max(1, ceil(total / step - 1e-9))
  for k = 0, n do
    local s = min(k * step, total)
    while i < #pts - 1 and cum[i + 1] < s do i = i + 1 end
    local j = min(i + 1, #pts)
    local a, b, len = pts[i], pts[j], cum[j] - cum[i]
    local f = len > 0 and (s - cum[i]) / len or 0
    out[#out + 1] = {x = a.x + (b.x - a.x) * f, y = a.y + (b.y - a.y) * f,
      h = a.heading + (b.heading - a.heading) * f, s = s}
  end
  return out
end

-- The footprint's samples and its stop reserve past the last along its heading.
local function extended(fp)
  local pts = {}
  for i, p in ipairs(fp.samples) do pts[i] = {x = p.x, y = p.y, heading = p.heading} end
  local last = pts[#pts]
  local m = num(fp.margin) and fp.margin or 0
  local d = 0
  while d < m - 1e-9 do
    d = min(d + ROOM.SEG_MAX, m)
    pts[#pts + 1] = {x = last.x + d * cos(last.heading), y = last.y + d * sin(last.heading), heading = last.heading}
  end
  return pts
end

local function offsets(hw, spacing, nMin)
  local n = max(nMin or 2, ceil(2 * hw / spacing - 1e-9) + 1)
  local out = {}
  for j = 0, n - 1 do out[#out + 1] = -hw + 2 * hw * j / (n - 1) end
  return out, 2 * hw / (n - 1)
end

-- Sweep ----------------------------------------------------------------------------------

-- Scans the path pts (half width hw, down grid spacing grid). full: scan the
-- horizontal rays up to the stations' first failure (M2's L; M1's why)
-- instead of stopping there. Returns nil when all is clear, else s (m along the path of
-- the first failure) and why ("no_ground" | "slope" | "obstacle").
local function sweep(sc, pts, hw, grid, lanesMin, full)
  -- stations
  local rows = resample(pts, grid)
  local cols, cstep = offsets(hw, grid, 3)
  local st, lo, hi = {}, math.huge, -math.huge
  local failS, failWhy
  for k, r in ipairs(rows) do
    local nx, ny = -sin(r.h), cos(r.h)
    local row = {}
    for j, off in ipairs(cols) do
      local x, y = r.x + off * nx, r.y + off * ny
      local g = ground(sc, x, y)
      if not g then failWhy = "no_ground" break end
      lo, hi = min(lo, g), max(hi, g)
      local bad = hi - lo >= ROOM.HEIGHT_MAX
      local function steep(nb)
        if not nb then return false end
        local dist = sqrt((nb.x - x) ^ 2 + (nb.y - y) ^ 2)
        return dist > 0.25 and abs(nb.g - g) / dist >= ROOM.SLOPE_MAX
      end
      if steep(row[j - 1]) or steep(st[k - 1] and st[k - 1][j]) then bad = true end
      if bad then failWhy = "slope" break end
      row[j] = {x = x, y = y, g = g}
    end
    if failWhy then
      failS = r.s
      break
    end
    st[k] = row
  end
  if failS and not full then return failS, failWhy end
  if #st == 0 then return failS or 0, failWhy or "no_ground" end
  -- full: the horizontal rays up to one grid past a slope failure tell an
  -- obstacle (a down ray on its top) from the ground's slope
  local limit = failS and (failWhy == "slope" and failS + grid or failS) or math.huge

  local function groundAt(s, off)
    local k = min(#st, max(1, floor(s / grid + 0.5) + 1))
    local j = min(#cols, max(1, floor((off + hw) / cstep + 0.5) + 1))
    return st[k][j].g
  end

  -- horizontal rays
  local segs = resample(pts, ROOM.SEG_MAX)
  local cw = num(sc.p.carWidth) and sc.p.carWidth > 0 and sc.p.carWidth or ROOM.LANE_FALLBACK
  local lanes = offsets(hw, cw, lanesMin)
  for i = 1, #segs - 1 do
    local a, b = segs[i], segs[i + 1]
    if a.s >= limit then break end
    local anx, any_, bnx, bny = -sin(a.h), cos(a.h), -sin(b.h), cos(b.h)
    local hitS
    local function check(t, len, s1, s2, off1, off2, z1, z2)
      if not t then return end
      local f = t / len
      local s, off = s1 + (s2 - s1) * f, off1 + (off2 - off1) * f
      if z1 + (z2 - z1) * f > groundAt(s, off) + ROOM.GROUND_TOL then hitS = min(hitS or math.huge, s) end
    end
    for _, off in ipairs(lanes) do
      local g1, g2 = groundAt(a.s, off), groundAt(b.s, off)
      for _, h in ipairs(ROOM.RAY_H) do
        local z1, z2 = g1 + h, g2 + h
        local t, len = segment(sc, a.x + off * anx, a.y + off * any_, z1, b.x + off * bnx, b.y + off * bny, z2,
          ROOM.SEG_OVERLAP)
        check(t, len, a.s, b.s, off, off, z1, z2)
      end
    end
    -- one cross ray, left edge to right edge
    local h = ROOM.RAY_H[1]
    local z1, z2 = groundAt(a.s, hw) + h, groundAt(a.s, -hw) + h
    local t, len = segment(sc, a.x + hw * anx, a.y + hw * any_, z1, a.x - hw * anx, a.y - hw * any_, z2)
    check(t, len, a.s, a.s, hw, -hw, z1, z2)
    if hitS and hitS < limit then return failS and min(failS, hitS) or hitS, "obstacle" end
  end
  return failS, failWhy
end

-- The corridor of a footprint: true or false, why.
local function corridor(sc, key, fp, grid, full)
  local c = sc.corridors[key]
  if not c then
    local s, why = sweep(sc, extended(fp), fp.halfWidth, grid, 2, full)
    c = {ok = s == nil, why = why}
    sc.corridors[key] = c
  end
  return c.ok, c.why
end

-- M2's straight: the scan length for M2_SCAN_V (inverting maneuver's m2).
local function straightMax(p)
  if not (num(p.aAccel) and p.aAccel > 0 and num(p.aBrake) and p.aBrake > 0) then return 0 end
  local v = ROOM.M2_SCAN_V
  local A = 1 / (2 * p.aAccel) + MAN.M2_BRAKE_FACTOR / (2 * p.aBrake)
  local carLen = num(p.carLen) and p.carLen or 0
  return A * v * v + MAN.M2_REACT_S * v + MAN.M2_MARGIN + carLen
end

local function straight(sc)
  local Lmax = straightMax(sc.p)
  if Lmax <= 0 then return 0, nil end
  local pts = {{x = 0, y = 0, heading = 0}, {x = Lmax, y = 0, heading = 0}}
  local cw = num(sc.p.carWidth) and sc.p.carWidth or 0
  local s, why = sweep(sc, pts, cw / 2 + MAN.CORRIDOR, ROOM.GRID, ROOM.M2_LANES_MIN, true)
  if s then return min(s, Lmax), why end
  return Lmax, nil
end

-- The clear distance from an M3 centre: the nearest hit that is not ground.
local function radial(sc, r, side, hw)
  local cx, cy = 0, side * r
  local zc = ground(sc, cx, cy) or sc.pose.z
  local len = r + hw + ROOM.RADIAL_EXTRA
  local clear = len
  local n = floor(360 / ROOM.RADIAL_STEP + 0.5)
  for k = 0, n - 1 do
    local a = k * ROOM.RADIAL_STEP * pi / 180
    local dx, dy = cos(a), sin(a)
    for _, h in ipairs(ROOM.RAY_H) do
      local t = segment(sc, cx, cy, zc + h, cx + dx * len, cy + dy * len, zc + h)
      if t and t < clear then
        local g = ground(sc, cx + dx * t, cy + dy * t)
        if not g or zc + h > g + ROOM.GROUND_TOL then clear = t end
      end
    end
  end
  return clear
end

local function m3Side(sc, r)
  local fps, clear = {}, {}
  for _, side in ipairs({1, -1}) do
    local plan = MAN.m3(r, side, sc.p)
    if not plan then return nil end
    fps[side] = MAN.footprint(plan)
    clear[side] = radial(sc, r, side, fps[side].halfWidth)
  end
  local order = clear[-1] > clear[1] and {-1, 1} or {1, -1}
  local grid = r <= ROOM.FINE_R_MAX and ROOM.GRID_FINE or ROOM.GRID
  for _, side in ipairs(order) do
    if corridor(sc, "m3/" .. r .. "/" .. side, fps[side], grid) then
      return {side = side, clear = clear[side]}
    end
  end
  return nil
end

local function scan(sc)
  sc.L, sc.m2Why = straight(sc)
  local m1 = MAN.m1(sc.p)
  if m1 then sc.m1, sc.m1Why = corridor(sc, "m1", MAN.footprint(m1), ROOM.GRID_FINE, true) end
  sc.m1 = sc.m1 == true
  if sc.m1 then
    -- the rungs at share s: g0 and the lock's curvature both s * the prior
    local function fits(s)
      local q = MAN.m1(sc.p)
      q.g0, q.kappaMax = m1.g0 * s, m1.kappaMax * s
      return corridor(sc, "m1/" .. s, MAN.footprint(q), ROOM.GRID_FINE, true) == true
    end
    local n = floor((1 - ROOM.M1_G0_LO) / ROOM.M1_G0_STEP + 0.5)
    sc.m1G0Min, sc.m1G0Max = m1.g0, m1.g0
    for i = 1, n do
      local s = 1 - i * ROOM.M1_G0_STEP
      if not fits(s) then break end
      sc.m1G0Min = m1.g0 * s
    end
    n = floor((ROOM.M1_G0_HI - 1) / ROOM.M1_G0_STEP + 0.5)
    for i = 1, n do
      local s = 1 + i * ROOM.M1_G0_STEP
      if not fits(s) then break end
      sc.m1G0Max = m1.g0 * s
    end
  end
  for _, r in ipairs(MAN.M3_RADII) do sc.m3[r] = m3Side(sc, r) end
end

-- API ------------------------------------------------------------------------------------

function ROOM.new(pose, priors)
  pose = type(pose) == "table" and pose or {}
  local fx, fy = num(pose.fx) and pose.fx or 1, num(pose.fy) and pose.fy or 0
  local n = sqrt(fx * fx + fy * fy)
  if n < 1e-9 then fx, fy, n = 1, 0, 1 end
  local sc = {
    pose = {x = num(pose.x) and pose.x or 0, y = num(pose.y) and pose.y or 0, z = num(pose.z) and pose.z or 0,
      fx = fx / n, fy = fy / n},
    p = type(priors) == "table" and priors or {},
    stations = {}, corridors = {}, m3 = {}, m1 = false, L = 0,
    rays = 0, used = 0, budget = 0, steps = 0,
  }
  sc.co = coroutine.create(function() scan(sc) end)
  return sc
end

local function finish(sc)
  local plans = ROOM.plansFor(sc, sc.p)
  local ok = MAN.m2a(sc.L, sc.p) ~= nil
  for _, plan in ipairs(plans) do if plan.kind == "m3" then ok = true end end
  local why
  if not ok then
    -- the ground at the start is what failed, else simply not enough room
    if sc.m2Why == "slope" or sc.m2Why == "no_ground" then why = sc.m2Why
    elseif sc.m1Why == "slope" or sc.m1Why == "no_ground" then why = sc.m1Why
    else why = "no_room" end
  end
  sc.result = {ok = ok, why = why, L = sc.L, m1 = sc.m1, m3 = sc.m3, plans = plans, rays = sc.rays, t = sc.steps}
end

function ROOM.step(sc, cast, budget)
  if sc.result then return true end
  if not (num(budget) and budget >= 1) then return false end
  sc.cast, sc.budget, sc.used, sc.steps = cast, floor(budget), 0, sc.steps + 1
  local okRun, err = coroutine.resume(sc.co)
  if not okRun then
    sc.result = {ok = false, why = "error", err = tostring(err), L = sc.L, m1 = sc.m1, m3 = sc.m3, plans = {},
      rays = sc.rays, t = sc.steps}
    return true
  end
  if coroutine.status(sc.co) == "dead" then
    local okF, errF = pcall(finish, sc)
    if not okF then
      sc.result = {ok = false, why = "error", err = tostring(errF), L = sc.L, m1 = sc.m1, m3 = sc.m3, plans = {},
        rays = sc.rays, t = sc.steps}
    end
    return true
  end
  return false
end

function ROOM.result(sc) return sc.result end

function ROOM.plansFor(sc, p, m1Res, m2aRes)
  p = p or sc.p
  local out = {}
  if sc.m1 and not m1Res then
    local plan = MAN.m1(p)
    if plan then
      plan.g0Min, plan.g0Max = sc.m1G0Min, sc.m1G0Max
      out[#out + 1] = plan
    end
  end
  local b = MAN.m2b(sc.L, p, m2aRes and m2aRes.brakeA)
  if not m2aRes then
    local a = MAN.m2a(sc.L, p)
    if a and b then
      out[#out + 1] = a
      out[#out + 1] = b
    end
  elseif b then
    out[#out + 1] = b
  end
  local steer = m1Res and m1Res.steer
  local kappa = steer and num(steer.kappaMax) and steer.kappaMax or p.kappaMax
  for _, r in ipairs(MAN.m3Radii(function(r) return sc.m3[r] ~= nil end, kappa)) do
    local plan = MAN.m3(r, sc.m3[r].side, p)
    if plan then out[#out + 1] = plan end
  end
  return out
end

return ROOM
