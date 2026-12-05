local M = {}

local function finite(n)
  return type(n) == "number" and n == n and math.abs(n) < math.huge
end

local function number(n)
  assert(finite(n), "expected finite number")
  return n
end

-- Cast jittered route chords on a phased grid after rejecting isolated surface spikes.
-- Each boundary's height is the ground's, measured by a ray from navZ + surfUp down
-- surfUp + surfDown m. A ray that misses (navZ far off the road: Earth's unloaded
-- heights, a bridge deck above it) leaves its boundary unknown: no chord touching it
-- is cast (navZ there is no road height) and stats.surfaceMiss counts it.
function M.scan(at, sFrom, sTo, cast, opts)
  opts = opts or {}
  number(sFrom) number(sTo)
  local chunk = number(opts.chunk or 5)
  local surfBin = number(opts.surfBin or 0.5)
  local spikeTol = number(opts.spikeTol or 0.3)
  assert(surfBin > 0 and spikeTol >= 0, "invalid surface options")
  local lanes = number(opts.lanes or 4)
  assert(chunk > 0 and lanes >= 1 and lanes == math.floor(lanes), "invalid scan grid")
  local span = number(opts.halfWidth or 1) + number(opts.margin or 0.3)
  local center = number(opts.latCenter or 0)
  local up, down = number(opts.surfUp or 2), number(opts.surfDown or 2)
  assert(span >= 0 and up >= 0 and down >= 0 and up + down > 0, "invalid scan dimensions")
  local heights, rng = opts.heights or {0.5, 1}, opts.rng or math.random
  local function draw()
    local u = number(rng())
    assert(u >= 0 and u <= 1, "rng must return a value in [0, 1]")
    return u
  end
  local cache, boundaries = opts.surface or {}, {}
  local hits, stats = {}, {rays = 0, surfaceRays = 0, surfaceMiss = 0, chunks = 0}
  if sFrom >= sTo then return hits, stats end
  local phase = opts.phase
  if phase == nil then phase = surfBin * math.floor(draw() * chunk / surfBin) end
  phase = number(phase) % chunk
  local function onGrid(s)
    local index = (s - phase) / chunk
    return math.abs(index - math.floor(index + 0.5)) < 1e-8
  end
  local function boundary(s)
    local p = at(s)
    number(p.x) number(p.y) number(p.z) number(p.tx) number(p.ty)
    local index = math.floor(s / surfBin + 0.5)
    local exact = math.abs(s - index * surfBin) < 1e-8
    -- Clipped endpoints may reuse a prior grid sample, but never populate the cache.
    -- The cache keeps a miss as false: not cast again, never a height.
    local z = nil
    if exact then z = cache[index] end
    if z == nil then
      local d = number(cast({x = p.x, y = p.y, z = p.z + up}, {x = 0, y = 0, z = -1}, up + down))
      stats.surfaceRays = stats.surfaceRays + 1
      z = d >= 0 and d < up + down and p.z + up - d or false
      if exact and onGrid(s) then cache[index] = z end
    end
    local b = {s = s, x = p.x, y = p.y, navZ = p.z, tx = p.tx, ty = p.ty}
    if z then
      b.z, b.correction = number(z), number(z - p.z)
    else
      stats.surfaceMiss = stats.surfaceMiss + 1
    end
    boundaries[#boundaries + 1] = b
  end
  boundary(sFrom)
  local s0 = sFrom
  while s0 < sTo do
    local s1 = math.min(sTo, phase + (math.floor((s0 - phase) / chunk) + 1) * chunk)
    assert(s1 > s0, "scan grid cannot advance")
    boundary(s1)
    s0 = s1
  end
  -- Compare raw corrections so rejection cannot cascade through neighbouring samples.
  -- Long obstacles can cover adjacent boundaries; random phase mitigates that blind spot.
  -- Only known boundaries take part: a miss is no evidence of the ground's height.
  -- One-sided only at the range's ends: a boundary beside an unknown one is not
  -- compared (a wrong navZ makes the corrections grow smoothly towards a miss, so
  -- its one known neighbour would call the last good boundary a spike).
  for i, b in ipairs(boundaries) do
    local left, right = boundaries[i - 1], boundaries[i + 1]
    local beside = (left and not left.correction) or (right and not right.correction)
    if b.correction and not beside then
      local neighbour = left and left.correction or right.correction
      if right then neighbour = math.max(neighbour, right.correction) end
      if b.correction > neighbour + spikeTol then b.z = number(b.navZ + neighbour) end
    end
  end
  -- One chunk's chords between known boundaries a and b.
  local function chord(a, b)
    local s0, s1 = a.s, b.s
    stats.chunks = stats.chunks + 1
    for _, h in ipairs(heights) do
      number(h)
      for k = 1, lanes do
        local u = draw()
        local o = center - span + (k - 1 + u) * (2 * span / lanes)
        local origin = {x = a.x + o * a.ty, y = a.y - o * a.tx, z = a.z + h}
        local dx, dy, dz = b.x + o * b.ty - origin.x, b.y - o * b.tx - origin.y, b.z + h - origin.z
        local len = number(math.sqrt(dx * dx + dy * dy + dz * dz))
        if len > 0 then
          local dir = {x = dx / len, y = dy / len, z = dz / len}
          -- A tiny tail distinguishes an endpoint hit from no hit. The next ray may
          -- start inside that obstacle, so accept this hit only within the original chord.
          local castLen = len + 0.002
          local d = number(cast(origin, dir, castLen))
          stats.rays = stats.rays + 1
          if d >= 0 and d <= len and d < castLen - 1e-3 then
            hits[#hits + 1] = {s = number(s0 + (s1 - s0) * d / len), lat = o, h = h,
              x = number(origin.x + dir.x * d), y = number(origin.y + dir.y * d),
              z = number(origin.z + dir.z * d)}
          end
        end
      end
    end
  end
  -- A chord to an unknown boundary would run to a made-up height: not cast.
  for i = 1, #boundaries - 1 do
    local a, b = boundaries[i], boundaries[i + 1]
    if a.z and b.z then chord(a, b) end
  end
  return hits, stats
end

-- A confirmed cluster still ahead of the car and beyond the range the scan
-- covers every frame keeps HOLD_S without a hit (0.4.5 PF 3: a thin sign
-- the far sweep's slices missed for 1 s was dropped at 142 m, the car sped
-- up and confirmed it again at 55 m). A false one holds at most HOLD_S
-- after its last hit, and within the every-frame range (where the car
-- stops in front of it) the 1 s expiry applies again.
M.HOLD_S = 3
-- m beyond a cluster's face: a hit this near confirms the face itself
-- (c.faceT). A face no hit confirmed for tr.expire within the every-frame
-- range moves to the hits; hits ahead of a face the car's front has passed
-- start a new cluster (takes) (0.4.5 PF fix 3: a held ghost at 80 m
-- absorbed the hits of a real box at 81.4 m and kept its place; with the
-- front at 81.1 m the tracker had no obstacle 0.3 m before the box). Beyond
-- that range a held face stays (the nearer place, the far sweep's slices
-- miss thin ones).
M.FACE_TOL = 0.5

-- Create caller-owned tracking state; confirmation counts distinct scan timestamps.
function M.newTracker(opts)
  opts = opts or {}
  local tr = {gap = number(opts.gap or 1.5), window = number(opts.window or 0.5),
    expire = number(opts.expire or 1), hold = number(opts.hold or M.HOLD_S), need = number(opts.need or 2),
    clusters = {}, nextId = 1}
  assert(tr.gap >= 0 and tr.window >= 0 and tr.expire >= 0 and tr.hold >= tr.expire and tr.need >= 1
    and tr.need == math.floor(tr.need), "invalid tracker options")
  return tr
end

-- The time cluster c lives without a hit: tr.hold when it is confirmed, at
-- or ahead of sMin (the car's front less a margin) and beyond sNear (the
-- end of the range scanned every frame); else tr.expire. Without sMin:
-- tr.expire (the old callers).
function M.life(tr, c, sMin, sNear)
  if c.confirmed and sMin and c.s >= sMin and not (sNear and c.s <= sNear) then return tr.hold end
  return tr.expire
end

local function copyFace(c, hit)
  for _, key in ipairs({"s", "lat", "h", "x", "y", "z"}) do c[key] = number(hit[key]) end
end

-- Whether hit moves cluster c's face (see M.FACE_TOL): a nearer hit, unless
-- it would take a face ahead of sMin behind it.
local function moves(tr, c, hit, now, sMin, sNear)
  local behind = sMin and hit.s < sMin
  if hit.s < c.s then return not (behind and c.s >= sMin) end
  if behind then return false end
  return now - (c.faceT or c.last) > tr.expire and not (sNear and c.s > sNear)
end

-- Whether cluster c may take hit: a face the car's front has passed (behind
-- sMin) never takes a hit at or ahead of sMin, and a pinned cluster
-- (pinned(c): one the caller does not stop for, e.g. the obstacle the
-- evasion passed) takes only hits within FACE_TOL of its face; any other
-- hit starts a new cluster with a new id (0.4.5 PF fix 7: staggered hits moved a passed
-- 80 m cluster to 85.3 m and the evasion's "passed" id hid the obstacle
-- there). A passed cluster then expires as before.
local function takes(tr, c, hit, now, sMin, sNear, pinned)
  if sMin and c.s < sMin and hit.s >= sMin then return false end
  return not (pinned and pinned(c)) or math.abs(hit.s - c.s) <= M.FACE_TOL
end

-- Associate hits, expire stale clusters and emit each lifecycle transition once.
-- sMin, sNear (optional): the hold of a confirmed cluster ahead (M.life) and
-- the face's moves (M.FACE_TOL); pinned (optional): see takes.
function M.update(tr, hits, now, sMin, sNear, pinned)
  number(now)
  local events = {}
  for i = #tr.clusters, 1, -1 do
    local c = tr.clusters[i]
    if now - c.last > M.life(tr, c, sMin, sNear) then
      if c.confirmed then events[#events + 1] = {kind = "lost", cluster = c} end
      table.remove(tr.clusters, i)
    end
  end
  for _, hit in ipairs(hits) do
    number(hit.s)
    local c, distance = nil, tr.gap
    for _, candidate in ipairs(tr.clusters) do
      local d = math.abs(candidate.s - hit.s)
      if d <= distance and takes(tr, candidate, hit, now, sMin, sNear, pinned) then c, distance = candidate, d end
    end
    if not c then
      -- A stable id lets callers keep per-cluster state (the evasion probes) across remaps.
      c = {id = tr.nextId, hits = 0, first = now, last = now, faceT = now, times = {}, confirmed = false}
      tr.nextId = tr.nextId + 1
      copyFace(c, hit)
      tr.clusters[#tr.clusters + 1] = c
      events[#events + 1] = {kind = "hit", cluster = c}
    elseif moves(tr, c, hit, now, sMin, sNear) then
      copyFace(c, hit)
      c.faceT = now
    elseif hit.s - c.s <= M.FACE_TOL then
      c.faceT = now
    end
    if c.times[#c.times] ~= now then
      c.hits = c.hits + 1
      c.times[#c.times + 1] = now
    end
    c.last = now
    while c.times[1] and now - c.times[1] > tr.window do table.remove(c.times, 1) end
    if not c.confirmed and #c.times >= tr.need then
      c.confirmed = true
      events[#events + 1] = {kind = "confirmed", cluster = c}
    end
  end
  return events
end

-- Find the nearest confirmed cluster without mutating expiry or emitting events.
-- skip(cluster) -> true leaves a cluster out (the own AI's obstacle being passed).
-- sNear (optional): see M.life.
function M.nearest(tr, now, sMin, skip, sNear)
  number(now)
  local best
  for _, c in ipairs(tr.clusters) do
    if c.confirmed and now - c.last <= M.life(tr, c, sMin, sNear) and (sMin == nil or c.s >= sMin)
      and (not best or c.s < best.s) and not (skip and skip(c)) then best = c end
  end
  return best
end

-- Move clusters to a new route window, dropping those the accessor cannot map.
function M.remap(tr, fn)
  for i = #tr.clusters, 1, -1 do
    local c = tr.clusters[i]
    local s = fn(c)
    if s == nil then table.remove(tr.clusters, i) else c.s = number(s) end
  end
end

local REACH_MAX, REACH_PAD = 1500, 50 -- m: the scan's reach, confirmation + braking distance + this
M.REACH_MAX = REACH_MAX
M.CONFIRM_S = 1 -- s of travel to confirm an obstacle when the scan's timing is unknown

-- The tracker's confirmation window for a scan that revisits every point of
-- its reach within tRev s: two scans fit in it even when one scan misses.
function M.confirmWindow(tRev)
  number(tRev)
  return math.max(0.5, 2.5 * tRev)
end

-- The longest time from an obstacle entering the reach to its confirmation:
-- the first scan comes within tRev, the confirming one within the window.
function M.confirmTime(tRev)
  return M.confirmWindow(tRev) + tRev
end

-- The reach clamped to cap (the scan's ray budget) and REACH_MAX.
local function capOf(cap)
  if cap == nil then return REACH_MAX end
  number(cap)
  return math.max(0, math.min(REACH_MAX, cap))
end

-- Return the capped reach: far enough to confirm an obstacle (tConfirm s of
-- travel, default CONFIRM_S) and still stop with aBrake; unavailable braking
-- requires the full scan distance.
function M.reach(v, aBrake, tConfirm, cap)
  number(v) number(aBrake)
  tConfirm = number(tConfirm or M.CONFIRM_S)
  local top = capOf(cap)
  if aBrake <= 0 then return top end
  return math.min(top, v * tConfirm + (v / aBrake) * v * 0.5 + REACH_PAD)
end

-- The highest speed at which an obstacle that enters at the reach's edge
-- (reach m, default and at most REACH_MAX) is still confirmed (tConfirm s
-- of travel) far enough to stop gap m before it:
-- v * tConfirm + v^2 / (2 * aBrake) + gap <= reach. Below the cap the reach
-- already includes the confirmation travel (for the same tConfirm), so only
-- the reach's edge limits the speed.
function M.maxSpeed(aBrake, tConfirm, gap, reach)
  number(aBrake) number(tConfirm) number(gap)
  if aBrake <= 0 then return 0 end
  local room = capOf(reach) - gap
  if room <= 0 then return 0 end
  return math.max(0, aBrake * (math.sqrt(tConfirm * tConfirm + 2 * room / aBrake) - tConfirm))
end

-- Stop conservatively when braking capability is unavailable.
function M.mustStop(d, v, aBrake)
  number(d) number(v) number(aBrake)
  if aBrake <= 0 then return true end
  return d < 1.3 * (v / aBrake) * v * 0.5 + 10
end

return M
