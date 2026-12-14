-- fearless_vobstacle: obstacles on the route window for both drivers
-- (docs/v0.3-plan.md 5.6). BeamNG.Earth leaves poles and loose triangles on
-- the road that the game AI does not see. The run's back-end (fearless_vown or
-- fearless_vgame) owns the window and calls this module:
--   begin(runId, path, opts)   a run starts (path may come later); opts.probes =
--                              false: no evasion probes (evasion off)
--   setPath(runId, path)       a new window (fearless/path): clusters are moved
--                              onto it, the surface cache starts again
--   tick(runId, c, aBrake, skip, skipHit) one frame: scan and track, returns the
--                              nearest confirmed obstacle {id, s, d, lat, h, hits, x,
--                              y, z, t, age, probe} or nil (d = metres from the car's front
--                              along the window, t = the scan clock, age = s since its
--                              last hit, probe = its cell
--                              probe result or nil); skip(cluster) -> true and
--                              skipHit(hit) -> true (optional, the own AI) leave out
--                              the obstacle it is passing (skipHit before tracking)
--   probeResult(runId, id)     the cell probe of cluster id (see below) or nil
--   groundProbe(runId, key, line) / groundResult(runId, key) /
--   groundCancel(runId, key)   ground probes of candidate manoeuvre lines
--   limits(runId)              the scan's guarantees {reach, tConfirm, tRev, scanned,
--                              failed} or nil (no run, scanning off by option): see below
--   finish(runId, c)           the run ends: final statistics, state dropped
--   confirmed()                the confirmed obstacles now (copies, the display's)
-- The scan (fearless/obstacle) casts static rays (obj:castRayStatic, like the
-- game AI) along the window from the car's front (obj:getFrontPosition, the
-- game AI's ego.pos) out to v * tConfirm (confirmation) + v^2 / (2 * aBrake)
-- + 50 m, at most the reach cap (docs/v0.3.4-topspeed-plan.md 3.3). aBrake is
-- the driver's braking (the own AI: its normal limit, not the emergency
-- braking; its speed guarantee comes from limits().reach). The
-- nearest 60 m are scanned every frame with the two ray heights in turns, the
-- rest in a sweep of car-relative slices so that each point is scanned again
-- within tRev = max(2 dt, 1 / FAR_HZ + dt) s (dt: the frame time estimate).
-- The tracker confirms by hits in two scans within confirmWindow(tRev) s
-- (+-1.5 m) and loses an obstacle after max(1, confirmTime(tRev)) s without
-- hits, so an obstacle that enters the reach is confirmed within tConfirm =
-- confirmTime(tRev) s. At most SCAN_BUDGET chord rays a frame: the reach cap
-- is the length one sweep covers within it (the speed falls with it, nothing
-- is thinned); a frame longer than the estimate cuts its slice to the budget.
-- limits: reach = the cap, scanned = the scan ran in the latest live frame
-- (a stale answer must not raise the speed), failed = a scan error turned it off.
-- Static rays ignore vehicles, the car's own body included.
-- Evasion probes (fearless/probe, docs/v0.3.3-evasion-plan.md 3) share
-- PROBE_BUDGET rays per frame after the scan: first a cell probe for every
-- confirmed cluster (nearest first), then the ground probes in request order.
-- They run on every live frame while a window exists, also when the car is off
-- the window's road. A cell probe result {id, state = probing | done, rounds,
-- long, own, mapped, cells = {{lat, state}}, runs = {{lo, hi, sFront, sBack, len, long,
-- unboundedL, unboundedR, steps}}, hits = {lat}, sFront, sBack, len, steps, nSteps, t,
-- age} (the length probe's fields: fearless/probe cellResult) is given on the current window (cells,
-- runs, hits and faces only when done; mapped = false when the frozen frame
-- does not project onto the current window: done but unusable); a probe is dropped
-- with its cluster (lost, remapped away, behind the front). A ground probe is
-- world based and lives until it is cancelled or the run ends.
-- The road edge probe of the own driver's full-road line (fearless/edge,
-- 0.3.6 8.3): edgeWindow gives it a window's raw points and the run's edge
-- map (fearless_vown owns the map: its windows' bounds read it); it gets
-- min(EDGE.BUDGET, the probe budget the cell and ground probes left) rays
-- per frame, never the scan's. It also runs with the obstacle scan off
-- (start opts.obstacles = false) when castRayStatic is there: an unprobed
-- edge keeps the line at the road's centre.
-- Messages: "obstacle" {phase = hit / confirmed / lost, d, lat, h, pos, hits}
-- and "scan" {rays_s, ms_p95, probe_rays_s, ground_rays_s, probes, probe_s_max,
-- grounds, reach_p50, reach_max, reach_cap_min, t_rev_max, far_rays_s,
-- budget_frames, slice_cut, surface_miss_s, ...} every STATS_S of real time and at the end.
-- budget_frames = frames in which the cap cut the reach the driver asked for;
-- surface_miss_s = scanned boundaries a second whose surface ray missed (navZ
-- off the road: no chord is cast to them, fearless/obstacle scan).
local O = require("fearless/obstacle")
local P = require("fearless/path")
local PR = require("fearless/probe")
local EDGE = require("fearless/edge")

local M = {}

local NEAR_M = 60             -- scanned every frame, one ray height per frame in turns
local FAR_HZ = 4              -- the reach beyond NEAR_M: every slice this often
local CHUNK = 5               -- m per ray chord
local HEIGHTS = {0.5, 1.0}    -- m above the road surface
local LANES = 4               -- lateral places per chunk, jittered every scan
local MARGIN = 0.3            -- m beyond the car's half-width on both sides
local DEFAULT_WIDTH = 1.9     -- m, when obj:getInitialWidth is missing
local DEFAULT_LENGTH = 4.5    -- m, front = position + half of this when getFrontPosition is missing
local BEHIND_M = 1            -- a cluster this far behind the front still counts
local ROAD_LAT = 2            -- m beyond the half-width: off the window's road (a cluster
                              -- is dropped from a new window, the car scans nothing)
local BEYOND_M = 1            -- m beyond the window's ends: the same
local STATS_S = 60            -- real time between "scan" messages (the log_stats period)
local HIT_EVENTS_PER_S = 10   -- "hit" messages per second of real time, the rest counted
local TIMING_CAP = 600        -- frame timings kept for the percentiles
local PROBE_BUDGET = 120      -- rays per frame for all probe work together
-- (q129) While a ground probe runs above PROBE_V_MIN, the budget grows with the car's speed by PROBE_PER_MS
-- rays per m/s, at most PROBE_BUDGET_MAX (~2.5 ms at the ~3.5 us per ray measured in game). With the fixed budget a pass
-- line's probe took ~2 s above 60 m/s (median 1.5 s at 40-50 m/s, 11.12. logs): the car ran 170 m meanwhile,
-- the line was refused "moved" and a car the game had moved 197 m ahead at 86 m/s was hit. Below 30 m/s a pass
-- line was mostly ready from the cache (median 0 s), and the decision's age pads are tuned on that timing.
local PROBE_V_MIN = 30        -- m/s: the base budget up to this speed
local PROBE_PER_MS = 11       -- rays per frame per m/s above it (720 at ~85 m/s)
local PROBE_BUDGET_MAX = 720  -- rays per frame at most
local SCAN_BUDGET = 200       -- obstacle chord rays per frame, near + far (not surface or probe rays)
local SWEEP_MARGIN = 1.05     -- the far sweep runs this much faster than FAR_HZ: a reach that
                              -- grows during a sweep still ends it within 1 / FAR_HZ + dt
local DT_DEFAULT = 1 / 30     -- s, the frame time estimate before any frame
local DT_SPAN = 1             -- s of recent frames in the estimate (their median)
local DT_KEEP = 240           -- frames kept for it at most
local DT_SHORT = 5            -- the latest frames whose median also bounds it from below

local abs, sqrt, min, max, floor = math.abs, math.sqrt, math.min, math.max, math.floor

-- A range of len m on the scan's (randomly phased) 5 m grid has at most
-- len / CHUNK + 2 chords, a sliver at either end included.
local NEAR_RAYS = (NEAR_M / CHUNK + 2) * LANES
local FAR_CHUNK_RAYS = #HEIGHTS * LANES
-- The longest far slice within the budget: it must stay under k * CHUNK for
-- k + 1 chords (open ends never meet two grid lines more than that).
local FAR_SLICE_MAX = (floor((SCAN_BUDGET - NEAR_RAYS) / FAR_CHUNK_RAYS) - 1) * CHUNK - 0.01

local st = nil -- the run's scan state, nil when no run scans

local function G(name) return rawget(_G, name) end

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

-- obj:<name>() as three numbers, or nil.
local function vec(name)
  local ok, x, y, z = pcall(function()
    local o = G("obj")
    local v = o[name](o)
    return v.x, v.y, v.z
  end)
  if ok and num(x) and num(y) and num(z) then return x, y, z end
  return nil
end

local function objNumber(name, default)
  local ok, v = pcall(function()
    local o = G("obj")
    return o[name](o)
  end)
  if ok and num(v) and v > 0 then return v end
  return default
end

-- Real time in ms (HighPerfTimer, ve_utils.lua), or nil when unavailable.
local function newTimer()
  local hpt = G("HighPerfTimer")
  if type(hpt) ~= "function" then return nil end
  local ok, t = pcall(hpt)
  if ok and t then return t end
  return nil
end

local function newStats()
  return {rays = 0, surfaceRays = 0, surfaceMiss = 0, frames = 0, real = 0, ms = {}, hitsDropped = 0, confirmed = 0,
    probeRays = 0, groundRays = 0, edgeRays = 0, probes = 0, probeSMax = nil, grounds = 0,
    reaches = {}, reachCapMin = nil, tRevMax = nil, farRays = 0, budgetFrames = 0, sliceCut = 0}
end

-- The revisit bound for a frame time estimate dt.
local function revisit(dt) return max(2 * dt, 1 / FAR_HZ + dt) end

-- The reach one far sweep covers within the budget at speed v and frame time
-- dt: a frame's slice is the sweep's share plus the car's travel (the slices
-- stay contiguous on the road while the car moves).
local function reachCap(v, dt)
  local far = max(0, (FAR_SLICE_MAX / dt - v) / (FAR_HZ * SWEEP_MARGIN))
  return min(O.REACH_MAX, NEAR_M + far)
end

-- The upper median of the last n of the frames d.
local function upperMedian(d, n)
  local s = {}
  for i = #d - n + 1, #d do s[#s + 1] = d[i] end
  table.sort(s)
  return s[floor(#s / 2) + 1]
end

-- The frame time estimate: the larger of the upper medians of the last DT_SPAN
-- s and of the last DT_SHORT frames. One hitch moves neither; a lower frame
-- rate moves the short one within 3 frames (the long one alone took ~1 s,
-- while the reach and tConfirm stayed those of the faster frames).
local function pushDt(dt)
  local d = st.dts
  d[#d + 1] = dt
  st.dtSum = st.dtSum + dt
  while #d > 1 and (st.dtSum - d[1] >= DT_SPAN or #d > DT_KEEP) do
    st.dtSum = st.dtSum - table.remove(d, 1)
  end
  st.dtEst = max(upperMedian(d, #d), upperMedian(d, min(#d, DT_SHORT)))
end

-- Ties the tracker's timing to the scan's revisit bound (every frame).
local function retime(v)
  st.tRev = revisit(st.dtEst)
  st.tr.window = O.confirmWindow(st.tRev)
  st.tr.expire = max(1, O.confirmTime(st.tRev))
  if v then st.reachCap = reachCap(v, st.dtEst) end
end

-- obj:castRayStatic with two reused vec3 (the game's vec3 is cdata).
local function newCaster()
  local mk = G("vec3")
  local rp, rd = mk(0, 0, 0), mk(0, 0, 0)
  return function(o, d, len)
    rp.x, rp.y, rp.z = o.x, o.y, o.z
    rd.x, rd.y, rd.z = d.x, d.y, d.z
    return G("obj"):castRayStatic(rp, rd, len)
  end
end

function M.begin(runId, path, opts)
  opts = type(opts) == "table" and opts or {}
  st = {runId = runId, enabled = opts.enabled ~= false, latMode = opts.latMode == "car" and "car" or "path",
    option = opts.enabled ~= false, failed = false, scanned = false,
    dts = {}, dtSum = 0, dtEst = DT_DEFAULT, sweepStart = nil,
    path = nil, tr = O.newTracker(), surface = {}, cursor = 0, parity = 0, clock = 0,
    halfWidth = objNumber("getInitialWidth", DEFAULT_WIDTH) / 2,
    halfLength = objNumber("getInitialLength", DEFAULT_LENGTH) / 2,
    stats = newStats(), hitBudget = HIT_EVENTS_PER_S, hitT = 0, timer = newTimer(), nearest = nil,
    probes = {}, grounds = {}, groundOrder = {}, rng = opts.rng, -- rng: the probes' jitter (tests)
    probesOn = opts.probes ~= false, edge = nil, edgeCarS = nil,
    -- the body's lateral centre from the ref node (fearless_vown M.centreLat)
    centreLat = type(opts.centreLat) == "number" and opts.centreLat == opts.centreLat and opts.centreLat or 0}
  -- the caster also serves the edge probe when the scan is off
  local ok, cast = pcall(newCaster)
  if ok then st.cast = cast elseif st.enabled then st.enabled, st.failed = false, true end
  retime(0)
  if path then M.setPath(runId, path) end
end

-- A new window: confirmed and pending clusters keep their state on it when
-- their near face still lies on the road there. The far cursor is relative
-- to the car and goes on: restarting the sweep would stretch the revisit
-- interval of the points it had not reached yet.
function M.setPath(runId, path)
  if not st or st.runId ~= runId or type(path) ~= "table" then return end
  if st.path then
    O.remap(st.tr, function(c)
      local pr = P.project(path, c.x, c.y, nil, c.z)
      if pr.dist > abs(pr.lat) + BEYOND_M or abs(pr.lat) > pr.hw + ROAD_LAT then return nil end
      return pr.s
    end)
  end
  st.path, st.hint, st.surface, st.nearest = path, nil, {}, nil
  -- The probes keep their frozen frames; only the mapping to the window changes.
  for _, pb in pairs(st.probes) do pb.map, pb.view = PR.mapCell(pb, path), nil end
end

-- Discard scans and probes whose positions belong to the previous world frame.
function M.reframe(runId)
  if not st or st.runId ~= runId then return end
  st.tr.clusters, st.probes = {}, {}
  st.edge, st.edgeCarS, st.nearest = nil, nil, nil
  st.cursor, st.sweepStart, st.scanned = 0, nil, false
  M.groundCancel(runId, nil)
end

-- The car's front on the window: {s, lat, hw, v} or nil.
local function frontOnPath()
  local x, y, z = vec("getFrontPosition")
  local px, py, pz = vec("getPosition")
  local dx, dy = vec("getDirectionVector")
  local vx, vy = vec("getVelocity")
  if not (px and dx and vx) then return nil end
  local l = sqrt(dx * dx + dy * dy)
  if l < 1e-6 then return nil end
  local fx, fy = dx / l, dy / l
  if not x then x, y, z = px + fx * st.halfLength, py + fy * st.halfLength, pz end
  -- the front on the body's lateral centre, as fearless_vown's car: the
  -- front point's distance ahead of the ref node, from the centre (left = (-fy, fx))
  local cl = st.centreLat
  if cl ~= 0 then
    local a = (x - px) * fx + (y - py) * fy
    x, y = px - fy * cl + fx * a, py + fx * cl + fy * a
  end
  local pr = P.project(st.path, x, y, st.hint, z)
  st.hint = pr.i
  return {s = pr.s, lat = pr.lat, hw = pr.hw, dist = pr.dist, v = max(0, vx * fx + vy * fy), x = x, y = y}
end

local function send(c, kind, fields)
  if c and c.send then pcall(c.send, kind, st.runId, fields) end
end

local function round(x, d)
  local m = 10 ^ (d or 2)
  return floor(x * m + 0.5) / m
end

local function event(c, e, sFront)
  local cl = e.cluster
  if e.kind == "hit" then
    if st.hitBudget <= 0 then
      st.stats.hitsDropped = st.stats.hitsDropped + 1
      return
    end
    st.hitBudget = st.hitBudget - 1
  elseif e.kind == "confirmed" then
    st.stats.confirmed = st.stats.confirmed + 1
  end
  send(c, "obstacle", {phase = e.kind, d = round(cl.s - sFront), lat = round(cl.lat), h = cl.h,
    pos = {round(cl.x), round(cl.y), round(cl.z)}, hits = cl.hits})
end

local function percentile(list, q)
  local n = #list
  if n == 0 then return nil end
  local s = {}
  for i = 1, n do s[i] = list[i] end
  table.sort(s)
  return s[clamp(floor(q * n + 0.5), 1, n)]
end

local function sendStats(c)
  local s = st.stats
  if s.frames == 0 then return end
  local real = s.real > 0 and s.real or nil
  send(c, "scan", {frames = s.frames, real_s = round(s.real, 1),
    rays_s = real and round((s.rays + s.surfaceRays) / real, 0) or nil,
    surface_rays_s = real and round(s.surfaceRays / real, 0) or nil,
    surface_miss_s = real and round(s.surfaceMiss / real, 0) or nil,
    ms_p50 = percentile(s.ms, 0.5), ms_p95 = percentile(s.ms, 0.95), ms_max = percentile(s.ms, 1),
    confirmed = s.confirmed, hits_dropped = s.hitsDropped, enabled = st.enabled,
    probe_rays_s = real and round(s.probeRays / real, 0) or nil,
    ground_rays_s = real and round(s.groundRays / real, 0) or nil,
    edge_rays_s = real and round(s.edgeRays / real, 0) or nil,
    probes = s.probes, probe_s_max = s.probeSMax and round(s.probeSMax, 2) or nil, grounds = s.grounds,
    reach_p50 = s.reaches[1] and round(percentile(s.reaches, 0.5), 0) or nil,
    reach_max = s.reaches[1] and round(percentile(s.reaches, 1), 0) or nil,
    reach_cap_min = s.reachCapMin and round(s.reachCapMin, 0) or nil,
    t_rev_max = s.tRevMax and round(s.tRevMax, 3) or nil,
    far_rays_s = real and round(s.farRays / real, 0) or nil,
    budget_frames = s.budgetFrames, slice_cut = s.sliceCut})
  st.stats = newStats()
end

local function scanRange(from, to, heights, hits, latCenter)
  if to <= from then return end
  local path = st.path
  local found, stats = O.scan(function(s) return P.pointAt(path, s) end, from, to, st.cast,
    {chunk = CHUNK, lanes = LANES, heights = heights, halfWidth = st.halfWidth, margin = MARGIN,
      latCenter = latCenter, surface = st.surface})
  for _, h in ipairs(found) do hits[#hits + 1] = h end
  st.stats.rays = st.stats.rays + stats.rays
  st.stats.surfaceRays = st.stats.surfaceRays + stats.surfaceRays
  st.stats.surfaceMiss = st.stats.surfaceMiss + stats.surfaceMiss
  return stats.rays
end

local function keep(list, x)
  if #list >= TIMING_CAP then table.remove(list, 1) end
  list[#list + 1] = x
end

-- The far part [nearEnd, nearEnd + farLen]: the next slice of the sweep. The
-- cursor is the previous slice's end, metres beyond nearEnd; the car moved adv
-- m since, so the slice starts that much nearer to stay contiguous on the road.
-- A sweep ends when the cursor passes farLen; the next one starts at nearEnd.
local function farSlice(nearEnd, farLen, sEnd, dt, adv, hits, latCenter)
  local s = st.stats
  if farLen <= 0 then
    st.cursor, st.sweepStart = 0, nil
    return
  end
  if st.cursor >= farLen then
    if st.sweepStart then s.tRevMax = max(s.tRevMax or 0, st.clock - st.sweepStart) end
    st.cursor, adv, st.sweepStart = 0, 0, st.clock
  end
  st.sweepStart = st.sweepStart or st.clock
  local from = max(0, st.cursor - adv)
  local want = st.cursor + max(CHUNK, farLen * FAR_HZ * SWEEP_MARGIN * dt)
  local to = min(want, from + FAR_SLICE_MAX)
  -- A frame longer than the estimate: the cursor advances less, no ray is skipped.
  if to < want - 1e-6 and nearEnd + to < sEnd then s.sliceCut = s.sliceCut + 1 end
  s.farRays = s.farRays + (scanRange(nearEnd + from, min(nearEnd + to, sEnd), HEIGHTS, hits, latCenter) or 0)
  st.cursor = to
end

-- One frame's scan; returns the nearest confirmed obstacle or nil.
local function scan(c, aBrake, car, skip, skipHit)
  local sFront, s = car.s, st.stats
  local a = num(aBrake) and aBrake or 0
  local tc = O.confirmTime(st.tRev)
  local reach = O.reach(car.v, a, tc, st.reachCap)
  if st.reachCap < O.reach(car.v, a, tc) then s.budgetFrames = s.budgetFrames + 1 end
  keep(s.reaches, reach)
  s.reachCapMin = min(s.reachCapMin or math.huge, st.reachCap)
  s.tRevMax = max(s.tRevMax or 0, 2 * c.simDt)
  local sEnd = min(sFront + reach, st.path.length)
  local latCenter = 0
  if st.latMode == "car" then
    local room = max(0, car.hw - st.halfWidth)
    latCenter = clamp(car.lat, -room, room)
  end
  local hits = {}
  st.parity = 1 - st.parity
  local nearEnd = min(sFront + NEAR_M, sEnd)
  scanRange(sFront, nearEnd, {HEIGHTS[st.parity + 1]}, hits, latCenter)
  farSlice(nearEnd, sEnd - nearEnd, sEnd, c.simDt, car.v * c.simDt, hits, latCenter)
  if skipHit then
    local kept = {}
    for _, h in ipairs(hits) do
      if not skipHit(h) then kept[#kept + 1] = h end
    end
    hits = kept
  end
  -- (a confirmed cluster ahead beyond the every-frame range keeps O.HOLD_S,
  -- 0.4.5 PF 3; a skipped cluster takes only hits at its face, PF fix 7)
  for _, e in ipairs(O.update(st.tr, hits, st.clock, sFront - BEHIND_M, nearEnd, skip)) do event(c, e, sFront) end
  local cl = O.nearest(st.tr, st.clock, sFront - BEHIND_M, skip, nearEnd)
  if not cl then return nil end
  return {id = cl.id, s = cl.s, d = cl.s - sFront, lat = cl.lat, h = cl.h, hits = cl.hits,
    x = cl.x, y = cl.y, z = cl.z, t = st.clock, age = st.clock - cl.last}
end

local function clusterById(id)
  for _, cl in ipairs(st.tr.clusters) do
    if cl.id == id then return cl end
  end
  return nil
end

-- The cell probe of cluster cl on the current window. The mapped table is
-- kept until the window or the cluster's face changes; age is updated in place.
local function probeView(pb, cl)
  if pb.state == "done" and pb.map then
    local v = pb.view
    if not v or v.cx ~= cl.x or v.cy ~= cl.y then
      local hit = P.project(st.path, cl.x, cl.y, nil, cl.z)
      v = PR.cellResult(pb, pb.map, hit.lat)
      v.cx, v.cy, v.t = cl.x, cl.y, pb.t
      pb.view = v
    end
    v.age = st.clock - pb.doneAt
    return v
  end
  local v = PR.cellResult(pb, nil)
  v.t = pb.t or st.clock - pb.startAt
  return v
end

-- (q129) The frame's ray budget for the cell and ground probes: PROBE_BUDGET, raised with the speed v
-- (m/s) above PROBE_V_MIN while an evasion's ground probe (fearless/evader, keys "evade<n>": the pass and evade
-- lines) of grounds (key -> probe) is still probing. The narrow meeting's ("meet:"), turn and crawl probes keep
-- the base budget and their tuned timing.
function M.probeBudget(v, grounds)
  if not (num(v) and v > PROBE_V_MIN) then return PROBE_BUDGET end
  for key, gp in pairs(grounds or {}) do
    if gp.state == "probing" and type(key) == "string" and key:sub(1, 5) == "evade" then
      return min(PROBE_BUDGET_MAX, PROBE_BUDGET + floor(PROBE_PER_MS * (v - PROBE_V_MIN)))
    end
  end
  return PROBE_BUDGET
end

-- Drops probes of clusters that are gone or behind the front, starts one for
-- every new confirmed cluster, then spends the frame's budget.
local function probes(car)
  local tr, sMin = st.tr, car and car.s - BEHIND_M or nil
  local function alive(cl)
    return cl and cl.confirmed and st.clock - cl.last <= tr.expire and (not sMin or cl.s >= sMin)
  end
  for id in pairs(st.probes) do
    if not alive(clusterById(id)) then st.probes[id] = nil end
  end
  local order = {}
  for _, cl in ipairs(tr.clusters) do
    if alive(cl) then
      local pb = st.probes[cl.id]
      if not pb then
        -- extend: the length probe (0.3.6 8.5) measures a long obstacle up
        -- to fearless/probe LONG_MAX within the same budget
        pb = PR.newCell(st.path, cl, {rng = st.rng, extend = true})
        if pb then
          pb.startAt, pb.map = st.clock, {shift = 0, s = cl.s}
          st.probes[cl.id] = pb
        end
      end
      if pb and pb.state == "probing" then order[#order + 1] = cl end
    end
  end
  table.sort(order, function(a, b) return a.s < b.s end)
  local budget, s = M.probeBudget(car and car.v, st.grounds), st.stats
  local function grounds(crawl)
    for _, key in ipairs(st.groundOrder) do
      if budget <= 0 then break end
      local gp = st.grounds[key]
      if gp.state == "probing" and (gp.crawl == true) == crawl then
        local used = PR.stepGround(gp, st.cast, budget)
        budget, s.groundRays = budget - used, s.groundRays + used
        if gp.state == "done" then s.grounds = s.grounds + 1 end
      end
    end
  end
  grounds(true) -- (q107: a standing car's crawl line first, cells over a ditch kept it waiting for seconds)
  for _, cl in ipairs(order) do
    if budget <= 0 then break end
    local pb = st.probes[cl.id]
    local used = PR.stepCell(pb, st.cast, budget)
    budget, s.probeRays = budget - used, s.probeRays + used
    if pb.state == "done" then
      pb.doneAt = st.clock
      pb.t = pb.doneAt - pb.startAt
      pb.map = PR.mapCell(pb, st.path)
      s.probes = s.probes + 1
      s.probeSMax = max(s.probeSMax or 0, pb.t)
    end
  end
  grounds(false)
  return budget
end

-- The edge probe's frame (budget: the probe rays left): it follows the
-- car's front on the probe's raw route.
local function edgeStep(car, budget)
  local pr = st.edge
  if not (pr and car and st.cast) then return end
  local carS = EDGE.project(pr, car.x, car.y)
  if not carS then return end
  st.edgeCarS = carS
  local used = EDGE.stepProbe(pr, st.cast, min(EDGE.BUDGET, max(budget, 0)), carS, car.v, nil, nil, nil,
    st.edgeFarT ~= nil and st.clock <= st.edgeFarT)
  st.stats.edgeRays = st.stats.edgeRays + used
end

-- One frame's work: the scan when the car is on the window's road, then the probes.
local function frame(c, aBrake, car, onRoad, skip, skipHit)
  local cost = c.cost
  local res
  if onRoad then
    if cost then cost:start("scan") end
    res = scan(c, aBrake, car, skip, skipHit)
    if cost then cost:stop("scan") end
  end
  local left = PROBE_BUDGET
  if st.probesOn then
    if cost then cost:start("probe") end
    left = probes(car)
    if cost then cost:stop("probe") end
  end
  if cost then cost:start("edge_probe") end
  edgeStep(car, left)
  if cost then cost:stop("edge_probe") end
  if res then
    local pb, cl = st.probes[res.id], clusterById(res.id)
    if pb and cl then res.probe = probeView(pb, cl) end
  end
  return res
end

-- A paused frame (dt 0) scans nothing and keeps the last answer. A scan that
-- fails (an unexpected castRayStatic result) turns scanning off for the run
-- and is reported (limits().failed): the game AI goes on without it, the own
-- AI, whose speed relies on it, stops.
function M.tick(runId, c, aBrake, skip, skipHit)
  if not st or st.runId ~= runId or not st.path then return nil end
  if not st.enabled then
    -- the scan is off: only the edge probe (its own errors end it alone)
    if st.edge and c.live and num(c.simDt) and c.simDt > 0 then
      if c.cost then c.cost:start("edge_probe") end
      local okE = pcall(function() edgeStep(frontOnPath(), PROBE_BUDGET) end)
      if c.cost then c.cost:stop("edge_probe") end
      if not okE then st.edge = nil end
    end
    return nil
  end
  if not (c.live and num(c.simDt) and c.simDt > 0) then return st.nearest end
  local s = st.stats
  local realDt = num(c.realDt) and c.realDt or 0
  s.real, st.hitT = s.real + realDt, st.hitT + realDt
  if st.hitT >= 1 then st.hitT, st.hitBudget = 0, HIT_EVENTS_PER_S end
  st.clock = st.clock + c.simDt
  pushDt(c.simDt)
  -- A car off the window's road (the game AI on its own route after the GPS
  -- destination changed) scans nothing: the window is another road.
  local car = frontOnPath()
  retime(car and car.v)
  local onRoad = car and car.dist <= abs(car.lat) + BEYOND_M and abs(car.lat) <= car.hw + ROAD_LAT
  local before = s.probeRays + s.groundRays + s.edgeRays
  if st.timer then pcall(function() st.timer:reset() end) end
  local ok, res = pcall(frame, c, aBrake, car, onRoad, type(skip) == "function" and skip or nil,
    type(skipHit) == "function" and skipHit or nil)
  -- A frame counts (and is timed) when it scanned or probed.
  if onRoad or not ok or s.probeRays + s.groundRays + s.edgeRays > before then
    local okT, ms = false, nil
    if st.timer then okT, ms = pcall(function() return st.timer:stop() end) end
    if okT and num(ms) then
      if #s.ms >= TIMING_CAP then table.remove(s.ms, 1) end
      s.ms[#s.ms + 1] = round(ms, 3)
    end
    s.frames = s.frames + 1
  end
  st.scanned = ok and onRoad and true or false
  if not ok then
    st.enabled, st.nearest, st.failed = false, nil, true
    if c.sendError then pcall(c.sendError, "obstacle_scan", res, runId) end
    sendStats(c)
    return nil
  end
  st.nearest = res
  if s.real >= STATS_S then sendStats(c) end
  return st.nearest
end

-- The scan's guarantees for the driver's speed (see the header), or nil.
function M.limits(runId)
  if not st or st.runId ~= runId or not st.option then return nil end
  return {reach = st.reachCap, tConfirm = O.confirmTime(st.tRev), tRev = st.tRev,
    scanned = st.scanned, failed = st.failed}
end

-- The cell probe of cluster id on the current window, or nil.
function M.probeResult(runId, id)
  if not st or st.runId ~= runId or not st.path then return nil end
  local pb, cl = st.probes[id], nil
  if pb then cl = clusterById(id) end
  if not cl then return nil end
  return probeView(pb, cl)
end

-- Starts a ground probe of line (world points {x, y, z} in driving order, z =
-- the window's nav height: evade.line). The same key while it runs keeps it;
-- a finished key starts again. False for bad arguments or no scanning.
-- opts.swept: the swept-width probe of a shoulder (opts.sweptL / sweptR: per
-- side), opts.kerb its low kerb chords, opts.refStep a road line's ground
-- reference every refStep, opts.crawl / opts.over the crawl and its over mode
-- (fearless/probe newGround).
function M.groundProbe(runId, key, line, opts)
  if not st or st.runId ~= runId or not st.enabled or key == nil then return false end
  local old = st.grounds[key]
  if old and old.state == "probing" then return true end
  local o = type(opts) == "table" and opts or {}
  local gp = PR.newGround(line, st.halfWidth, {rng = st.rng, swept = o.swept, sweptL = o.sweptL, sweptR = o.sweptR,
    kerb = o.kerb == true or nil, scanSwept = o.scanSwept == true or nil, refStep = o.refStep,
    crawl = o.crawl, over = o.over}) -- (q134c)
  if not gp then return false end
  if not old then st.groundOrder[#st.groundOrder + 1] = key end
  st.grounds[key] = gp
  return true
end

-- nil (unknown key) | {state = "probing"} | {state = "done", ok, reason, rays}
function M.groundResult(runId, key)
  if not st or st.runId ~= runId or key == nil then return nil end
  local gp = st.grounds[key]
  return gp and PR.groundResult(gp) or nil
end

-- Drops the ground probe of key, or all of them for a nil key.
function M.groundCancel(runId, key)
  if not st or st.runId ~= runId then return end
  if key == nil then
    st.grounds, st.groundOrder = {}, {}
    return
  end
  if not st.grounds[key] then return end
  st.grounds[key] = nil
  for i, k in ipairs(st.groundOrder) do
    if k == key then table.remove(st.groundOrder, i) break end
  end
end

-- A ray caster (cast(origin, dir, len) -> distance) for the own driver's
-- start probe of the road edges (fearless/edge probeStart), which runs
-- before begin; nil without castRayStatic.
function M.caster()
  local ok, cast = pcall(newCaster)
  return ok and cast or nil
end

-- A new edge probe of a window (pts: its raw points {x, y, z, hw,
-- hwGiven}) into the run's edge map (fearless/edge newMap); the old
-- window's probe ends (its results stay in the map). False without a run
-- or for bad arguments.
-- (q124c) The near plan's request for the far survey (fearless/edge REACH_FAR_T): kept FAR_HOLD s.
function M.edgeFar(runId)
  if not st or st.runId ~= runId then return end
  st.edgeFarT = st.clock + EDGE.FAR_HOLD
end

function M.edgeWindow(runId, pts, map)
  if not st or st.runId ~= runId or not st.cast then return false end
  st.edge, st.edgeCarS = EDGE.newProbe(pts, map), nil
  return st.edge ~= nil
end

-- The edge probe's state: fearless/edge probeResult + carS (the car's
-- front on the probe's raw route, nil before its first frame) and ahead
-- (front - carS: the accepted reach ahead of the car, m), or nil.
function M.edgeResult(runId)
  if not st or st.runId ~= runId or not st.edge then return nil end
  local res = EDGE.probeResult(st.edge)
  res.carS = st.edgeCarS
  if res.front and st.edgeCarS then res.ahead = max(0, res.front - st.edgeCarS) end
  return res
end

function M.finish(runId, c)
  if not st or st.runId ~= runId then return end
  sendStats(c)
  st = nil
end

-- The confirmed obstacles now, for the display (fearless_vdraw): a copy
-- {id, s, x, y, z, h} of every confirmed cluster that has not expired (as
-- O.nearest takes them, without its distance filter), in the tracker's
-- order; an empty list without a run. Reads only: the scan is not touched.
function M.confirmed()
  local out = {}
  local tr = st and st.tr
  if not tr then return out end
  for _, cl in ipairs(tr.clusters) do
    if cl.confirmed and st.clock - cl.last <= tr.expire then
      out[#out + 1] = {id = cl.id, s = cl.s, x = cl.x, y = cl.y, z = cl.z, h = cl.h}
    end
  end
  return out
end

-- For the tests.
function M.debugState() return st end

return M
