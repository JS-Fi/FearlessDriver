-- fearless/traffic: the other cars around the own driver (docs/v0.4-traffic-
-- plan.md 3.2, 3.3, 10.1, 10.7, 10.10). Pure maths, no game globals:
-- fearless_vtraffic feeds it mapmgr.getObjects() already converted.
--
--   new(style)                   tracking state T (style: fearless/style)
--   track(T, list, now)          list = {{id, pos, vel, dir, up, len, wid, parked,
--                                damage}, ...} (pos, vel, dir: {x, y, z}; len, wid
--                                may be nil): every listed car is tracked, `active`
--                                plays no part (it is "a player sits in it", 10.1). A
--                                car not listed for LOST_S is dropped; one whose place
--                                jumps more than JUMP_M from where its velocity took it
--                                (a respawn) starts a new track (gen + 1). A velocity
--                                beyond V_MAX is not taken (a respawn's teleport frame,
--                                0.4.3 5e case E vl 26471): the frame is tr.velBad (the
--                                velocity unknown) and the track keeps its previous valid
--                                velocity (0 on a track that never had one, its stillFor
--                                not grown); the next valid sample clears it.
--                                (0.4.8 fix B, F4) tr.vUnk: a restarted track (gen > 1:
--                                a respawn's jump, a return after a loss) whose samples all
--                                read under SLOW_V (a valid velocity), for VUNK_S after its first fix
--                                (a respawn's v 0): no stillFor / slowFor growth, never
--                                still in classify ("stopped" waits for its later
--                                sample), fearless/guard leadStop skips it beyond the own
--                                stop's reach, fearless/pass takes no lead / group car from it.
--                                tr.slowFor: s the speed has stayed under SLOW_V (0 from
--                                the first sample at or over it; fearless/reserve stopped). A first
--                                observation with a plausible velocity is trusted. The
--                                users read velBad conservatively (fearless/guard: a
--                                standing lead, fearless/pass: no lead to pass,
--                                fearless/reserve: a car facing us refuses). A heading
--                                not measured (no dir, no valid velocity at HEAD_V)
--                                takes the last measured one; a track that never had
--                                one gets 0 and tr.dirBad (its heading, and so its
--                                class, a default).
--   project(T, centre, ego, rhd) every track onto the road's centre line (the window's
--                                raw points {x, y, z, hw, lf, lb}, not the driving
--                                line): s along it, d (right-positive), dpsi (heading
--                                minus the tangent), ds = s - the ego's s. Continuity:
--                                a known track is searched within NEAR_S of its last s
--                                (on a new centre: from its last foot point), only a
--                                new or jumped one along the whole centre, so the
--                                other branch of a hairpin or loop never wins.
--                                tr.fresh, tr.dFix: see FRESH_DS (0.4.4 P2).
--                                tr.accel: the speed's rate (m/s^2, ACCEL_K smoothed).
--   classify(T)                  tr.class: lead, oncoming, crossing, behind, parked,
--                                stopped or off (plan 3.2); T.stats counts them
--   predict(T, tr, t, out, opts) {x, y, z, yaw, hl, hw} at t s: a car on the road
--                                along the centre at its own d with v cos(dpsi), the
--                                others at constant velocity in the world (turning at
--                                omega for at most OMEGA_T s); hl, hw grow with the
--                                uncertainty (plan 3.3; opts.lat0: its base sideways)
--   sweep(egoAt, otherAt, t0, t1, opts) the first time two moving boxes overlap,
--                                or nil (10.10): see below
--   overlap(a, b, pad, dz)       2D OBB test of {x, y, z, yaw, hl, hw}
-- Nothing here steers or brakes: fearless/guard decides with it (0.4.0 10.2).
local M = {}

local LANES = require("fearless/lanes")

M.LOST_S = 1            -- s without an update: the track is dropped
M.JUMP_M = 30           -- m off the velocity's prediction: a respawn, a new track
M.KEEP_MAX_S = 8       -- s: a track kept through a bad read (opts.keep) is dropped after this long unseen (q143)
M.STALL_S = 2           -- s: a track's reported speed is checked against its travel over this window (q143)
M.STALL_MIN_M = 6       -- m: ... when the reported speed covers at least this much of it
M.STALL_RATIO = 0.15    -- ... and the position moved under this share of that travel: the speed is no car's (q143)
M.STALL_GAP_S = 0.5     -- s: a sample after a longer gap restarts the window (the gap is no travel; q143 review)
-- (0.4.4 P2) a fresh track's lateral place: a respawned one (gen > 1) or a
-- new id first projected within FRESH_DS of the own car is fresh, its first
-- fixes' d not trusted; tr.dFix counts its fixes in a row whose d agrees with
-- the previous fix's within D_AGREE (1 = the first one); fearless/guard holds
-- a lateral conflict with it until SETTLE_FIXES (guard.lua)
-- (Codex review of P2: a fresh track is fresh for a bounded time only, and
-- every new track, a returning one's new generation too, must pass the
-- distance test) tr.freshT = the first fix's time; tr.fresh ends for good
-- (never re-armed on the same generation) at FRESH_FIXES agreeing fixes or
-- FRESH_S after the first fix, whatever d does
M.FRESH_DS = 150        -- m: a new track first projected this near (along the centre) appeared, it did not drive in
M.FRESH_S = 0.4         -- s: a track is fresh at most this long after its first fix
M.CALM_V = 0.25         -- m/s: tr.calmT runs while its sideways speed towards the own side is under this (q142)
M.FRESH_FIXES = 3       -- agreeing fixes in a row: settled (fearless/guard SETTLE_FIXES)
-- (Codex re-review of P1c) T.clock = the latest observation's time (M.track);
-- a track not observed within SEEN_S of it is no longer fresh (fearless/guard
-- never holds a brake for it): freshness ended only on new fixes before
M.SEEN_S = 0.2          -- s
M.D_AGREE = 0.35        -- m: two fixes' d this close agree (a lane change moves ~0.1 m per 10 Hz fix)
M.V_MAX = 100           -- m/s: a GE velocity beyond this is no car's (a respawn's teleport over a frame)
M.STILL_V = 0.3         -- m/s: below this a car stands still (stillFor grows)
M.SLOW_V = 2.5          -- m/s: below this a car creeps or stands (slowFor grows; 0.4.7 pass-047, fearless/reserve
                        -- stopped: the Earth 16:08 cars standing beside the road read 0.0-2.0 m/s)
M.ACCEL_K = 0.5         -- tr.accel's smoothing per fix (0.4.5 PD review: a lead's observed braking)
M.PARK_V = 1            -- m/s: isParked counts only below this (api-notes: isParked alone is not trusted)
M.PARK_STILL_S = 5      -- s standing still: parked without isParked
-- (0.4.8 fix B, F4) s: a respawned track (gen > 1) whose samples all read under SLOW_V is "speed unknown" (tr.vUnk) this long
-- after its first fix: pooled traffic respawns a car with v 0 on its first samples (29.11.: 26192 at 396.07 read
-- 0 then 15 m/s), so no stillness, no "stopped" class and no slowFor before a sample this late confirms it
M.VUNK_S = 0.9
-- (q126) The PC logs of 7.12. (43 of 193 leads first seen over 120 m away): a respawned car's velocity is its old one for
-- a sample or two (from behind us, so often the other way), then 0 rising to ~9 m/s over 0.6-0.8 s, then it is set to its
-- driving speed at once (10-26 m/s). Read as it was, the own car braked at full for a standing car or took a motorway
-- for two-way. A jumped track with a measured heading and less than SPAWN_KNOWN along it drives SPAWN_V along it and
-- is tr.vUnk, until the velocity is settled (a step up of SPAWN_STEP, or SPAWN_KNOWN from SPAWN_OLD_S on) or VUNK_S
M.SPAWN_V, M.SPAWN_STEP, M.SPAWN_KNOWN, M.SPAWN_OLD_S = 15, 7, 10, 0.15
M.SPAWN_MIN = 100 -- m: only this far from the own car (the game respawns at 140-400 m); nearer the sample stands
M.SPAWN_SLOW_S = 3 -- s: ... and slows from that set speed to the road's for this long (fearless_vown leadBraking)
M.PARK_EDGE = 0.6       -- m: a parked car's outer side is this near the road edge (a car in its lane centre is not)
M.OMEGA_MAX = 0.5       -- rad/s: the most yaw rate a prediction turns at ...
M.OMEGA_T = 3           -- s: ... and for at most this long
M.ROAD_MARGIN = 3       -- m: |d| <= hw + this is on the road
M.ROAD_DZ = 3           -- m: farther above or below the centre is another level
M.LEAD_DEG = 35         -- |dpsi| below: lead (ahead) ...
M.ONCOMING_DEG = 145    -- ... above: oncoming
M.CROSS_T = 6           -- s: a crossing car's prediction must reach the road within this
M.CROSS_DT = 0.5        -- s: its sampling
M.HEAD_V = 1            -- m/s: from this speed the heading is the velocity's, below it the body's
M.NEAR_S = 50           -- m: a known track's projection is searched this far around its last s
M.REHINT_M = 20         -- m: a local projection farther than hw + this falls back to the whole centre
M.DEFAULT_LEN = 4.5     -- m: a car without its dimensions (fearless_vobstacle's defaults)
M.DEFAULT_WID = 1.9
-- m: both cars' mirrors together between the bodies in a narrow meeting
-- (each about 0.1 m beyond its node box: getInitialWidth / getObject-
-- InitialWidth leave them out; a luxsedan 1.95 m, full-size sedans 0.08-
-- 0.14 m of mirror a side). Mirrors touched at a modelled 0.45 m side gap
-- in the 0.4.2 play test. Only the narrow meeting's envelope adds it
-- (fearless_vown meetEnv: the meeting's inner bound, B1's room and stop);
-- M.predict's box (the guard, reservations, passes, crossings) keeps the
-- body width and its own uncertainty. tr.wid stays the body (the classes).
M.MIRROR_PAD = 0.2
M.DEFAULT_HW = 3.5      -- m: a centre point without a half-width
M.UNC_LAT0 = 0.5        -- m: a prediction's sideways uncertainty at t = 0 ...
M.UNC_LAT_RATE = 0.15   -- m/s: ... growing this much a second
M.UNC_LON = 0.03        -- along: 0.3 * v * t * 0.1 (plan 3.3)
M.SWEEP_STEP = 1        -- m: the most relative travel between two sweep samples
M.SWEEP_ROT = 0.1       -- rad: the most relative turn between two sweep samples
M.SWEEP_DT_MAX = 0.25   -- s: the longest sweep step (a first guess, halved as needed)
M.SWEEP_DT_MIN = 1e-3   -- s
M.SWEEP_REFINE = 10     -- bisections of the first overlap's time
M.SWEEP_SKIP_M = 1      -- m: a skip (opts.vRel) leaves this much of the discs' gap unspent
M.SWEEP_TOUCH_M = 0.05  -- m: a SWEEP_DT_MIN step's widening counts as a touch up to this

local abs, sqrt, atan2, cos, sin, min, max, pi, floor =
  math.abs, math.sqrt, math.atan2, math.cos, math.sin, math.min, math.max, math.pi, math.floor
local LEAD_COS, ONC_COS = cos(math.rad(M.LEAD_DEG)), cos(math.rad(M.ONCOMING_DEG))

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function wrap(a)
  a = (a + pi) % (2 * pi)
  if a < 0 then a = a + 2 * pi end
  return a - pi
end

local function xyz(v)
  if v == nil then return nil end
  local ok, x, y, z = pcall(function() return v.x, v.y, v.z end)
  if ok and finite(x) and finite(y) then return x, y, finite(z) and z or 0 end
  return nil
end

function M.new(style)
  return {style = type(style) == "table" and style or {}, tracks = {}, gens = {}, cpts = nil, centre = nil,
    serial = 0, ego = nil, rhd = false, stats = {tracked = 0, classes = {}, ms = 0}}
end

-- Tracking ------------------------------------------------------------------------------------

-- opts.keep (0.4.4 P6b 5: a read that missed cars, fearless_vtraffic):
-- no track drops out for LOST_S meanwhile (missing is not gone; the aged
-- tracks are predicted at their real age).
function M.track(T, list, now, opts)
  if type(T) ~= "table" or not finite(now) then return T end
  if not finite(T.clock) or now > T.clock then T.clock = now end
  for _, e in ipairs(type(list) == "table" and list or {}) do
    local id = e.id
    local x, y, z = xyz(e.pos)
    if id ~= nil and x then
      local vx, vy, vz = xyz(e.vel)
      vx, vy, vz = vx or 0, vy or 0, vz or 0
      local hx, hy = xyz(e.dir)
      local tr = T.tracks[id]
      local dt = tr and now - tr.t or 0
      local jump = false
      if tr and dt > 0 then
        local px, py, pz = tr.x + tr.vx * dt, tr.y + tr.vy * dt, tr.z + tr.vz * dt
        local jx, jy, jz = x - px, y - py, z - pz
        if sqrt(jx * jx + jy * jy + jz * jz) > M.JUMP_M then tr, jump = nil, true end
      elseif tr then
        dt = 0
      end
      if not tr then
        local gen = (T.gens[id] or 0) + 1
        T.gens[id] = gen
        tr = {id = id, gen = gen, first = now, stillFor = 0, slowFor = 0, omega = 0,
          spawn = (jump or gen > 1) and {} or nil} -- (gen > 1: back after a loss, maybe elsewhere)
        T.tracks[id] = tr
        dt = 0
      end
      local bad = vx * vx + vy * vy + vz * vz > M.V_MAX * M.V_MAX
      if bad then
        -- (tr.vx is the last valid sample's, or 0 when the track never had one)
        vx, vy, vz = tr.vx or 0, tr.vy or 0, tr.vz or 0
        tr.velBad = true
      else
        tr.velBad, tr.velOk = nil, true
      end
      local speed = sqrt(vx * vx + vy * vy)
      local sp, guess = tr.spawn, false
      if sp and sp.guess then tr.accel, tr.speed = 0, nil end -- (no rate from a guessed speed)
      if sp and not sp.known and now - tr.first < M.VUNK_S and hx and hx * hx + hy * hy > 1e-6 then
        local l = sqrt(hx * hx + hy * hy)
        local raw = bad and 0 or (vx * hx + vy * hy) / l
        sp.known = not bad and (sp.raw and raw - sp.raw >= M.SPAWN_STEP and raw >= M.SLOW_V
          or raw >= M.SPAWN_KNOWN and now - tr.first >= M.SPAWN_OLD_S) or nil
        local eg = T.egoPose
        guess = not sp.known and raw < M.SPAWN_KNOWN and type(eg) == "table" and finite(eg.x) and finite(eg.y)
          and (x - eg.x) ^ 2 + (y - eg.y) ^ 2 > M.SPAWN_MIN * M.SPAWN_MIN
        sp.raw = raw
        if guess then vx, vy, vz, speed = hx / l * M.SPAWN_V, hy / l * M.SPAWN_V, 0, M.SPAWN_V end
      end
      if sp then sp.guess = guess end
      local byaw = nil
      if hx and (hx * hx + hy * hy) > 1e-6 then byaw = atan2(hy, hx) elseif speed >= M.HEAD_V then byaw = atan2(vy, vx) end
      -- (no heading measured now: the last one, or 0 on a track that never
      -- had one: tr.dirBad, its heading a default, read as unknown with
      -- velBad by fearless/reserve; re-review 3 of 5e/5f #1)
      if byaw then tr.dirBad = nil elseif not tr.byaw or tr.dirBad then tr.dirBad = true end
      byaw = byaw or tr.byaw or 0
      if dt > 0 and tr.byaw then
        tr.omega = max(-M.OMEGA_MAX, min(M.OMEGA_MAX, wrap(byaw - tr.byaw) / dt))
      end
      -- (0.4.8 fix B, F4) a new track's slow first samples: the speed unknown until VUNK_S or a faster sample
      -- (a respawn: the track restarted, gen > 1, after a jump or a loss; never a rejected velocity, velBad's own)
      if dt == 0 and tr.first == now then tr.vUnk = (tr.gen > 1 and not bad and speed < M.SLOW_V) or nil end
      if guess then tr.vUnk = true
      elseif tr.vUnk and (speed >= M.SLOW_V or now - tr.first >= M.VUNK_S) then tr.vUnk, dt = nil, 0 end
      -- (q143) a velocity the position does not follow: the reported speed over a STALL_S window moved the car
      -- under STALL_RATIO of its travel (ge_t 859-874: s frozen at 9.48 for 15 s at a reported 10-13 m/s, the
      -- corner wait held by a car that was not going anywhere). Its speed is then the observed one: standing
      -- (stillFor runs, the standing waits and their escalation see it) until the position moves with it again.
      if tr.mvT == nil then
        tr.mvT, tr.mvX, tr.mvY, tr.mvExp = now, x, y, 0
      else
        local gap = dt > M.STALL_GAP_S
        if gap or dt > 0 and not (tr.vUnk or (bad and not tr.velOk)) then
          -- (q143 review) an observation gap restarts the window (its travel is unknown, it does not count); a
          -- stall is released, also across a gap, only where the position followed the reported speed since the
          -- previous fix (tr.x, tr.y: not yet overwritten); a gap alone does not drop a stall
          local trav = speed * dt
          local follows = trav >= 0.05 and sqrt((x - tr.x) ^ 2 + (y - tr.y) ^ 2) >= M.STALL_RATIO * trav
          if not gap then tr.mvExp = tr.mvExp + trav end
          local release = follows and tr.vStall
          if release then tr.vStall = nil end
          if gap or release then tr.mvT, tr.mvX, tr.mvY, tr.mvExp = now, x, y, 0 end
        end
        if now - tr.mvT >= M.STALL_S then
          local pg = sqrt((x - tr.mvX) ^ 2 + (y - tr.mvY) ^ 2)
          tr.vStall = (tr.mvExp >= M.STALL_MIN_M and pg < M.STALL_RATIO * tr.mvExp) or nil
          tr.mvT, tr.mvX, tr.mvY, tr.mvExp = now, x, y, 0
        end
      end
      if tr.vStall then vx, vy, vz, speed = 0, 0, 0, 0 end
      if (bad and not tr.velOk) or tr.vUnk then -- (an unknown speed: no stillness either way)
      elseif speed < M.STILL_V then tr.stillFor = tr.stillFor + dt else tr.stillFor = 0 end
      if (bad and not tr.velOk) or tr.vUnk then
      elseif speed < M.SLOW_V then tr.slowFor = (tr.slowFor or 0) + dt else tr.slowFor = 0 end
      -- (0.4.5 PD review) the speed's rate, smoothed (ACCEL_K per fix; 0 on a new
      -- track or a velocity not measured): a lead's braking for fearless/guard egoTrack
      if dt > 0 and not bad and tr.speed then
        tr.accel = (tr.accel or 0) + M.ACCEL_K * ((speed - tr.speed) / dt - (tr.accel or 0))
      elseif not tr.accel then
        tr.accel = 0
      end
      tr.x, tr.y, tr.z, tr.vx, tr.vy, tr.vz, tr.speed, tr.byaw = x, y, z, vx, vy, vz, speed, byaw
      tr.myaw = speed >= M.HEAD_V and atan2(vy, vx) or byaw
      tr.len = finite(e.len) and e.len > 0 and e.len or M.DEFAULT_LEN
      tr.wid = finite(e.wid) and e.wid > 0 and e.wid or M.DEFAULT_WID
      -- (false: a default stands in for a dimension not read, P6b 3)
      tr.dimsKnown = finite(e.len) and e.len > 0 and finite(e.wid) and e.wid > 0
      tr.parked = e.parked == true
      tr.damage = e.damage
      tr.t = now
    end
  end
  local keep = type(opts) == "table" and opts.keep == true
  for id, tr in pairs(T.tracks) do
    if now - tr.t > (keep and M.KEEP_MAX_S or M.LOST_S) then T.tracks[id] = nil end
    -- (0.4.8 fix D, M4) vUnk ends by the clock VUNK_S after the first fix, also on a retained track with no new
    -- sample (its last speed then stands: a really standing car is stopped from now on)
    if tr.vUnk and now - tr.first >= M.VUNK_S then
      tr.vUnk = nil
      local sp = tr.spawn
      if sp and sp.guess then -- (q126: its guessed speed ends as well)
        sp.guess = false
        tr.vx, tr.vy, tr.vz, tr.speed = cos(tr.byaw) * sp.raw, sin(tr.byaw) * sp.raw, 0, abs(sp.raw)
        tr.myaw = sp.raw <= -M.HEAD_V and wrap(tr.byaw + pi) or tr.byaw
      end
    end
  end
  return T
end

-- The centre line -----------------------------------------------------------------------------

local function setCentre(T, pts)
  local S, n = {0}, 0
  for i = 2, #pts do
    local a, b = pts[i - 1], pts[i]
    local dx, dy = b.x - a.x, b.y - a.y
    S[i] = S[i - 1] + sqrt(dx * dx + dy * dy)
  end
  n = #pts
  T.serial = T.serial + 1
  T.cpts, T.centre = pts, {pts = pts, S = S, n = n, serial = T.serial}
end

local function hwOf(p) return finite(p.hw) and p.hw > 0 and p.hw or M.DEFAULT_HW end

-- Projection of (x, y) on segment i (i .. i+1); the first and last segments
-- extend beyond the centre's ends. Returns dist, s, d, t, tx, ty.
local function onSegment(C, i, x, y)
  local a, b = C.pts[i], C.pts[i + 1]
  local dx, dy = b.x - a.x, b.y - a.y
  local l2 = dx * dx + dy * dy
  if l2 < 1e-12 then
    local ex, ey = x - a.x, y - a.y
    return sqrt(ex * ex + ey * ey), C.S[i], 0, 0, 0, 1
  end
  local l = sqrt(l2)
  local tx, ty = dx / l, dy / l
  local t = ((x - a.x) * dx + (y - a.y) * dy) / l2
  if t < 0 and i > 1 then t = 0 end
  if t > 1 and i < C.n - 1 then t = 1 end
  local fx, fy = a.x + dx * t, a.y + dy * t
  local ex, ey = x - fx, y - fy
  local dist = sqrt(ex * ex + ey * ey)
  return dist, C.S[i] + t * l, ex * ty - ey * tx, t, tx, ty
end

-- The first index whose S is >= s (binary search).
local function indexAt(C, s)
  local lo, hi = 1, C.n
  while lo < hi do
    local mid = floor((lo + hi) / 2)
    if C.S[mid] < s then lo = mid + 1 else hi = mid end
  end
  return lo
end

-- Nearest projection of (x, y) on the segments i0 .. i1.
local function search(C, x, y, i0, i1)
  local best = nil
  for i = max(1, i0), min(C.n - 1, i1) do
    local dist, s, d, t, tx, ty = onSegment(C, i, x, y)
    if not best or dist < best.dist then
      best = best or {}
      best.dist, best.s, best.d, best.t, best.i, best.tx, best.ty = dist, s, d, t, i, tx, ty
    end
  end
  return best
end

local function searchNear(C, x, y, s)
  local i0 = indexAt(C, s - M.NEAR_S) - 1
  local i1 = indexAt(C, s + M.NEAR_S)
  return search(C, x, y, i0, i1)
end

-- The centre's values at a projection: hw, z, lanes (from the segment's start).
local function decorate(C, pr)
  local a, b = C.pts[pr.i], C.pts[pr.i + 1]
  local t = max(0, min(1, pr.t))
  pr.hw = hwOf(a) + (hwOf(b) - hwOf(a)) * t
  local za, zb = finite(a.z) and a.z or 0, finite(b.z) and b.z or 0
  pr.z = za + (zb - za) * t
  pr.lf, pr.lb = a.lf, a.lb
  pr.yaw = atan2(pr.ty, pr.tx)
  return pr
end

-- A projection with continuity: near the last s on the same centre, near
-- the last foot point's place on a new centre, else the whole centre.
local function projectWithHint(T, x, y, prev)
  local C = T.centre
  local pr = nil
  if prev and prev.serial == C.serial then
    pr = searchNear(C, x, y, prev.s)
  elseif prev and prev.fx then
    local h = search(C, prev.fx, prev.fy, 1, C.n - 1)
    if h then pr = searchNear(C, x, y, h.s) end
  end
  if pr then
    local hw = hwOf(C.pts[pr.i])
    if pr.dist > hw + M.REHINT_M then pr = nil end
  end
  pr = pr or search(C, x, y, 1, C.n - 1)
  if not pr then return nil end
  decorate(C, pr)
  pr.serial = C.serial
  pr.fx, pr.fy = x - pr.d * pr.ty, y + pr.d * pr.tx
  return pr
end

-- ego: {x, y, z, halfLen} (optional). rhd: left-hand traffic.
function M.project(T, centre, ego, rhd)
  if type(T) ~= "table" then return T end
  if rhd ~= nil then T.rhd = rhd == true end
  if type(centre) ~= "table" or #centre < 2 then
    T.centre, T.cpts = nil, nil
    for _, tr in pairs(T.tracks) do tr.pr = nil end
    return T
  end
  if centre ~= T.cpts then setCentre(T, centre) end
  T.egoPose = nil
  if type(ego) == "table" and finite(ego.x) and finite(ego.y) then
    T.ego = projectWithHint(T, ego.x, ego.y, T.ego)
    T.egoPose = ego
  end
  for _, tr in pairs(T.tracks) do
    local prev = tr.pr
    if prev and prev.gen ~= tr.gen then prev = nil end
    local pr = projectWithHint(T, tr.x, tr.y, prev)
    if pr then
      pr.gen = tr.gen
      local d0 = prev and tr.d
      tr.s, tr.d, tr.hw = pr.s, pr.d, pr.hw
      tr.dpsi = wrap(tr.myaw - pr.yaw)
      tr.cosPsi = cos(tr.dpsi)
      tr.ds = T.ego and pr.s - T.ego.s or nil
      -- (0.4.4 P2: the fixes whose d agrees; one count per observation)
      if tr.dFix == nil then
        tr.dFix, tr.dFixT, tr.freshT = 1, tr.t, tr.t
        tr.fresh = (finite(tr.ds) and abs(tr.ds) <= M.FRESH_DS) or nil
      elseif tr.dFixT ~= tr.t then
        tr.dFixT = tr.t
        tr.dFix = (finite(d0) and abs(pr.d - d0) <= M.D_AGREE) and tr.dFix + 1 or 1
      end
      local clock = finite(T.clock) and T.clock or tr.t
      if tr.fresh and (tr.dFix >= M.FRESH_FIXES or not (finite(tr.t) and finite(tr.freshT) and finite(clock))
          or clock - tr.freshT > M.FRESH_S or clock - tr.t > M.SEEN_S) then
        tr.fresh = nil
      end
      -- (q142) the sideways speed towards the own side, the time since it was last at least CALM_V (the
      -- guard's wide-lane tolerance wants a steady lateral place, not one calm sample): tr.calmT = the
      -- observation time the calm run began, nil while it drifts towards us or has no velocity
      -- The chain breaks (calmT restarts) at a gap over FRESH_S between observations, a new association
      -- (gen) or an invalid/drifting sample; evaluated once per observation, not per project call.
      if tr.calmSeen ~= tr.t or tr.calmGen ~= tr.gen then
        local vd = finite(tr.vx) and finite(tr.vy) and finite(pr.tx) and finite(pr.ty)
          and tr.vx * pr.ty - tr.vy * pr.tx or nil
        if vd and finite(tr.t) and (T.rhd and -vd or vd) < M.CALM_V and not (tr.velBad or tr.vUnk or tr.dirBad) then
          if tr.calmT == nil or tr.calmGen ~= tr.gen or not finite(tr.calmSeen) or tr.t - tr.calmSeen > M.FRESH_S then
            tr.calmT = tr.t
          end
        else
          tr.calmT = nil
        end
        tr.calmSeen, tr.calmGen = tr.t, tr.gen
      end
    end
    tr.pr = pr
  end
  return T
end

-- Prediction ----------------------------------------------------------------------------------

-- The centre's point at s with lateral d: x, y, z, tangent yaw.
local function along(C, s, d)
  local i = max(1, min(C.n - 1, indexAt(C, s) - 1))
  if C.S[i + 1] < s and i < C.n - 1 then i = i + 1 end
  local a, b = C.pts[i], C.pts[i + 1]
  local l = C.S[i + 1] - C.S[i]
  local dx, dy = b.x - a.x, b.y - a.y
  local tx, ty = 0, 1
  if l > 1e-9 then tx, ty = dx / l, dy / l end
  local t = l > 1e-9 and (s - C.S[i]) / l or 0
  local x, y = a.x + dx * t + d * ty, a.y + dy * t - d * tx
  local za, zb = finite(a.z) and a.z or 0, finite(b.z) and b.z or 0
  return x, y, za + (zb - za) * max(0, min(1, t)), atan2(ty, tx)
end

local ALONG = {lead = true, oncoming = true, stopped = true, behind = true}

-- tr at t s from its last observation into out (a new table when nil).
-- opts.lat0: the sideways uncertainty at t = 0 (default UNC_LAT0; the
-- vehicle guard's is style.guardLat0, fearless/guard), opts.latRate its
-- growth (default UNC_LAT_RATE).
function M.predict(T, tr, t, out, opts)
  out = out or {}
  t = finite(t) and max(0, t) or 0
  local v = tr.speed or 0
  local C, pr = T.centre, tr.pr
  if ALONG[tr.class] and C and pr then
    local s = pr.s + v * (tr.cosPsi or 1) * t
    local x, y, z, yaw = along(C, s, pr.d)
    out.x, out.y, out.z = x, y, z + (tr.z - pr.z)
    out.yaw = yaw + wrap(tr.byaw - pr.yaw)
  else
    local w, tt = tr.omega or 0, min(t, M.OMEGA_T)
    local h0 = tr.myaw or tr.byaw or 0
    local x, y
    if abs(w) > 1e-4 then
      local r = v / w
      x = tr.x + r * (sin(h0 + w * tt) - sin(h0))
      y = tr.y - r * (cos(h0 + w * tt) - cos(h0))
    else
      x, y = tr.x + v * cos(h0) * tt, tr.y + v * sin(h0) * tt
    end
    local h1 = h0 + w * tt
    x, y = x + v * cos(h1) * (t - tt), y + v * sin(h1) * (t - tt)
    out.x, out.y, out.z = x, y, tr.z + (tr.vz or 0) * t
    out.yaw = (tr.byaw or 0) + w * tt
  end
  out.hl = tr.len / 2 + M.UNC_LON * v * t
  local lat0 = opts and finite(opts.lat0) and opts.lat0 or M.UNC_LAT0
  local rate = opts and finite(opts.latRate) and opts.latRate or M.UNC_LAT_RATE
  out.hw = tr.wid / 2 + lat0 + rate * t
  return out
end

-- Classification ------------------------------------------------------------------------------

-- Is (x, y, z) on the road of the centre near prev (a projection)? Returns
-- the projection when it is.
local function onRoadAt(T, x, y, z, prev)
  local pr = projectWithHint(T, x, y, prev)
  if not pr then return nil end
  if abs(pr.d) > pr.hw + M.ROAD_MARGIN then return nil, pr end
  if abs(z - pr.z) > M.ROAD_DZ then return nil, pr end
  return pr, pr
end

-- A car off the road now: does its world prediction reach the road within CROSS_T?
local function crosses(T, tr)
  local v = tr.speed or 0
  if v < M.HEAD_V or not tr.pr then return false end
  -- coarse cut: it cannot reach the road within the horizon
  if abs(tr.pr.d) - tr.pr.hw - M.ROAD_MARGIN > v * M.CROSS_T + tr.len then return false end
  local class = tr.class
  tr.class = nil -- the world prediction
  local p, prev, hit = {}, tr.pr, false
  for k = 1, floor(M.CROSS_T / M.CROSS_DT + 0.5) do
    M.predict(T, tr, k * M.CROSS_DT, p)
    local on, pr = onRoadAt(T, p.x, p.y, p.z, prev)
    if on then hit = true break end
    prev = pr or prev
  end
  tr.class = class
  return hit
end

-- Is the car's body on the own half (the lanes' divider; the centre without lanes)?
local function ownSide(T, tr)
  local pr = tr.pr
  local div = LANES.divider(pr.lf, pr.lb, pr.hw, T.rhd)
  if pr.lf and pr.lb and pr.lb == 0 then return true end -- one way: all lanes are own
  div = div or 0
  local half = tr.wid / 2
  if T.rhd then return pr.d - half < div end
  return pr.d + half > div
end

local function classOf(T, tr)
  local pr = tr.pr
  if not pr then return "off" end
  local onRoad = abs(pr.d) <= pr.hw + M.ROAD_MARGIN and abs(tr.z - pr.z) <= M.ROAD_DZ
  tr.onRoad = onRoad
  -- (0.4.19) a car behind the own car is "behind" on or off the road: off the road it was "crossing"
  -- (a car slightly off the lane behind the own car: noise events with a negative sIn)
  local egoHalf = T.egoPose and finite(T.egoPose.halfLen) and T.egoPose.halfLen or M.DEFAULT_LEN / 2
  if tr.ds and tr.ds < -(egoHalf + tr.len / 2) then return "behind" end
  if not onRoad then return crosses(T, tr) and "crossing" or "off" end
  -- (0.4.8 fix B, F4: a slow first sample is no stillness, tr.vUnk)
  local still = (tr.speed or 0) < M.STILL_V and not tr.vUnk
  if ((tr.parked and (tr.speed or 0) < M.PARK_V) or tr.stillFor >= M.PARK_STILL_S)
    and abs(pr.d) + tr.wid / 2 > pr.hw - M.PARK_EDGE then
    return "parked"
  end
  if still and ownSide(T, tr) then return "stopped" end
  local cs = tr.cosPsi or 1
  if cs > LEAD_COS then return "lead" end
  if cs < ONC_COS then return "oncoming" end
  return "crossing"
end

function M.classify(T)
  if type(T) ~= "table" then return T end
  local classes, n = {}, 0
  for _, tr in pairs(T.tracks) do
    tr.class = classOf(T, tr)
    classes[tr.class] = (classes[tr.class] or 0) + 1
    n = n + 1
  end
  T.stats.tracked, T.stats.classes = n, classes
  return T
end

-- Swept conflict check ------------------------------------------------------------------------

-- Do the boxes a and b ({x, y, z, yaw, hl, hw}) overlap? pad widens b on
-- every side; |a.z - b.z| > dz (default ROAD_DZ) never overlaps (a bridge).
function M.overlap(a, b, pad, dz)
  pad = finite(pad) and pad or 0
  dz = finite(dz) and dz or M.ROAD_DZ
  if finite(a.z) and finite(b.z) and abs(a.z - b.z) > dz then return false end
  local bhl, bhw = b.hl + pad, b.hw + pad
  local cx, cy = b.x - a.x, b.y - a.y
  local ra, rb = a.hl * a.hl + a.hw * a.hw, bhl * bhl + bhw * bhw
  local d2 = cx * cx + cy * cy
  if d2 > ra + rb + 2 * sqrt(ra * rb) then return false end
  local ca, sa, cb, sb = cos(a.yaw), sin(a.yaw), cos(b.yaw), sin(b.yaw)
  local function apart(ux, uy)
    local ea = a.hl * abs(ca * ux + sa * uy) + a.hw * abs(-sa * ux + ca * uy)
    local eb = bhl * abs(cb * ux + sb * uy) + bhw * abs(-sb * ux + cb * uy)
    return abs(cx * ux + cy * uy) > ea + eb
  end
  return not (apart(ca, sa) or apart(-sa, ca) or apart(cb, sb) or apart(-sb, cb))
end

local function copyBox(src, dst)
  dst.x, dst.y, dst.z, dst.yaw, dst.hl, dst.hw = src.x, src.y, src.z, src.yaw or 0, src.hl, src.hw
  return dst
end

-- How far any point of box b (padded by pad) can have moved relative to box a
-- between the samples (a0, b0) and (a1, b1), in a's frame, for a time anywhere
-- between them (the motion taken as even within the step): the relative
-- travel of the centres, the relative turn times b's radius and a's own turn
-- times the centres' distance (a turning frame sweeps b around a's centre).
local function slack(a0, b0, a1, b1, pad)
  local mx = (b1.x - a1.x) - (b0.x - a0.x)
  local my = (b1.y - a1.y) - (b0.y - a0.y)
  local rot = abs(wrap((b1.yaw - a1.yaw) - (b0.yaw - a0.yaw)))
  local turn = abs(wrap(a1.yaw - a0.yaw))
  local c0x, c0y, c1x, c1y = b0.x - a0.x, b0.y - a0.y, b1.x - a1.x, b1.y - a1.y
  local c = sqrt(max(c0x * c0x + c0y * c0y, c1x * c1x + c1y * c1y))
  local rb = sqrt((b1.hl + pad) * (b1.hl + pad) + (b1.hw + pad) * (b1.hw + pad))
  return sqrt(mx * mx + my * my) + rot * rb + turn * c
end

-- egoAt(t), otherAt(t) -> {x, y, z, yaw, hl, hw} (they may reuse their
-- tables). The step adapts so that the relative travel stays within
-- opts.step (SWEEP_STEP) m and the relative turn within opts.rot
-- (SWEEP_ROT) rad. Between two samples the check is conservative (0.4.0
-- 10.7, review finding 1): a touch anywhere within [t, tn] means the boxes
-- at tn overlap once the other one is widened by the step's relative motion
-- (slack above; the boxes only grow with t), so a step whose widened boxes
-- overlap is halved and both halves checked again, down to SWEEP_DT_MIN; a
-- step that short whose boxes still overlap widened by at most SWEEP_TOUCH_M
-- counts as a touch at its start (a few cm of grazing: an early brake is the
-- safe side; a larger slack that short is a jump of the sampled boxes at a
-- path's corner, no motion). A brief
-- corner touch between two samples is thus never missed. opts.pad: the
-- tracking allowance on the other box; opts.dz: the level separation
-- (ROAD_DZ). opts.vRel (m/s, optional): a bound of how fast the two boxes'
-- bounding discs can close in (both speeds and the boxes' growth): while the
-- discs are apart by more than SWEEP_SKIP_M, the sweep jumps to the earliest
-- time they could touch (no overlap is possible before it), so a far car
-- costs a few samples instead of one per metre (0.4.0 10.6 decision 5); the
-- steps after the jump are checked as above. Returns the first overlap's
-- time (bisected) or nil.
function M.sweep(egoAt, otherAt, t0, t1, opts)
  opts = type(opts) == "table" and opts or {}
  local stepM, rotM = opts.step or M.SWEEP_STEP, opts.rot or M.SWEEP_ROT
  local pad, dz = opts.pad or 0, opts.dz
  local e, o, en, on = {}, {}, {}, {}
  local t = t0
  copyBox(egoAt(t), e)
  copyBox(otherAt(t), o)
  if M.overlap(e, o, pad, dz) then return t end
  local dt = min(M.SWEEP_DT_MAX, t1 - t0)
  local vRel = opts.vRel
  if not (finite(vRel) and vRel > 0) then vRel = nil end
  -- the first overlap within (ta, tb] given the boxes at tb (bisected), or nil
  local function refine(ta, tb)
    local lo, hi = ta, tb
    local a, b = {}, {}
    for _ = 1, M.SWEEP_REFINE do
      local mid = (lo + hi) / 2
      copyBox(egoAt(mid), a)
      copyBox(otherAt(mid), b)
      if M.overlap(a, b, pad, dz) then hi = mid else lo = mid end
    end
    return hi
  end
  -- the boxes of each halving level (no garbage in the common case)
  local stackE, stackO = {}, {}
  -- a touch within (ta, tb], the boxes at ta (ea, oa) and tb (eb, ob) given,
  -- neither overlapping at ta
  local function within(ta, tb, ea, oa, eb, ob, depth)
    if M.overlap(eb, ob, pad, dz) then return refine(ta, tb) end
    local grow = slack(ea, oa, eb, ob, pad)
    if not M.overlap(eb, ob, pad + grow, dz) then return nil end
    -- (a step this short moves a few cm at most; a larger slack is a jump of
    -- the sampled functions - a path's corner, not motion: no touch for it)
    if tb - ta <= M.SWEEP_DT_MIN then
      return (grow <= M.SWEEP_TOUCH_M or M.overlap(eb, ob, pad + M.SWEEP_TOUCH_M, dz)) and ta or nil
    end
    local tm = (ta + tb) / 2
    local em, om = stackE[depth], stackO[depth]
    if not em then
      em, om = {}, {}
      stackE[depth], stackO[depth] = em, om
    end
    copyBox(egoAt(tm), em)
    copyBox(otherAt(tm), om)
    return within(ta, tm, ea, oa, em, om, depth + 1) or within(tm, tb, em, om, eb, ob, depth + 1)
  end
  while t < t1 - 1e-9 do
    dt = min(dt, t1 - t)
    local tn
    local skip = nil
    if vRel then
      local cx, cy = o.x - e.x, o.y - e.y
      local gap = sqrt(cx * cx + cy * cy) - sqrt(e.hl * e.hl + e.hw * e.hw)
        - sqrt((o.hl + pad) * (o.hl + pad) + (o.hw + pad) * (o.hw + pad)) - M.SWEEP_SKIP_M
      if gap > vRel * dt then skip = t + gap / vRel end
    end
    if skip then
      if skip >= t1 - 1e-9 then return nil end
      tn = skip
      copyBox(egoAt(tn), en)
      copyBox(otherAt(tn), on)
      -- (no touch is possible before the jump's end)
      if M.overlap(en, on, pad, dz) then return tn end
    else
      while true do
        tn = t + dt
        copyBox(egoAt(tn), en)
        copyBox(otherAt(tn), on)
        local mx = (on.x - en.x) - (o.x - e.x)
        local my = (on.y - en.y) - (o.y - e.y)
        local move = sqrt(mx * mx + my * my)
        local rot = abs(wrap((on.yaw - en.yaw) - (o.yaw - e.yaw)))
        if (move <= stepM and rot <= rotM) or dt <= M.SWEEP_DT_MIN then
          if move < stepM / 2 and rot < rotM / 2 then dt = min(dt * 2, M.SWEEP_DT_MAX) end
          break
        end
        dt = dt / 2
      end
      local hit = within(t, tn, e, o, en, on, 1)
      if hit then return hit end
    end
    t = tn
    e, en = en, e
    o, on = on, o
  end
  return nil
end

return M
