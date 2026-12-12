-- fearless/lanemode: when the own driver keeps to its lane (docs/v0.4-
-- traffic-plan.md 5, 10.6, 10.8; 0.4.0 subtask 10.3 decision 2). Pure maths,
-- no game globals: fearless_vown calls it at 10 Hz (like guardStep) with
-- fearless/traffic's state after track/project/classify, and builds the
-- window with fearless/line's bounds("lane", ...) while the mode is "lane".
--
-- API
--   new() -> L                   the switch's state: {mode = "full", why =
--                                "clear", lastT, meet, changed, sight}
--   step(L, T, path, ego, style, now) -> mode, why, meet, onc
--        L     = new()'s state (updated in place; nil -> a fresh one each call)
--        T     = fearless/traffic state (T.tracks: id -> track with class,
--                ds (along the road centre, ahead +), speed, cosPsi, len), or nil
--        path  = the driving path (fearless/path: pts with s and, once built
--                with lane bounds, p.narrow), or nil (meet.narrow false)
--        ego   = {s = the car's arc length on path, v = m/s, halfLen = m
--                (optional, default 2.25)}
--        style = fearless/style table (laneSightT, laneSightMin, laneSightMax,
--                laneHold; nil -> fearless/style's default)
--        now   = s (any monotonic clock)
--     mode = "lane" | "full"; why = "traffic" (a trigger now, or within
--     laneHold of the last one) | "clear"; meet = the nearest predicted
--     meeting along the driving path, or nil (no trigger this step, also
--     during the hold):
--       meet = {s = ego.s + ds (the path's arc length), ds (m ahead of the
--               car), gap (the other's ds now: its centre, or its rear for a
--               lead / stopped car), id, class, vO (its speed towards the own
--               car along the road, >= 0; a lead's forward speed), len (its
--               length), narrow (a sample within NARROW_REACH of meet.s has
--               p.narrow: the meeting is on a narrow two-way road; a narrow
--               width only as NARROW_MIN_RUN samples in a row narrow by
--               their own hw, 0.4.4 P2, carried by NARROW_NODES route
--               nodes or NARROW_RUN_M of them, Codex re-review of P1c)}
--     onc = the nearest oncoming car's meeting (class "oncoming", or
--     "stopped" facing us, cosPsi < 0: an oncoming car that stopped; the
--     same fields; meet itself when that is it), or nil: a lead nearer than an
--     oncoming car is meet, while the oncoming car's narrow meeting behind
--     it must still be planned in time (0.4.4 P1a; also L.meetOnc). When it
--     is a stopped one, onc.next = the nearest moving oncoming car's meeting
--     (the same fields; Codex re-review of P1c), else nil.
--     L.changed = true on the step the mode changed (for the `line` log);
--     L.sight = the laneSight used.
--   sight(v, style) -> m         clamp(laneSightT v, laneSightMin, laneSightMax)
--   slowCap(h, gap, vO, v) -> vc, ok
--        the most speed vc <= v at which a lane change of h m (fearless/line
--        laneSlope(h, vc)) plus 2 s at vc fits before meeting a car gap m
--        ahead closing at vO: h / laneSlope(h, vc) + 2 vc <= vc gap / (vc +
--        vO). ok false: no speed fits, vc = min(v, SLOW_MIN) (the most the
--        car can do; waiting for traffic is 10.4's).
--
-- Triggers (decision 2): a tracked lead, oncoming or stopped car (not
-- parked, behind or off) whose projection is ahead of the car within
-- laneSight; a crossing car likewise by its current ds (an approximation:
-- its class already says its prediction reaches the road within
-- fearless/traffic CROSS_T, the place it reaches is not searched). "Ahead"
-- includes a car alongside (ds down to -(ego.halfLen + its len / 2)), so a
-- meeting under way keeps the lane. The meeting point: an oncoming car
-- ds v / (v + vO) ahead (v + vO floored at CLOSE_MIN), a lead or stopped
-- car at its rear (ds - len / 2), a crossing car at its ds. ds is along the
-- road centre and the meeting is put at that distance along the driving
-- path (they differ by the line's offset, a few tenths of a percent).
-- Without a trigger for style.laneHold s the mode goes back to "full".
local M = {}

local LN = require("fearless/line")
local P = require("fearless/path")
local STYLE = require("fearless/style")

local min, max = math.min, math.max

M.NARROW_REACH = 20  -- m: meet.narrow looks this far around the meeting point
-- (0.4.4 P2, Codex review) a stretch narrow by its width makes meet.narrow
-- only as this many samples in a row narrow by their own given hw: one
-- sample's hw dip (a route node narrower than its neighbours, or line's
-- sliding minimum carrying a missing width's default, hw -1, onto its
-- neighbours) is no narrow road
M.NARROW_MIN_RUN = 2
-- (Codex re-review of P1c) such a run counts only when the route's own widths
-- carry it: NARROW_NODES route nodes (path.srcPts, a given hw) within it narrow
-- by their own hw, or the run NARROW_RUN_M long (first to last sample): one
-- node's dip between wider neighbours interpolates into two narrow samples
-- and is no narrow road. A path without srcPts keeps the sample run alone.
M.NARROW_NODES = 2
M.NARROW_RUN_M = 6
-- (Codex second re-review, P1g) a run that reaches the path's last sample is
-- cut short by the route's end, not short: it counts. A route node more
-- than NARROW_DZ above or below the path where it projects (projected in 3D)
-- is another road (an overpass) and carries no run.
M.NARROW_DZ = 2.5
M.CLOSE_MIN = 1      -- m/s: the floor of the closing speed v + vO
-- (Codex review B, P1k item 6) an oncoming car coming at us slower than this
-- stands (its record's still): it hides no moving one behind it (onc.next)
M.MOVING_V = 0.5     -- m/s
M.SLOW_MIN = 3       -- m/s: slowCap's floor
M.EGO_HALF_LEN = 2.25 -- m: the own car's half-length without ego.halfLen
M.ENTRY_T = 2        -- s: the lane is reached this long before the meeting (slowCap)

local TRIGGER = {lead = true, oncoming = true, stopped = true, crossing = true}

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

function M.new()
  return {mode = "full", why = "clear", lastT = nil, meet = nil, changed = false, sight = nil}
end

function M.sight(v, style)
  local st = type(style) == "table" and style or STYLE.fearless
  local t = finite(st.laneSightT) and st.laneSightT or 6
  local lo = finite(st.laneSightMin) and st.laneSightMin or 120
  local hi = finite(st.laneSightMax) and st.laneSightMax or 400
  return clamp(t * (finite(v) and max(v, 0) or 0), lo, hi)
end

function M.returnTime(dd, style)
  return math.pi * math.sqrt(math.abs(dd) / (2 * (style.laneReturnA or STYLE.fearless.laneReturnA)))
end

-- Is the road within NARROW_REACH of s narrow? A p.narrow sample whose
-- narrowness is not its width's (its lane counts, or no width record:
-- fearless/line lown, lneed, lhw) as marked; one narrow by its width only
-- when its own given hw (hwN or hw, not line's sliding minimum hwE = lhw)
-- is narrow too, in a run of NARROW_MIN_RUN such samples in a row (Codex
-- review of P2: a 2 m pinch of two samples is narrow, two single dips
-- apart never add up). A sample without a given width (hwGiven false, no
-- hw) neither counts nor ends a run; a given-width sample not narrow by
-- its own hw ends it.
local function narrowAt(path, s)
  local pts = type(path) == "table" and path.pts
  if type(pts) ~= "table" or #pts == 0 then return false end
  local lo, hi = 1, #pts
  local from = s - M.NARROW_REACH
  while lo < hi do -- the first sample with s >= from
    local mid = math.floor((lo + hi) / 2)
    if (pts[mid].s or 0) < from then lo = mid + 1 else hi = mid end
  end
  local run, first = 0, nil
  local nodes -- the route nodes near s: {s, hw}, projected once (lazily)
  local function supported(a, b, own, need, hwc, atEnd)
    if atEnd or (b.s or 0) - (a.s or 0) >= M.NARROW_RUN_M - 1e-9 then return true end
    local src = path.srcPts
    if type(src) ~= "table" or #src < 2 then return true end
    if not nodes then
      nodes = {}
      local c = pts[lo]
      local r = 3 * M.NARROW_REACH
      for j = 1, #src do
        local q = src[j]
        local w = q and (q.hwN or q.hw)
        if q and finite(q.x) and finite(q.y) and finite(w) and w > 0 and q.hwGiven ~= false
          and finite(c.x) and (q.x - c.x) ^ 2 + (q.y - c.y) ^ 2 <= r * r then
          local qz = finite(q.z) and q.z or nil
          local pr = P.project(path, q.x, q.y, nil, qz)
          local function zAt(r)
            local pa, pb = pts[r.i], pts[r.i + 1]
            local zp = pa and pa.z
            if pb and finite(pa.z) and finite(pb.z) and finite(pa.s) and finite(pb.s) and pb.s - pa.s > 1e-9 then
              zp = pa.z + (pb.z - pa.z) * clamp((r.s - pa.s) / (pb.s - pa.s), 0, 1)
            end
            return zp
          end
          local zp = zAt(pr)
          if qz and finite(zp) and math.abs(qz - zp) > M.NARROW_DZ then
            -- (Codex third review, P1j) the 3D nearest is another level (the
            -- lower road 2.6 m below, the own upper line 3 m aside): the
            -- plan-nearest segment within NARROW_DZ in height, if any
            local bi, bt, bd
            for j2 = 1, #pts - 1 do
              local a, b = pts[j2], pts[j2 + 1]
              if finite(a.x) and finite(a.y) and finite(b.x) and finite(b.y) and finite(a.z) and finite(b.z) then
                local ex, ey = b.x - a.x, b.y - a.y
                local l2 = ex * ex + ey * ey
                local t = l2 > 1e-12 and clamp(((q.x - a.x) * ex + (q.y - a.y) * ey) / l2, 0, 1) or 0
                local dx, dy = q.x - (a.x + ex * t), q.y - (a.y + ey * t)
                local dd = dx * dx + dy * dy
                if math.abs(qz - (a.z + (b.z - a.z) * t)) <= M.NARROW_DZ and (bd == nil or dd < bd) then
                  bi, bt, bd = j2, t, dd
                end
              end
            end
            if bi then
              pr = {s = pts[bi].s + (pts[bi + 1].s - pts[bi].s) * bt, i = bi}
              zp = qz
            end
          end
          if not (qz and finite(zp) and math.abs(qz - zp) > M.NARROW_DZ) then
            nodes[#nodes + 1] = {s = pr.s, hw = min(w, LN.hwMax(q))}
          end
        end
      end
    end
    local half = (finite(path.step) and path.step or 2) / 2
    local n = 0
    for _, q in ipairs(nodes) do
      if q.s >= (a.s or 0) - half and q.s <= (b.s or 0) + half and own * q.hw / hwc < need - 1e-9 then
        n = n + 1
        if n >= M.NARROW_NODES then return true end
      end
    end
    return false
  end
  for i = lo, #pts do
    local p = pts[i]
    -- (Codex third review, P1j) a run under way at the search's end goes on
    -- beyond it (narrow samples at 96, 98, 100 m, the search ending at 99 m):
    -- beyond, only that run's own samples count
    local beyond = (p.s or 0) > s + M.NARROW_REACH
    if beyond and run == 0 then break end
    local raw = p.hwN or p.hw
    local given = p.hwGiven ~= false and finite(raw) and raw > 0
    if p.narrow then
      local own, need, hwc = p.lown, p.lneed, p.lhw
      if not (finite(own) and finite(need) and finite(hwc) and hwc > 0) or own >= need - 1e-9 then
        if beyond then break end
        return true
      end
      if given then
        if own * min(raw, LN.hwMax(p)) / hwc < need - 1e-9 then
          run = run + 1
          first = run == 1 and p or first
          if run >= M.NARROW_MIN_RUN and supported(first, p, own, need, hwc, i == #pts) then return true end
        else
          run = 0
        end
      end
    elseif given then
      run = 0
    end
  end
  return false
end
M.narrowAt = narrowAt -- (vown's guard release, 0.4.10 39c: the meeting's own narrowness test)

-- The meeting with track tr for the own speed v: ds ahead of the car, gap,
-- vO; nil when tr is no trigger within sight.
local function meetOf(tr, v, sight, egoHalf)
  if not TRIGGER[tr.class] or not finite(tr.ds) then return nil end
  local len = finite(tr.len) and tr.len or 4.5
  if tr.ds > sight or tr.ds < -(egoHalf + len / 2) then return nil end
  local speed = finite(tr.speed) and max(tr.speed, 0) or 0
  local cs = finite(tr.cosPsi) and tr.cosPsi or 1
  local class = tr.class
  if class == "oncoming" then
    local vO = max(-speed * cs, 0)
    return max(tr.ds * v / max(v + vO, M.CLOSE_MIN), 0), tr.ds, vO, len
  elseif class == "lead" or class == "stopped" then
    local gap = tr.ds - len / 2
    return max(gap, 0), gap, class == "lead" and max(speed * cs, 0) or 0, len
  end
  return max(tr.ds, 0), tr.ds, 0, len
end

function M.step(L, T, path, ego, style, now)
  L = type(L) == "table" and L or M.new()
  local st = type(style) == "table" and style or STYLE.fearless
  ego = type(ego) == "table" and ego or {}
  local v = finite(ego.v) and max(ego.v, 0) or 0
  local s0 = finite(ego.s) and ego.s or 0
  local egoHalf = finite(ego.halfLen) and ego.halfLen or M.EGO_HALF_LEN
  local sight = M.sight(v, st)
  L.sight = sight
  local best, bestKey, onc, oncKey, mov, movKey
  if type(T) == "table" and type(T.tracks) == "table" then
    for id, tr in pairs(T.tracks) do
      local ds, gap, vO, len = meetOf(tr, v, sight, egoHalf)
      if ds then
        local key = tostring(id)
        if not best or ds < best.ds or (ds == best.ds and key < bestKey) then
          best = {ds = ds, gap = gap, vO = vO, len = len, id = id, class = tr.class}
          bestKey = key
        end
        -- (an oncoming car that stopped, partly over the centre: class
        -- "stopped", still facing us, stays the oncoming meeting, so a
        -- nearer lead does not hide it; Codex review of P1a, finding 5)
        local facing = tr.class == "oncoming" or (tr.class == "stopped" and finite(tr.cosPsi) and tr.cosPsi < 0)
        -- (P1k item 6: a zero-speed oncoming car standing on its own side
        -- is still too: it hides no moving one, rhd true and false)
        local moving = tr.class == "oncoming" and vO >= M.MOVING_V
        local still = facing and not moving or nil
        if best.id == id then best.still = still end
        if facing and (not onc or ds < onc.ds or (ds == onc.ds and key < oncKey)) then
          onc = {ds = ds, gap = gap, vO = vO, len = len, id = id, class = tr.class, still = still}
          oncKey = key
        end
        if moving and (not mov or ds < mov.ds or (ds == mov.ds and key < movKey)) then
          mov = {ds = ds, gap = gap, vO = vO, len = len, id = id, class = tr.class}
          movKey = key
        end
      end
    end
  end
  -- (the nearest oncoming meeting as its own record: the nearest one may be
  -- a lead's, and a narrow meeting behind it must still be planned in time)
  if onc and best and onc.id == best.id then onc = best end
  if onc and onc ~= best then
    onc.s = s0 + onc.ds
    onc.narrow = narrowAt(path, onc.s)
  end
  -- (Codex re-review of P1c: a stopped oncoming car nearest hides no moving
  -- one behind it: onc.next = the nearest moving oncoming car's meeting)
  if onc and onc.still and mov and mov.id ~= onc.id then
    if best and mov.id == best.id then
      mov = best
    else
      mov.s = s0 + mov.ds
      mov.narrow = narrowAt(path, mov.s)
    end
    onc.next = mov
  end
  L.meetOnc = onc
  local prev = L.mode
  if best then
    best.s = s0 + best.ds
    best.narrow = narrowAt(path, best.s)
    L.mode, L.why, L.lastT = "lane", "traffic", now
  elseif L.mode == "lane" then
    local hold = finite(st.laneHold) and st.laneHold or 3
    if not (finite(now) and finite(L.lastT)) or now - L.lastT >= hold then
      L.mode, L.why = "full", "clear"
    end
  else
    L.why = "clear"
  end
  L.meet = best
  L.changed = L.mode ~= prev
  return L.mode, L.why, best, onc
end

-- The margin of slowCap at vc: the distance left before the meeting.
local function slack(h, gap, vO, vc)
  return vc * gap / max(vc + vO, M.CLOSE_MIN) - M.ENTRY_T * vc - h / LN.laneSlope(h, vc)
end

function M.slowCap(h, gap, vO, v)
  v = finite(v) and max(v, 0) or 0
  h = finite(h) and math.abs(h) or 0
  gap = finite(gap) and gap or 0
  vO = finite(vO) and max(vO, 0) or 0
  if h <= 0 then return v, true end
  if slack(h, gap, vO, v) >= 0 then return v, true end
  local floor = min(v, M.SLOW_MIN)
  -- the margin need not be monotone in vc (closing slowly but sliding
  -- slowly too): the fastest feasible speed on a 0.25 m/s grid downwards,
  -- then bisection between it and the infeasible one above it
  local step = 0.25
  local hi = v
  local lo = v - step
  while lo > floor do
    if slack(h, gap, vO, lo) >= 0 then break end
    hi, lo = lo, lo - step
  end
  if lo <= floor then
    if slack(h, gap, vO, floor) < 0 then return floor, false end
    lo = floor
  end
  for _ = 1, 20 do
    local mid = 0.5 * (lo + hi)
    if slack(h, gap, vO, mid) >= 0 then lo = mid else hi = mid end
  end
  return lo, true
end

return M
