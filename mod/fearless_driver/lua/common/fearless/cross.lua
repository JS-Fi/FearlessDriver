-- fearless/cross: the own driver's plan for cars crossing its path (docs/v0.4-
-- traffic-plan.md 3.9, 10.10, 10.12). Pure maths, no game globals:
-- fearless_vown calls it with fearless/traffic's state, its driving path
-- (fearless/path) and its departure profile (fearless/speed). The own body:
-- dims = {front, rear, halfWidth} from the rear axle, s = the rear axle's arc
-- length on the path (as fearless/guard).
--
--   zones(T, path, ego, style, opts) -> {{id, sIn, sOut, tAin, tAout, v}, ...}
--        ego = {s, dims}. Every "crossing" car (and every car in opts.keep
--        that stands still or still crosses: a car yielded to that stopped
--        in the way) whose prediction (fearless/traffic predict, the default
--        uncertainty; a car standing still keeps its width) enters the own
--        path's corridor within opts.horizon (traffic CROSS_T) s. The
--        corridor's half-width: the own half-width + the predicted box's
--        extent across the path + style.crossPad. The prediction is sampled
--        so that the car moves at most traffic SWEEP_STEP m and turns at most
--        SWEEP_ROT rad between two samples (a fast car is not skipped), the
--        entry and exit times bisected. [tAin, tAout] = the first stay in the
--        corridor (tAout = math.huge when the car still stands in it at the
--        horizon: a stopped car is unreachable, 10.12); [sIn, sOut] = the
--        path's arc length its box covers during that stay, + crossPad. A car
--        already out of the corridor for good, one entering it after the
--        horizon and a zone wholly behind the own rear end give no zone.
--   decide(z, tOf, ego, style, prev) -> {action, why, stopS, tIn, tOut, locked}
--        one zone. tOf: guard.egoTrack(...).tOf of the departure profile (the
--        profile without this plan's stop). ego = {s, v, dims, stopA}. The own
--        stay: tIn = tOf(sIn - front) (the front arrives), tOut = tOf(sOut +
--        rear) (the rear end leaves). gap = style.crossGap.
--          before: tOut + gap <= tAin -> "go", why "before"
--          after:  tIn >= tAout + gap -> "go", why "after" (no stop; never
--                  with tAout = inf)
--          prev.action "yield" and before or after -> "go", why "release"
--          else stopS = sIn - front - STOP_GAP - v (guard REACT + obsDelay)
--          (the rear axle's s, as guard.leadStop): "yield" when stopS - s >=
--          v^2 / (2 stopA) or prev.action is "yield" (a stop in progress
--          holds); else prev.action "go" stays "go" (prev.why, locked = true:
--          no go / late flapping, the guard handles the deviation), else
--          "late" (no stop, the guard is the safety net).
--   plan(T, ego, style, prev, opts) -> {byId = {[id] = d}, stopS, id, n}
--        every zone decided on its own (d = decide's result + id, sIn, sOut,
--        tAin, tAout, v). ego = {path, prof (the departure profile), s, v,
--        dims, stopA}. The horizon: opts.horizon (traffic CROSS_T), at least
--        v / stopA + guard REACT + style.obsDelay + HORIZON_MARGIN (the own
--        stop's time). A zone the own front reaches only after the horizon
--        (tIn > horizon) is not decided yet (no entry) unless it was yielded
--        to. prev: the previous plan's byId; a car yielded to
--        whose zone is gone (out of tracking or the corridor) -> "go", why
--        "release" (once); (q157) a yielded car slower than SLOW_V keeps its
--        yield (its last stopS, held = true) until GONE_HOLD_S after its last
--        decided round (opts.t: the clock; without it no hold). stopS, id:
--        the binding stop, the least "yield"
--        stopS (nil without one). n: zones found.
-- Nothing here steers or brakes: fearless_vown makes stopS a hard stop.
local M = {}

local TR = require("fearless/traffic")
local GD = require("fearless/guard")
local P = require("fearless/path")

M.STOP_GAP = 1          -- m: the own front stops this short of the zone
M.LEVEL_DZ = 3          -- m: a car farther above or below the path is on another level
M.REFINE = 10           -- bisections of the entry and exit times
M.HORIZON_MARGIN = 1    -- s: plan's horizon is at least the own stop's time + the delay + this
M.GONE_HOLD_S = 1       -- s: (q157) a slow car's yield holds this long after its last decided round
M.SLOW_V = 3            -- m/s: (q157) a yielded car slower than this keeps its yield through a zone's loss

local abs, min, max, cos, sin, atan2 = math.abs, math.min, math.max, math.cos, math.sin, math.atan2
local HUGE = math.huge

local function finite(x) return type(x) == "number" and x == x and x > -HUGE and x < HUGE end

local function dimsOf(dims)
  local front = dims and finite(dims.front) and dims.front or 3.6
  local rear = dims and finite(dims.rear) and dims.rear or 0.9
  local hw = dims and finite(dims.halfWidth) and dims.halfWidth or 0.95
  return front, rear, hw
end

-- The box b against the path's corridor: inside, its s-extent's ends and the
-- projection's segment (the next sample's hint).
local function against(path, b, hwOwn, pad, hint)
  local c = P.project(path, b.x, b.y, hint, b.z)
  if c.s <= path.pts[1].s + 1e-3 or c.s >= path.length - 1e-3 then return false, nil, nil, c.i end
  local rel = (b.yaw or 0) - atan2(c.ty, c.tx)
  local cr, sr = abs(cos(rel)), abs(sin(rel))
  local across = b.hl * sr + b.hw * cr
  if abs(c.lat) > hwOwn + across + pad then return false, nil, nil, c.i end
  if finite(b.z) then
    local q = P.pointAt(path, c.s)
    if finite(q.z) and abs(b.z - q.z) > M.LEVEL_DZ then return false, nil, nil, c.i end
  end
  local along = b.hl * cr + b.hw * sr + pad
  return true, c.s - along, c.s + along, c.i
end

local KEEP = {crossing = true}

-- The zone of track tr or nil.
local function zoneOf(T, tr, path, hwOwn, pad, H)
  local v = tr.speed or 0
  local still = v < TR.STILL_V
  local pOpts = still and {latRate = 0} or nil
  local box = {}
  local function at(t) return TR.predict(T, tr, t, box, pOpts) end
  -- coarse cut: the car cannot reach the path within the horizon
  local c0 = P.project(path, tr.x, tr.y, nil, tr.z)
  local reachM = v * H + (tr.len or 4.5) + (tr.wid or 1.9) + hwOwn + pad + 2
  if c0.dist > reachM + abs(TR.UNC_LON * v * H) + TR.UNC_LAT0 + TR.UNC_LAT_RATE * H then return nil end
  local w = abs(tr.omega or 0)
  local dt = TR.SWEEP_DT_MAX
  if v > 1e-6 then dt = min(dt, TR.SWEEP_STEP / v) end
  if w > 1e-6 then dt = min(dt, TR.SWEEP_ROT / w) end
  local hint = c0.i
  local tIn, tOut, sLo, sHi
  local tPrev = nil
  local t = 0
  while true do
    local ins, lo, hi, i = against(path, at(t), hwOwn, pad, hint)
    hint = i
    if ins then
      if not tIn then
        tIn = t
        if tPrev then -- bisect the entry between the last outside sample and this one
          local a, b = tPrev, t
          for _ = 1, M.REFINE do
            local mid = (a + b) / 2
            local inM, loM, hiM = against(path, at(mid), hwOwn, pad, hint)
            if inM then
              b = mid
              sLo, sHi = min(sLo or loM, loM), max(sHi or hiM, hiM)
            else
              a = mid
            end
          end
          tIn = b
        end
      end
      sLo, sHi = min(sLo or lo, lo), max(sHi or hi, hi)
      if still then tOut = HUGE break end
    elseif tIn then -- left: bisect the exit between the last inside sample and this one
      local a, b = tPrev, t
      for _ = 1, M.REFINE do
        local mid = (a + b) / 2
        local inM, loM, hiM = against(path, at(mid), hwOwn, pad, hint)
        if inM then
          a = mid
          sLo, sHi = min(sLo, loM), max(sHi, hiM)
        else
          b = mid
        end
      end
      tOut = a
      break
    elseif still then
      break
    end
    if t >= H - 1e-9 then
      if tIn then tOut = HUGE end -- still in the corridor at the horizon
      break
    end
    tPrev = t
    t = min(H, t + dt)
  end
  if not tIn then return nil end
  return {id = tr.id, sIn = sLo, sOut = sHi, tAin = tIn, tAout = tOut, v = v}
end

function M.zones(T, path, ego, style, opts)
  local out = {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table" then
    return out
  end
  style = type(style) == "table" and style or {}
  opts = type(opts) == "table" and opts or {}
  local H = finite(opts.horizon) and opts.horizon or TR.CROSS_T
  local keep = type(opts.keep) == "table" and opts.keep or {}
  local _, rear, hwOwn = dimsOf(ego.dims)
  local pad = style.crossPad or 1
  local s = finite(ego.s) and ego.s or 0
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    local use = KEEP[cls]
      or (keep[id] and cls ~= "behind" and cls ~= "off" and (tr.speed or 0) < TR.STILL_V)
    if use then
      local z = zoneOf(T, tr, path, hwOwn, pad, H)
      if z and z.sOut > s - rear then
        z.id = id
        out[#out + 1] = z
      end
    end
  end
  table.sort(out, function(a, b) return a.sIn < b.sIn end)
  return out
end

function M.decide(z, tOf, ego, style, prev)
  style = type(style) == "table" and style or {}
  local front, rear = dimsOf(ego.dims)
  local v = finite(ego.v) and max(ego.v, 0) or 0
  local s = finite(ego.s) and ego.s or 0
  local a = finite(ego.stopA) and max(ego.stopA, GD.MIN_A) or 7
  local gap = style.crossGap or 0.8
  local tIn, tOut = tOf(z.sIn - front), tOf(z.sOut + rear)
  local was = type(prev) == "table" and prev.action or nil
  local d = {tIn = tIn, tOut = tOut}
  local before = tOut + gap <= z.tAin
  -- (never after a car standing in the way, also when the own car does not
  -- get there either: inf >= inf would release it)
  local after = z.tAout < math.huge and tIn >= z.tAout + gap
  if before or after then
    d.action = "go"
    d.why = was == "yield" and "release" or (before and "before" or "after")
    return d
  end
  local stopS = z.sIn - front - M.STOP_GAP - v * (GD.REACT + (style.obsDelay or 0))
  if was == "yield" or stopS - s >= v * v / (2 * a) then
    d.action, d.why, d.stopS = "yield", "yield", stopS
  elseif was == "go" then
    d.action, d.why, d.locked = "go", prev.why, true
  else
    d.action, d.why = "late", "late"
  end
  return d
end

function M.plan(T, ego, style, prev, opts)
  local res = {byId = {}, n = 0}
  if type(ego) ~= "table" or type(ego.path) ~= "table" then return res end
  opts = type(opts) == "table" and opts or {}
  prev = type(prev) == "table" and prev or {}
  -- the decision horizon reaches at least the own stop (0.4.0 10.7, review
  -- finding 3): v / stopA + the delay + HORIZON_MARGIN, so a zone is decided
  -- while its stop still fits at any speed (a fixed 6 s is too short from
  -- ~37 m/s at 8 m/s^2). The guard's 4 s stays: it is the last resort, the
  -- long stops are this plan's and leadStop's.
  local H = finite(opts.horizon) and opts.horizon or TR.CROSS_T
  do
    local v = finite(ego.v) and max(ego.v, 0) or 0
    local a = finite(ego.stopA) and max(ego.stopA, GD.MIN_A) or 7
    H = max(H, v / a + GD.REACT + (type(style) == "table" and style.obsDelay or 0) + M.HORIZON_MARGIN)
  end
  local keep = {}
  for id, d in pairs(prev) do
    if d.action == "yield" then keep[id] = true end
  end
  local zs = M.zones(T, ego.path, ego, style, {horizon = H, keep = keep})
  res.n = #zs
  local tOf
  if #zs > 0 then
    local _, info = GD.egoTrack(ego.path, ego.prof, ego.s, ego.v, ego.dims, H)
    tOf = info.tOf
  end
  for _, z in ipairs(zs) do
    local d = M.decide(z, tOf, ego, style, prev[z.id])
    -- a zone the own car reaches only beyond the horizon is not decided yet
    -- (no stop, no record): the prediction does not reach that far, and the
    -- stop fits easily once it is within (a yield in progress holds)
    if d.tIn <= H or (prev[z.id] and prev[z.id].action == "yield") then
      d.id, d.sIn, d.sOut, d.tAin, d.tAout, d.v = z.id, z.sIn, z.sOut, z.tAin, z.tAout, z.v
      res.byId[z.id] = d
      if d.action == "yield" then d.yT = opts.t end
      if d.action == "yield" and (res.stopS == nil or d.stopS < res.stopS) then
        res.stopS, res.id = d.stopS, z.id
      end
    end
  end
  for id in pairs(keep) do
    if not res.byId[id] then
      -- (q157) a slow car's yield survives its zone's brief loss: its
      -- prediction flickers out of the corridor for a round, the release
      -- record lasted one round and the zone's return was a fresh "late"
      -- decision (the stop no longer fitting) - 0.4.33 drive, 1424 s
      local p, now = prev[id], opts.t
      local hold = finite(now) and finite(p.yT) and now - p.yT < M.GONE_HOLD_S
        and finite(p.v) and p.v < M.SLOW_V and finite(p.stopS)
      if hold then
        res.byId[id] = {action = "yield", why = "yield", id = id, stopS = p.stopS, yT = p.yT, v = p.v, held = true}
        if res.stopS == nil or p.stopS < res.stopS then res.stopS, res.id = p.stopS, id end
      else
        res.byId[id] = {action = "go", why = "release", id = id}
      end
    end
  end
  return res
end

return M
