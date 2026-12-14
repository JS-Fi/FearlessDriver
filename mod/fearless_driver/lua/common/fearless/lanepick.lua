-- fearless/lanepick: which lane of a one-way carriageway to drive in among
-- traffic (q115, docs/briefs/q115_motorway_lanes.md). Pure maths, no game
-- globals: fearless_vown calls step at 10 Hz and builds the window within the
-- lane (fearless/line opts.lane). No pass: no locked end point, no return.
--
-- Lanes 1 .. n from the left, lane i's centre at centre(road, i) from the
-- carriageway's centre (right +). The paved outer shoulder, when the road
-- gives one (road.sh), is one more candidate (n + 1; left-hand traffic: 0):
-- only to get past, never the end of a plan without room to come back.
--
-- The way through (M.plan): the other cars at their speed, the own car
-- speeding up a little (the gain wanted), a grid of lanes x time over
-- HORIZON s; the fewest changes, the soonest. While there is one, no car of it
-- needs braking for (P.clear). Without one the car follows (fearless/guard)
-- and only moves to a lane that lets it go clearly faster (M.value).
--
-- API
--   new() -> P {i (the lane driven to), from (the lane left, while changing), clear, ...}
--   step(P, ego, road, cars, now) -> changed ("go" | "back" | "init" | "lanes" | nil)
--     ego  = {d (body centre, m), v, hl, hw (half length, half width), a (m/s^2 sideways in a change), may (function(m, urgent) -> the next m ahead
--             allow a change: the lanes go on, and unless urgent no bend that needs the grip; optional)}
--     road = {n, w (lane width), reach (the farthest centre usable, optional),
--             sh = {i, c (its centre), s (m ahead it lasts)} or nil}
--     cars = list of {id, ds (centre to centre), d, v, hl, hw, brake (m/s^2 it slows, optional)}
--   lead(P, ego, road, car) -> "skip" (no reason to brake) | "hold" (counts: in the lane driven to) | nil
--   changeTime(h, v, a) -> s, changeLength(h, v, a) -> m   a move of h m sideways at a m/s^2 (default ALAT)
local M = {}

local abs, sqrt, min, max, ceil, floor, huge = math.abs, math.sqrt, math.min, math.max, math.ceil, math.floor, math.huge

M.ALAT = 4         -- m/s^2 sideways in a change (the owner's own: 4 m in about 2 s)
M.LEN_K = 6        -- m along the road per m sideways at least (a slow car's change)
M.DELAY = 0.3      -- s: the line's hold at the car and the steering's lag
M.PAD = 0.5        -- m between the bodies sideways (more counts as clear)
M.GAP, M.GAP_T = 1.5, 0.15 -- m + s of the closing speed between the bodies along the road
M.SLACK = 3        -- m: the most the plan's speeding up is doubted
M.KEEP = 0.4       -- of these three for a way through found before, until its next change starts: it must not come and go
M.DT, M.HORIZON = 0.2, 8   -- s
M.REAR_T = 4       -- s: a faster car from behind is kept clear this long, then it brakes itself
M.CLEAR_T = 0.4    -- s: a way through missed for less goes on (no braking for a round's doubt)
M.UP_A = 3         -- m/s^2, the plan's own speeding up ...
M.UP_DV, M.UP_DV_FAST = 8, 3 -- m/s: ... by this much (up to 30 m/s, from 50 m/s)
M.VALUE_T = 6      -- s: following: the speed that closes up to the lane's car in this time
M.GAIN = 1.5       -- m/s: following: a lane this much faster is worth a change
M.DWELL_GO, M.DWELL = 0.15, 0.4 -- s the wish lasts before the change (a way through / following)
M.REST = 2         -- s between two changes while following
M.BRAKE_A = 3      -- m/s^2: a car in the own way braking harder than this is no lead to skip
M.URGENT_T = 4     -- s to the car ahead: no dwell
M.DONE = 0.6       -- m from the lane's centre: the change is done
M.STALE = 0.5      -- s without a step: the place is taken anew
M.SH_COST = 1      -- a shoulder's cost in changes (a lane is preferred) ...
M.SH_STEP = 0.04   -- ... and each step on it
M.STILL_V = 0.3    -- m/s: a car slower stands (fearless/traffic STILL_V)

function M.new() return {} end

function M.centre(road, i)
  if road.sh and i == road.sh.i then return road.sh.c end
  local c = (i - (road.n + 1) / 2) * road.w
  local r = road.reach
  return r and max(-r, min(r, c)) or c
end

-- A lane the car can drive in (a road wider than fearless/line's HW_MAX: not its outermost ones).
local function usable(road, i)
  if road.sh and i == road.sh.i then return true end
  return i >= 1 and i <= road.n and (not road.reach or abs((i - (road.n + 1) / 2) * road.w) <= road.reach + 0.5)
end

function M.changeTime(h, v, a)
  h = abs(h)
  if h < 0.05 then return 0 end
  return M.DELAY + max(2 * sqrt(h / (a or M.ALAT)), M.LEN_K * h / max(v, 3))
end

function M.changeLength(h, v, a) return max(0, M.changeTime(h, v, a) - M.DELAY) * max(v, 3) end

-- The share of a change done at x (0 .. 1): speeding up sideways, then slowing down.
function M.shape(x)
  if x <= 0 then return 0 elseif x >= 1 then return 1 end
  return x < 0.5 and 2 * x * x or 1 - 2 * (1 - x) * (1 - x)
end

local function nearest(road, d)
  local best, bd
  for i = 1, road.n do
    if usable(road, i) then
      local e = abs(M.centre(road, i) - d)
      if not bd or e < bd - 1e-6 then best, bd = i, e end
    end
  end
  return best or 1
end

local function beside(ego, d, car) return abs(d - car.d) < ego.hw + car.hw + M.PAD end

-- The move from ego.d to c: its time and the place at t. The change under way (ego.move = {c, T, at (s since
-- its start)}): the rest of it.
local function moveTo(ego, c)
  local h, m = c - ego.d, ego.move
  if m and abs(m.c - c) < 0.3 then
    local len = max(m.T - M.DELAY, 0.01)
    local s0 = min(M.shape((m.at - M.DELAY) / len), 0.95)
    return max(m.T - m.at, 0.2), function(t)
      return ego.d + h * (M.shape((m.at + t - M.DELAY) / len) - s0) / (1 - s0)
    end
  end
  local T = M.changeTime(h, ego.v, ego.a)
  return T, function(t) return ego.d + h * M.shape((t - M.DELAY) / max(T - M.DELAY, 0.01)) end
end

-- The time until the body moving from ego.d to c is clear of car sideways (0: is now; huge: never).
local function clearTime(ego, c, car)
  if not beside(ego, ego.d, car) then return 0 end
  if beside(ego, c, car) then return huge end
  local T, at = moveTo(ego, c)
  for k = 1, 20 do
    if not beside(ego, at(T * k / 20), car) then return T * k / 20 end
  end
  return T
end

-- The time until the body moving to c is beside car sideways (the move's end: not before it).
local function meetTime(ego, c, car)
  local T, at = moveTo(ego, c)
  for k = 0, 20 do
    if beside(ego, at(T * k / 20), car) then return T * k / 20 end
  end
  return T
end

-- The speed lane i gives: the nearest car ahead in it, closed up to in VALUE_T. Also that car and its gap.
function M.value(ego, road, cars, i)
  local c, best, gap = M.centre(road, i), nil, huge
  for _, q in ipairs(cars) do
    local g = q.ds - ego.hl - q.hl
    if q.ds > 0 and g < gap and beside(ego, c, q) then best, gap = q, g end
  end
  local top = ego.v + M.UP_DV
  if not best then return top end
  return min(top, best.v + max(0, gap - 4 - 0.5 * best.v) / M.VALUE_T), best, gap
end

-- Whether the car may move into lane i and follow there: clear of the left lane's car ahead, the cars of the
-- lane at the moment the bodies get beside it and after it (each one behind brakes a little, the own car too).
function M.safe(ego, road, cars, i)
  local c = M.centre(road, i)
  for _, q in ipairs(cars) do
    local u, L = ego.v - q.v, ego.hl + q.hl
    if not beside(ego, c, q) then
      local t = clearTime(ego, c, q)
      if t > 0 and q.ds > 0 and q.ds - L - max(0, u) * t < 1 then return false, q end
    elseif not beside(ego, ego.d, q) then
      local x = q.ds - u * meetTime(ego, c, q)
      local g, cl, a = abs(x) - L, x > 0 and u or -u, x > 0 and 4 or 3
      cl = max(0, cl)
      if g < M.GAP + 0.3 * cl + cl * cl / (2 * a) then return false, q end
    end
  end
  return true
end

-- Whether car q is just ahead: its body gap within one car length plus the margins (GAP, GAP_T). A change that
-- starts into its lane then is judged by a plan that has the bodies part by well under a metre; the real line is
-- not: the guard (fearless/vown) brakes for the car on the way in, the plan's timing is void and the own car
-- creeps in beside it (q166).
-- Only while closing up to it: a car pulling away clears the way by itself (an urgent change round an obstacle
-- in the own lane must not wait for it).
function M.just_ahead(ego, q)
  local u = ego.v - q.v
  if q.ds <= 0 or u <= 0 then return false end
  local L = ego.hl + q.hl
  return q.ds - L <= L + M.GAP + M.GAP_T * u
end

-- The way through: cost, the first move's lane; nil: none. cur: the lane driven to now, keep: there was one
-- in the last round.
function M.plan(ego, road, cars, cur, keep)
  local K, dt = ceil(M.HORIZON / M.DT), M.DT
  local lo, hi = 1, road.n
  local sh = road.sh
  if sh then lo, hi = min(lo, sh.i), max(hi, sh.i) end
  local f = max(0, min(1, (ego.v - 30) / 20))
  local dv = M.UP_DV + (M.UP_DV_FAST - M.UP_DV) * f
  local tUp = dv / M.UP_A
  local function way(t) return ego.v * t + (t < tUp and M.UP_A * t * t / 2 or dv * (t - tUp / 2)) end
  -- along the road: the steps each car is beside the own body
  local near, block = {}, {}
  local f1 = keep and M.KEEP or 1
  for j = lo, hi do block[j] = {} end
  for _, q in ipairs(cars) do
    local L = ego.hl + q.hl
    local behind, own = q.ds < 0, beside(ego, ego.d, q)
    -- (the own lane's car behind: its own business)
    if not (behind and own) then
      local ks, full, hard = {}, {}, {}
      for k = 0, behind and ceil(M.REAR_T / dt) or K do
        local t = k * dt
        local x = q.ds + q.v * t - way(t)
        local m = M.GAP + M.GAP_T * abs(ego.v - q.v)
        -- (the own car may not speed up as planned: a car passed is passed that much later)
        local late = min(way(t) - ego.v * t, M.SLACK)
        if x < L + m and x + late > -L - m then
          full[k], hard[k] = true, abs(x) < L + 0.5
          ks[k] = x < L + f1 * m and x + f1 * late > -L - f1 * m or nil
        end
      end
      if next(full) then
        near[#near + 1] = {q = q, ks = ks, full = full, hard = hard}
        for j = lo, hi do
          if beside(ego, M.centre(road, j), q) then for k in pairs(ks) do block[j][k] = true end end
        end
      end
    end
  end
  if sh then
    -- (the way back into a lane must still fit on it)
    local back = M.changeLength(abs(sh.c - M.centre(road, sh.i == 0 and 1 or road.n)), ego.v, ego.a) + ego.v * M.DELAY
    for k = 0, K do if way(k * dt) > sh.s - back then block[sh.i][k] = true end end
  end
  -- a change between neighbours: its steps, the left lane needed up to the second, the new one from the third
  -- on (the body is beside a car in the middle of either lane so long)
  local stepsOf = {} -- (per lane pair, once per plan)
  local function steps(a, b)
    local key = a * 64 + b
    local c = stepsOf[key]
    if not c then
      local h = abs(M.centre(road, a) - M.centre(road, b))
      local T, f = M.changeTime(h, ego.v, ego.a), min(1, (2 * ego.hw + M.PAD) / max(h, 0.1))
      local x = f < 0.5 and sqrt(f / 2) or 1 - sqrt((1 - f) / 2)
      c = {max(1, ceil(T / dt)), ceil((M.DELAY + x * (T - M.DELAY)) / dt), floor((M.DELAY + (1 - x) * (T - M.DELAY)) / dt)}
      stepsOf[key] = c
    end
    return c[1], c[2], c[3]
  end
  local cost = {}
  for j = lo, hi do cost[j] = {[K] = block[j][K] and huge or 0} end
  for k = K - 1, 0, -1 do
    for j = lo, hi do
      local best = huge
      if usable(road, j) and not block[j][k] then
        local isSh = sh and j == sh.i
        best = cost[j][k + 1] + (isSh and M.SH_STEP or 0)
        for b = j - 1, j + 1, 2 do
          if b >= lo and b <= hi and usable(road, b) then
            local n, out, into = steps(j, b)
            if k + n <= K and cost[b][k + n] < huge then
              local ok = true
              for m = 0, n do
                if (m <= out and block[j][k + m]) or (m >= into and block[b][k + m]) then ok = false break end
              end
              if ok then best = min(best, cost[b][k + n] + 1.05 + 0.01 * k + (sh and b == sh.i and M.SH_COST or 0)) end
            end
          end
        end
      end
      cost[j][k] = best
    end
  end
  -- the first move: from the car's own place, body by body
  local bestJ, bestC = nil, huge
  local under = ego.move and cur
  for j = lo, hi do
    local c = M.centre(road, j)
    local h = c - ego.d
    if usable(road, j) and (j == cur or abs(h) < 1.5 * max(road.w, sh and abs(sh.c - M.centre(road, sh.i == 0 and 1 or road.n)) or 0)) then
      local T, at = moveTo(ego, c)
      local n = abs(h) < M.DONE and 0 or ceil(T / dt)
      local x = n <= K and cost[j][n] or huge
      -- (a change under way is turned only when it no longer gets through)
      if j ~= cur then x = x + (under and 3 or 1) + (sh and j == sh.i and M.SH_COST or 0) end
      if x < bestC then
        local ok = true
        if j ~= cur then
          for _, q in ipairs(cars) do
            if M.just_ahead(ego, q) and beside(ego, c, q) and not beside(ego, ego.d, q) then ok = false break end
          end
        end
        for _, e in ipairs(near) do
          for k = 0, n do
            -- (a change starts with the whole margins; under way only the bodies count)
            local on = e.ks
            if j == under then on = e.hard elseif j ~= cur then on = e.full end
            if on[k] and beside(ego, at(k * dt), e.q) then ok = false break end
          end
          if not ok then break end
        end
        if ok then bestJ, bestC = j, x end
      end
    end
  end
  if not bestJ then return nil end
  return bestC, bestJ
end

local function go(P, ego, road, i, now, why)
  P.T = M.changeTime(M.centre(road, i) - ego.d, ego.v, ego.a)
  P.from, P.i, P.t0, P.v0, P.why, P.wish = P.i, i, now, ego.v, why, nil
end

function M.step(P, ego, road, cars, now)
  local out
  P.done = nil
  local fresh = not P.i or not P.t or now - P.t > M.STALE
  local was = P.c
  P.t = now
  if fresh then
    P.i, P.from, P.wish, P.stuck = nearest(road, ego.d), nil, nil, nil
    P.t0, P.v0, P.why = now, ego.v, "init"
    out = "init"
  elseif P.n ~= road.n or not usable(road, P.i) then
    -- the lanes changed: the one nearest the old one's place
    P.i, P.from = nearest(road, was or ego.d), nil
    out = "lanes"
  end
  P.n = road.n
  local c = M.centre(road, P.i)
  if P.from and abs(ego.d - c) < M.DONE then P.done, P.from, P.tDone = P.from, nil, now end
  ego.move = P.from and {c = c, T = P.T, at = now - P.t0} or nil
  local cost, first = M.plan(ego, road, cars, P.i, not fresh and P.clear)
  if cost then P.okT = now elseif fresh then P.okT = nil end
  P.clear, P.later = P.okT ~= nil and now - P.okT <= M.CLEAR_T, cost ~= nil and first == P.i and cost >= 1
  local onSh = road.sh and P.i == road.sh.i
  if not first and onSh then first = nearest(road, ego.d) end -- (no way on along the shoulder)
  local val, lead, gap = M.value(ego, road, cars, P.i)
  local want, why, dwell = nil, nil, M.DWELL
  if first and first ~= P.i then
    want, why, dwell = first, "through", M.DWELL_GO
    if lead and ego.v > lead.v and gap < M.URGENT_T * (ego.v - lead.v) then dwell = 0 end
    if not cost and not M.safe(ego, road, cars, first) then want = nil end
  elseif onSh then
    -- past the cars: back into the lane as soon as it is the way on without another change
    local b = P.i == 0 and 1 or road.n
    local move = ego.move
    ego.move = nil
    local x, j = M.plan(ego, {n = road.n, w = road.w, reach = road.reach}, cars, b)
    ego.move = move
    if x and x < 1 and j == b then want, why, dwell = b, "return", 0 end
  elseif not P.clear then
    if P.from then
      -- the lane closed under way: back, when that is still free and better
      if not M.safe(ego, road, cars, P.i) and val < M.value(ego, road, cars, P.from) and usable(road, P.from) and M.safe(ego, road, cars, P.from) then
        want, why, dwell = P.from, "closed", 0
      end
    elseif not P.tDone or now - P.tDone > M.REST then
      local best = val + M.GAIN
      for j = 1, road.n do
        local x = usable(road, j) and j ~= P.i and M.value(ego, road, cars, j) - 0.3 * (abs(j - P.i) - 1) or -huge
        if x > best then best, want = x, j end
      end
      if want then
        want, why = P.i + (want > P.i and 1 or -1), "gain"
        if not M.safe(ego, road, cars, want) then want = nil end
      end
    end
  end
  -- (q103 phase B review) ego.calm (a level under the pass levels): a moving lead of the own lane is followed, no lane
  -- is taken to get past it ("through", "gain"); the way through then holds no braking off (P.clear false) so the
  -- guard follows it. A standing lead is gone round as before.
  if ego.calm and lead and lead.v >= M.STILL_V and not P.from and (why == "through" or why == "gain") then
    want, P.clear = nil, false
  end
  -- (every change needs the lanes to go on over its length; only the bend check yields to an urgent one, and
  -- the way back off the shoulder into a lane is always allowed)
  if want and why ~= "return" and ego.may
    and not ego.may(M.changeLength(M.centre(road, want) - ego.d, ego.v, ego.a) + ego.v * M.DELAY, dwell == 0) then
    want = nil
  end
  if not want then
    P.wish = nil
  else
    if not (P.wish and P.wish.i == want) then P.wish = {i = want, t = now} end
    if now - P.wish.t >= dwell - 1e-6 then
      out = P.from == want and "back" or "go"
      go(P, ego, road, want, now, why)
    end
  end
  P.c, P.val, P.lead, P.gap = M.centre(road, P.i), val, lead, gap
  -- no lane gets the car on: since when (the pass's turn, fearless_vown)
  if cost or P.from or val > ego.v + M.GAIN then P.stuck = nil else P.stuck = P.stuck or now end
  return out
end

-- (a way through keeps its distances itself; without one the lanes' cars count)
function M.lead(P, ego, road, q)
  if not P.i or q.ds <= 0 then return nil end
  local c = M.centre(road, P.i)
  local gap = q.ds - ego.hl - q.hl
  if P.clear then
    -- (a car in the present way that brakes hard: only the change under way that parts the bodies in time, its braking counted)
    local br = q.brake or 0
    if br <= M.BRAKE_A or not beside(ego, ego.d, q) then return "skip" end
    ego.move = P.from and {c = c, T = P.T, at = P.t - P.t0} or nil
    local t = clearTime(ego, c, q)
    return t > 0 and t < huge and gap - max(0, ego.v - q.v) * t - 0.5 * br * t * t >= 1 and "skip" or "hold"
  end
  local mine = beside(ego, c, q)
  ego.move = P.from and {c = c, T = P.T, at = P.t - P.t0} or nil
  if mine then
    -- (the target lane's car that is passed before the bodies are beside each other: the change's, M.safe)
    local past = not beside(ego, ego.d, q) and q.ds - (ego.v - q.v) * meetTime(ego, c, q) < -(ego.hl + q.hl)
    return past and "skip" or "hold"
  end
  local t = clearTime(ego, c, q)
  if t == 0 then return "skip" end
  if gap - max(0, ego.v - q.v) * t - t * t >= 1 then return "skip" end
  return "hold"
end

return M
