-- fearless/shoulder: does a pass on the near side (right in right-hand traffic) over the road's
-- shoulder fit, for the whole pass and the way back (q124, docs/briefs/q124_shoulder_pass.md). Pure maths, no
-- game globals, no oncoming lane and no sight need: the risks are the ground, the width, things on the shoulder
-- and a passed car that drifts towards it.
--
-- Frame: s along the road (m), lat across it (m, right +, from the road's centre line; left-hand traffic
-- passes on the left: opts.rhd = false mirrors every lat in and out). Inside, u = dir * lat grows towards the
-- near side. All cars move at their speed, the own car at ego.v: the plan is the speed the car will have
-- while passing (the caller raises it and asks again when the answer is "speed"); with opts.aAcc the own car
-- accelerates at aAcc up to opts.vMax meanwhile, and the surplus is the speed beside the first car.
--
-- The track: out from u0 to uOut (just clear of the nearest passed car's far side plus the side margin),
-- held while any passed car is beside, back to uBack after the last one's tail (smoothstep over
-- fearless/lanepick's changeLength at the ground's sideways acceleration). The start is the latest that has
-- the car out when its front reaches the first car (the owner's median is 125 m behind it): no earlier.
--
--   plan(ego, cars, room, opts) -> {ok = true, ...} | {ok = false, why = ..., s = where}
--     ego  = {s, lat, v, hl, hw}                     centre of the body, half length, half width
--     cars = list of the cars to pass, nearest first by s: {s, lat, v, hl, hw, vlat (optional, + = right)}
--     room = the near side's usable ground, sorted by s: {s, e, eP (optional)}: e = how far from the centre
--            line the ground can be driven (level or paved), eP <= e the paved part (nil: all of e is paved);
--            a sample holds until the next one (at most STEP_MAX), beyond the last it is unknown.
--     opts = {rhd (default true), median (true: the near side is a one-way road's median: refused),
--             uBack = lat of the lane to come back to (default: the first car's), others = more cars
--             that are not passed (the pass is tried for the first k cars, as many as fit), obstacles =
--             list of {s, s2 (optional end), lat, w (half width, default 0.3), kind}, kind "post",
--             "fence_end", "parked", "side_road" (no lat: the whole stretch is refused) or any other
--             word, vMax (the speed the car can reach: "speed" is answered only up to it; with aAcc the speed the
--             car accelerates to), aAcc (m/s^2 the car gains until vMax, default 0: constant speed), side / edge /
--             strip / obst / surplus (the parameters below, later learnable)}
--   ok: {k (cars passed), track = {{s, u, lat} x4: start, held from, held to, back}, sStart, sHoldA, sHoldB,
--        sEnd, uOut, tIn, tOut (s from now: the front reaches the first car, the tail clears the last),
--        gapStart (m, body gap to the first car at the start), surplus (m/s), vNeed (m/s), aLat, kind}
--   why: "no_cars" | "median" | "drift" | "speed" (vNeed in the result) | "late" (no room left to get out
--        before the first car) | "narrow" | "shoulder_end" | "unknown" | the obstacle's kind |
--        "traffic" (a car in the way, in the lane back too)
--   uAt(res, s) -> u on the track at s; latAt(res, s) -> lat
local LP = require("fearless/lanepick")

local M = {}
local abs, min, max, sqrt, huge = math.abs, math.min, math.max, math.sqrt, math.huge

-- Parameters (owner's passes in 183105, ge_t 5306 on, 24 near-side passes: docs/briefs/q124b_hookup.md) and
-- the least the code ever accepts, whatever is asked for.
M.DEFAULT = {
  side = 0.5,   -- m between the bodies beside a passed car (the owner: median 0.8, p25 0.4, p10 0.2)
  edge = 0.3,   -- m between the body and the end of the surveyed ground
  strip = 2.8,  -- m: the clear width beside the passed car, at least (the body 1.9 + side + edge: ~2.7)
  obst = 0.6,   -- m between the body and a post / fence end / parked car (edge.lua POLE_PAD 0.5)
  surplus = 10, -- m/s the own speed is over the fastest passed car (the owner: min 15, p10 22)
}
M.ABS = {side = 0.2, edge = 0.1, strip = 2.2, obst = 0.3, surplus = 4}
M.ALAT = {paved = LP.ALAT, level = 2.2} -- m/s^2 sideways on the ground (the guard's MU_SHOULDER 0.55 of the road's)
M.STEP_MAX = 12 -- m: a room sample holds this far at most
M.ALONG = 4     -- m: out before the front is this near the first car's rear
M.BACK = 6      -- m: the tail is this clear of the last car's front before the way back
M.DRIFT = 0.4   -- m/s: a passed car moving towards the near side faster than this is not passed
local STEP = 2  -- m between the checks along the track

local function param(opts, k)
  local v = opts and opts[k]
  if type(v) ~= "number" or v ~= v then v = M.DEFAULT[k] end
  return max(M.ABS[k], v)
end

-- (q136) x: a ground refusal's numbers for the log: e, eP (the room at s), need (the room the track needs there:
-- u + body half width + edge) and uCar (the passed cars' outer side)
local function fail(why, s, vNeed, x)
  local r = {ok = false, why = why, s = s, vNeed = vNeed}
  if x then r.e, r.eP, r.need, r.uCar = x.e, x.eP, x.need, x.uCar end
  return r
end

local function smooth(x) x = x <= 0 and 0 or x >= 1 and 1 or x return x * x * (3 - 2 * x) end

-- The own speed profile: v at first, gaining aAcc up to vTop. vAt(t), dAt(t) (m travelled), and reach(g, cv): the
-- first t at which the own car has gained g m on a car at cv (huge: never).
local function profile(v, aAcc, vTop)
  local acc = aAcc > 0 and vTop > v
  local tA = acc and (vTop - v) / aAcc or 0
  local function vAt(t) return acc and (t < tA and v + aAcc * t or vTop) or v end
  local function dAt(t)
    if not acc or t <= 0 then return v * max(t, 0) end
    if t < tA then return v * t + aAcc * t * t / 2 end
    return v * tA + aAcc * tA * tA / 2 + vTop * (t - tA)
  end
  local function reach(g, cv)
    if g <= 0 then return 0 end
    if not acc then return v - cv > 0 and g / (v - cv) or huge end
    local f = (v - cv) * tA + aAcc * tA * tA / 2
    if f >= g then return (-(v - cv) + sqrt((v - cv) ^ 2 + 2 * aAcc * g)) / aAcc end
    return vTop - cv > 0 and tA + (g - f) / (vTop - cv) or huge
  end
  return vAt, dAt, reach, acc
end

function M.uAt(res, s)
  local t = res.track
  if s <= t[1].s then return t[1].u end
  for i = 2, #t do
    if s <= t[i].s then
      local a, b = t[i - 1], t[i]
      return b.s > a.s and a.u + (b.u - a.u) * smooth((s - a.s) / (b.s - a.s)) or b.u
    end
  end
  return t[#t].u
end

function M.latAt(res, s) return res.dir * M.uAt(res, s) end

-- The sample at s: e, eP, or nil when unknown.
local function roomAt(room, s)
  local best
  for i = 1, #room do
    if room[i].s <= s then best = room[i] else break end
  end
  if not best or s - best.s > M.STEP_MAX then return nil end
  return best.e, best.eP or best.e
end
M.roomAt = roomAt -- (the caller's own ground checks: a sample holds STEP_MAX m, beyond it nothing is known)

-- One attempt for the first k cars; returns the plan or a refusal, and the ground kind the track needs.
local function build(ego, cars, k, room, opts, P, dir, kind)
  local passed, others = {}, {}
  for i, c in ipairs(cars) do
    if i <= k then passed[#passed + 1] = c else others[#others + 1] = c end
  end
  for _, c in ipairs(opts.others or {}) do others[#others + 1] = c end
  local v, u0 = ego.v, dir * ego.lat
  local uCar, vc = -huge, -huge
  for _, c in ipairs(passed) do
    uCar, vc = max(uCar, dir * c.lat + c.hw), max(vc, c.v)
    if dir * (c.vlat or 0) >= M.DRIFT then return fail("drift") end
  end
  local vNeed = vc + P.surplus
  local uOut = uCar + P.side + ego.hw
  local uBack = min(dir * (opts.uBack or passed[1].lat), uOut)
  -- the own speed: constant, or gaining aAcc up to vMax (the surplus is then the speed beside the first car)
  local aAcc = type(opts.aAcc) == "number" and opts.aAcc > 0 and opts.aAcc or 0
  local vAt, dAt, reach, acc = profile(v, aAcc, max(v, type(opts.vMax) == "number" and opts.vMax or v))
  -- times (s from now) the front reaches the first car's rear and the tail clears the last car's front
  local tIn, tOut, G = huge, -huge, {}
  for i, c in ipairs(passed) do
    tIn = min(tIn, reach(c.s - c.hl - (ego.s + ego.hl) - M.ALONG, c.v))
    local gOut = c.s + c.hl - (ego.s - ego.hl) + M.BACK
    tOut = max(tOut, reach(gOut, c.v))
    G[i] = {gOut, c.v}
  end
  if tIn == huge or tOut == huge then return fail("speed", nil, vNeed) end
  tIn = max(tIn, 0)
  local vIn, vOut = vAt(tIn), vAt(tOut)
  if acc and vIn < vNeed - 1e-9 then return fail("speed", nil, vNeed) end
  local a = M.ALAT[kind]
  local Lm, LmR = LP.changeLength(max(0, uOut - u0), vIn, a), LP.changeLength(uOut - uBack, vOut, a)
  local sHoldA = ego.s + dAt(tIn)
  if sHoldA - Lm < ego.s - 0.5 then return fail("late") end
  local start = max(sHoldA - Lm, ego.s)
  sHoldA = max(sHoldA, start)
  local sHoldB = max(ego.s + dAt(tOut), sHoldA)
  local sEnd = sHoldB + LmR
  local res = {ok = true, k = k, dir = dir, sStart = start, sHoldA = sHoldA, sHoldB = sHoldB, sEnd = sEnd, uOut = uOut,
    tIn = tIn, tOut = tOut, surplus = vIn - vc, vBeside = vIn, aLat = a, kind = kind,
    track = {{s = start, u = u0}, {s = sHoldA, u = uOut}, {s = sHoldB, u = uOut}, {s = sEnd, u = uBack}}}
  for _, p in ipairs(res.track) do p.lat = dir * p.u end
  -- the speed the ground's length asks for: the tail must be clear of the last car and the way back done
  -- where the ground that carries the held stretch ends (a car that accelerates has its own speed: the track's
  -- check below says "shoulder_end" when the ground is too short)
  local needOut, sLimit = uOut + ego.hw + P.edge, nil
  for _, r in ipairs(room) do
    if r.s >= sHoldA and r.e < needOut then sLimit = r.s break end
  end
  local last = room[#room]
  sLimit = sLimit or (last and last.s + M.STEP_MAX) or ego.s
  if not acc then
    local base, vn = vNeed, v -- (the way back is longer the faster: a few rounds settle the speed)
    for _ = 1, 4 do
      local R = sLimit - ego.s - LP.changeLength(uOut - uBack, vn, a)
      vNeed = base
      for _, g in ipairs(G) do vNeed = max(vNeed, R > g[1] and g[2] * R / (R - g[1]) or huge) end
      if vNeed == huge then break end
      vn = vNeed
    end
    -- (a speed the car cannot reach, opts.vMax, is not "speed": the ground's end is the reason then)
    if v < vNeed - 1e-9 and (vNeed <= (opts.vMax or v) or v < vc + P.surplus) then
      res.vNeed = vNeed
      return fail("speed", nil, vNeed)
    end
  end
  res.vNeed = vNeed
  -- the ground and the obstacles along the track
  local worst, obstacles = "paved", opts.obstacles or {}
  local s = start
  while s <= sEnd + 1e-9 do
    local u = M.uAt(res, s)
    local e, eP = roomAt(room, s)
    if not e then return fail("unknown", s) end
    local held = s >= sHoldA and s <= sHoldB
    if e < u + ego.hw + P.edge or (held and e - uCar < P.strip) then
      -- (need: the room the track needs here, the strip beside the passed cars too where they are held)
      local need = u + ego.hw + P.edge
      if held then need = max(need, uCar + P.strip) end
      return fail(s > sHoldB and "shoulder_end" or "narrow", s, nil, {e = e, eP = eP, need = need, uCar = uCar})
    end
    if u + ego.hw + P.edge > eP then worst = "level" end
    for _, o in ipairs(obstacles) do
      if s >= o.s - ego.hl and s <= (o.s2 or o.s) + ego.hl then
        if o.kind == "side_road" then return fail("side_road", s) end
        if abs(u - dir * o.lat) < ego.hw + (o.w or 0.3) + P.obst then return fail(o.kind or "obstacle", s) end
      end
    end
    s = s + STEP
  end
  -- the cars, passed or not, against the own body in time (the lane back included)
  local t, tEnd = 0, reach(sEnd - ego.s, 0) + 0.5
  while t <= tEnd do
    local s0 = ego.s + dAt(t)
    local u = M.uAt(res, s0)
    for _, list in ipairs({passed, others}) do
      for _, c in ipairs(list) do
        if abs(c.s + c.v * t - s0) < c.hl + ego.hl + 1 and abs(u - dir * c.lat) < c.hw + ego.hw + P.side - 1e-6 then
          return fail("traffic", s0)
        end
      end
    end
    t = t + 0.1
  end
  res.gapStart = passed[1].s + passed[1].v * reach(start - ego.s, 0) - passed[1].hl - (start + ego.hl)
  return res, worst
end

function M.plan(ego, cars, room, opts)
  opts = opts or {}
  if opts.median then return fail("median") end
  if type(cars) ~= "table" or #cars == 0 then return fail("no_cars") end
  local P = {side = param(opts, "side"), edge = param(opts, "edge"), strip = param(opts, "strip"),
    obst = param(opts, "obst"), surplus = param(opts, "surplus")}
  local dir = opts.rhd == false and -1 or 1
  local sorted = {}
  for i, c in ipairs(cars) do sorted[i] = c end
  table.sort(sorted, function(x, y) return x.s < y.s end)
  local first
  for k = #sorted, 1, -1 do
    local r, worst = build(ego, sorted, k, room, opts, P, dir, "paved")
    if r.ok and worst == "level" then r = build(ego, sorted, k, room, opts, P, dir, "level") end
    if r.ok then
      r.first = first -- (the whole group's refusal, when only its first k cars can be passed)
      return r
    end
    first = first or r
  end
  return first
end

return M
