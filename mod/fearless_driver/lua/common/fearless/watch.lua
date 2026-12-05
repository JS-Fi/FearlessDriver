-- fearless/watch: the "would try" pass verdict for the shadow log of manual
-- driving (fearless_vwatch, docs: pt28 agent C report, 0.4.4 P5a). Pure
-- maths, no game globals; loaded with require("fearless/watch").
--
-- While the player drives by hand, the car's Lua runs the own driver's pure
-- pass planning on GE's route window as if the AI were in the car now:
--   W.path(flat, lanes, rhd, junctions) -> path   the window GE sends (fearless/
--                                       window unpack, unpackLanes, unpackJunctions,
--                                       fillHoles), built as the own driver's centre
--                                       path (hw 3, corridor 0.75 / 0.35); path.srcPts
--                                       = the raw points (fearless_vtraffic's centre)
--   W.wish(path, s, v, profile, cap, prior, surfs, mu, accel) -> prof, lim  the wish
--                                       profile without a car ahead: SP.profile with the grip
--                                       limits as fearless_vown's dirLimit (surfs = the
--                                       contact surfaces, fearless_vlearn contactNow; mu =
--                                       the game's friction, default 1; no shoulder, no
--                                       stopCap; accel(v, aGrip) -> a: the pass's
--                                       acceleration over the grip estimate's, fearless_vown
--                                       passAccel's measured envelope as the live plan's,
--                                       0.4.7 pass-047 4; opts.grip.accel the same for the
--                                       verdict's line); lim = the lateral limit at v {surf (the
--                                       lowest one's, nil = the default), grip (fp * k / K0
--                                       * mu: a_lat over EST_SHARE * MU_GAME * g)}
--   W.lead(T, style) -> tr               the nearest car ahead to pass (lead /
--                                       stopped, velocity not rejected) within
--                                       style.passReach of the car
--   W.verdict(T, path, prof, ego, style, now, opts) -> v
--                                       ego = {s, v, lat, dims} (rear axle on path);
--                                       opts = {rhd, hwCar, sight, picAge, picBad, grip =
--                                       {profile, cap, prior, surfs, mu} (the pass line's
--                                       wish grip, as W.wish), lineProf(line, s, v) (its
--                                       wish profile in its place: tests), stopA (the own
--                                       car's braking, fearless_vown stopCap: the plan's and
--                                       the bold hard minimum's, as live; nil: BOLD_A)}.
--                                       v.verdict: "pass" (the AI would try), "lead"
--                                       (no lead), "fit" (passing side does not fit),
--                                       a fearless/pass plan skip ("gain", "horizon"
--                                       + v.sub, "junction"), "sight" (fearless/
--                                       reserve sightOk at the start's margin SIGHT_HYST
--                                       as vown passSightStart: neither seen nor trusted, on
--                                       the plan's need as vown's passRound hold, then
--                                       on the pass line's interval as passAccept: v.need,
--                                       v.needSpawn then the interval's (v.np: reserve
--                                       needInfo, the need's parts, 0.4.7 pass-047 2); v.by "bold":
--                                       the bold sight, 0.4.5 PC 3, with v.bold = true,
--                                       v.floor, v.hardMin, v.boldDiv as vown's pass
--                                       start, opts.stopA its braking), "oncoming" /
--                                       "unknown" (fearless/reserve check on the pass
--                                       line's interval, v.onc = the car), "divider"
--                                       (passAccept's wait: closing on the lead with the
--                                       divider's crossing v.dDiv < v * passDividerT ahead
--                                       of the front), "validate" (fearless/pass validate,
--                                       v.onc = the car, v.vt / v.vlat its meeting time
--                                       and grown lateral margin (validate's rej, 0.4.7
--                                       pass-047 5), or no way back, backTrack,
--                                       without passMargin's margin). A "horizon"
--                                       "sret" carries v.dRet (the return's distance)
--                                       and v.bound (passReach).
--                                       v.slackOf(hint, budget) -> s, state: the oncoming
--                                       lane's time slack of that check (W.slack), only
--                                       when the check ran (the caller computes it for
--                                       a record it writes: RS.check calls cost)
--   W.passLine(path, plan, ego, rhd) -> line  the stand-in pass line (below)
--   W.slack(T, line, prof, ego, iv, style, now, opts, ok, hint, budget) -> s, state
--                                       how far the oncoming cars' arrival may shift
--                                       (earlier or later, the least of both) before
--                                       RS.check's answer ok changes: > 0 the margin of a
--                                       free lane, < 0 how far a refusal failed by; |s| <=
--                                       SLACK_MAX; nil without an oncoming car (not
--                                       skipped). At most budget (SLACK_CHECKS) checks a
--                                       call: the search goes on from hint (the last
--                                       call's state for the same lead and answer), so the
--                                       first records of a lead may give a coarse value
--                                       (a bracket's mid, or the shift cleared both ways
--                                       so far) that the next ones refine to SLACK_RES
--   W.line(path, off) -> line           the path off m sideways (a number, or off(s) of
--                                       the path's s): the stand-in pass line's geometry
--   W.across(path, s, lat, half, rhd) -> div, margin  the divider at s (right-
--                                       positive from the raw route) and the body's
--                                       margin to it as fearless/reserve (< 0: across
--                                       it by RES_PAD; lat = the car's from the path,
--                                       half = its half-width), nil on a one-way sample
-- The acceptance follows fearless_vown passAccept on a stand-in line in place of
-- the evader's: the line leaves the car's own lat with a smoothstep (the least-
-- curvature lane change between parallel ends) over fearless/cons rampReach of
-- the speed (the evader corridor's reach; from the car when the catch-up point is
-- nearer) and is out at the passing offset (the lead's lat + 2 lane halves to the
-- oncoming side) where the rear axle is when the front reaches plan.sIn (cons's
-- cut begins at the lead's back face - car.front), back to the lead's lat over
-- plan.ramp after sEnd. On it as passAccept: RS.interval from the car to sRet +
-- rear + 10 (at sIn), RS.check, the sight on that interval, the divider wait,
-- PS.validate (the passed cars not swept: the stand-in line from a late, close start
-- runs through the lead, 0.4.7 pass-047 4) and PS.backTrack (stopA 7, its default).
-- Not included (an optimistic verdict, "would try"): the evader's real line (its
-- solved shape and side gap), the edge / room checks, the ground probes, the
-- guard and the following (leadStop: the shadow's speed is the human's), the
-- meeting, the crossing, the busy states of a run, the plan's replanning and
-- pads (the decision's age, a shortfall), PS.endOn (the real end), the picture
-- check (VEH.picOk; the sight takes picAge / picBad), a held reservation's union,
-- passOut's commit-lat test (the line starts at the car: always within it), the
-- check on the evader's own profile (only the line's wish), the brakes' stopping
-- capability (stopCap) and the bend ramps' brake prior (fearless/speed curveBrake).
local W = {}

local P = require("fearless/path")
local WIN = require("fearless/window")
local SP = require("fearless/speed")
local GRIP = require("fearless/grip")
local PS = require("fearless/pass")
local RS = require("fearless/reserve")
local LANES = require("fearless/lanes")
local CN = require("fearless/cons")

local abs, huge, min, max, cos, sin = math.abs, math.huge, math.min, math.max, math.cos, math.sin

W.PATH_HW, W.CORRIDOR, W.CORRIDOR_Z = 3, 0.75, 0.35 -- fearless_vown PATH_HW, PATH_CORRIDOR(_Z)
W.LIMIT_K = 0.6 * 0.95 * 9.81 -- fearless_vown EST_SHARE * MU_GAME * GRAVITY (times the surface's mu)
W.JUNCTION_R = 5 -- m: fearless_vown JUNCTION_R
W.REACH = 400 -- m: style.passReach when the style has none
W.LEADS = {lead = true, stopped = true}
W.DIVIDER_T, W.DIVIDER_DV = 1, 3 -- s, m/s: fearless_vown PASS_DIVIDER_T (style.passDividerT first), PASS_DIVIDER_DV
W.RAMP_LEAST = 5   -- m: the stand-in line's shortest lane change (a car already at the catch-up point)
W.SLACK_STEP = 1     -- s: W.slack's first probe each way, doubled up to ...
W.SLACK_MAX = 8      -- s: ... this shift (a pass and reserveTail span ~4-8 s); the change's
W.SLACK_RES = 0.1    -- s: bracket halved to this
W.SLACK_CHECKS = 3   -- RS.check calls a slack at most (~0.1-0.3 ms each): the search goes on
W.SLACK_DRIFT = 0.15 -- from the last record's state (hint), widened by this (s)

local function finite(x) return type(x) == "number" and x == x and x > -huge and x < huge end

function W.path(flat, lanes, rhd, junctions)
  local pts = WIN.unpack(flat)
  if type(pts) ~= "table" or #pts < 2 then return nil end
  WIN.unpackLanes(pts, lanes)
  WIN.unpackJunctions(pts, junctions)
  WIN.fillHoles(pts, WIN.HOLE_MAX)
  local path = P.build(pts, {hw = W.PATH_HW, corridor = W.CORRIDOR, corridorZ = W.CORRIDOR_Z})
  if not path then return nil end
  path.srcPts, path.rhd, path.laneKnown = pts, rhd == true, false
  for _, q in ipairs(pts) do
    if finite(q.lf) then path.laneKnown = true end
    -- the samples near a junction point carry its mark (fearless_vown VEH.junctions)
    if q.junction and finite(q.x) and finite(q.y) then
      local s = P.project(path, q.x, q.y, nil, q.z).s
      for _, p in ipairs(path.pts) do
        if abs(p.s - s) <= W.JUNCTION_R then p.junction = true end
      end
    end
  end
  return path
end

-- (the lowest surface in contact as vown's dirLimit; surfs nil: the defaults;
-- the pass's racing share on a loose surface, GRIP.raceFp per surface before the minimum, as vown's g.race,
-- 0.4.8 N3)
local function limitFn(dir, profile, cap, prior, surfs, mu)
  return function(v)
    local lim = GRIP.minLimit(profile, surfs, dir, v, cap, prior, nil, true)
    return lim.fp * (lim.k / GRIP.K0) * W.LIMIT_K * mu
  end
end

function W.wish(path, s, v, profile, cap, prior, surfs, mu, accel)
  profile = type(profile) == "table" and profile or nil
  cap = finite(cap) and cap or 1
  surfs = type(surfs) == "table" and surfs or nil
  mu = finite(mu) and mu > 0 and mu or 1
  v = max(v or 0, 0)
  local aAccel = limitFn("accel", profile, cap, prior, surfs, mu)
  if type(accel) == "function" then
    -- (the pass's acceleration as the live plan's: fearless_vown passAccel, 0.4.7 pass-047 4)
    local base = aAccel
    aAccel = function(vv)
      local a0 = base(vv)
      local ok, a = pcall(accel, vv, a0)
      return ok and finite(a) and a or a0
    end
  end
  local prof = SP.profile(path, {aLat = limitFn("lat", profile, cap, prior, surfs, mu),
    aBrake = limitFn("brake", profile, cap, prior, surfs, mu), aAccel = aAccel, v0 = v, sStart = s})
  local lim = GRIP.minLimit(profile, surfs, "lat", v, cap, prior, nil, true)
  return prof, {surf = lim.surf, grip = lim.fp * (lim.k / GRIP.K0) * mu}
end

function W.lead(T, style)
  if type(T) ~= "table" or type(T.tracks) ~= "table" then return nil end
  local reach = type(style) == "table" and finite(style.passReach) and style.passReach or W.REACH
  local best = nil
  for _, tr in pairs(T.tracks) do
    if W.LEADS[tr.class] and not tr.velBad and tr.pr and finite(tr.ds) and tr.ds > 0 and tr.ds <= reach
      and (not best or tr.ds < best.ds) then
      best = tr
    end
  end
  return best
end

function W.across(path, s, lat, half, rhd)
  local p = P.pointAt(path, s)
  local lf, lb = p.lf, p.lb
  local hw = finite(p.hw) and p.hw > 0 and p.hw or RS.HW_DEFAULT or W.PATH_HW
  if type(lb) == "number" and lb <= 0 then return nil end
  local div = LANES.divider(lf, lb, hw, rhd)
  if not div then div = (type(lf) == "number" and lf <= 0) and (rhd and -hw or hw) or 0 end
  -- the body's offset from the raw route: the path's own (dev) + the car's from the path
  lat = (finite(p.dev) and p.dev or 0) + (finite(lat) and lat or 0)
  if rhd then return div, div - (lat + half + RS.RES_PAD) end
  return div, (lat - half - RS.RES_PAD) - div
end

-- The path offset off m sideways (right-positive) from path, its samples'
-- dev, hw, lf, lb carried over (dev + off), or nil. off: a number or off(s),
-- the offset at the path's s.
function W.line(path, off)
  local pts = path.pts
  local n = #pts
  local fn = type(off) == "function"
  if n < 2 or not (fn or finite(off)) then return nil end
  local function offAt(s) if fn then return off(s) end return off end
  local nodes = {}
  for i, p in ipairs(pts) do
    local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
    local tx, ty = b.x - a.x, b.y - a.y
    local l = math.sqrt(tx * tx + ty * ty)
    local o = offAt(p.s)
    if l < 1e-9 or not finite(o) then return nil end
    nodes[i] = {x = p.x + ty / l * o, y = p.y - tx / l * o, z = p.z, hw = p.hw}
  end
  local line = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  if not line then return nil end
  local hint = nil
  for _, q in ipairs(line.pts) do
    local pr = P.project(path, q.x, q.y, hint)
    hint = pr.i
    local src = P.pointAt(path, pr.s)
    q.dev, q.hw, q.lf, q.lb = (finite(src.dev) and src.dev or 0) + offAt(pr.s), src.hw, src.lf, src.lb
  end
  return line
end

local function smooth(u)
  u = max(0, min(1, u))
  return u * u * (3 - 2 * u)
end

-- The stand-in pass line (the module header): its lateral offset along the
-- path's s as W.line's off(s); nil when no line builds.
function W.passLine(path, plan, ego, rhd)
  local lead = type(plan.cars) == "table" and plan.cars[1] or nil
  local base = lead and finite(lead.lat) and lead.lat or (finite(plan.dLead) and plan.dLead or 0)
  local out = base + (rhd and 1 or -1) * 2 * (plan.laneHalf or 1.75)
  local lat0 = finite(ego.lat) and ego.lat or base
  local front = type(ego.dims) == "table" and finite(ego.dims.front) and ego.dims.front or 3.6
  local sFull = max(plan.sIn - front, ego.s + W.RAMP_LEAST)
  local sA = max(ego.s, sFull - CN.rampReach(ego.v))
  local sR0 = max(plan.sEnd, sFull)
  local sR1 = sR0 + (finite(plan.ramp) and plan.ramp or CN.rampReach(ego.v))
  return W.line(path, function(s)
    if s <= sA then return lat0 end
    if s < sFull then return lat0 + (out - lat0) * smooth((s - sA) / (sFull - sA)) end
    if s <= sR0 then return out end
    if s < sR1 then return out + (base - out) * smooth((s - sR0) / (sR1 - sR0)) end
    return base
  end)
end

-- The plan's places on line (fearless_vown passView).
local function viewOn(plan, path, line)
  local function sOn(s)
    local q = P.pointAt(path, s)
    return P.project(line, q.x, q.y, nil, q.z).s
  end
  local v = {}
  for key, x in pairs(plan) do v[key] = x end
  v.cars = {}
  for i, cr in ipairs(plan.cars or {}) do
    local cc = {}
    for key, x in pairs(cr) do cc[key] = x end
    cc.s = sOn(cr.s)
    v.cars[i] = cc
  end
  v.s, v.sIn, v.sEnd, v.sRet, v.path = sOn(plan.s), sOn(plan.sIn), sOn(plan.sEnd), sOn(plan.sRet), line
  return v
end

-- T with its oncoming cars (not skipped) dt s later on their way (< 0: earlier):
-- the place moved back along the velocity, the prediction's growth unchanged.
local function shifted(T, dt, skip)
  local tracks = {}
  for id, tr in pairs(T.tracks) do
    if tr.class == "oncoming" and not skip[id] and finite(tr.x) and finite(tr.y) then
      local d = (finite(tr.speed) and tr.speed or 0) * dt
      local h = tr.myaw or tr.byaw or 0
      local pr = type(tr.pr) == "table" and setmetatable({s = tr.pr.s - d * (tr.cosPsi or 1)}, {__index = tr.pr})
        or nil
      tracks[id] = setmetatable({pr = pr, x = tr.x - d * cos(h), y = tr.y - d * sin(h)}, {__index = tr})
    else
      tracks[id] = tr
    end
  end
  return setmetatable({tracks = tracks}, {__index = T})
end

-- The search state of one direction (1: the oncoming cars later, -1: earlier):
-- lo the largest shift probed without a change, hi the least one with (nil:
-- none yet). A shift's change is taken as contiguous beyond it (one conflict
-- window: one oncoming car, or cars close together).
local function newDir(lo, hi) return {lo = lo or 0, hi = hi} end

-- The next probe of the search (dir, shift) or nil when it is done: an
-- unexplored direction below the nearest change first (it may be nearer),
-- doubling from SLACK_STEP; then the nearest change's bracket halved to SLACK_RES.
local function nextProbe(S)
  local best = nil
  for _, d in ipairs({1, -1}) do
    if S[d].hi and (not best or S[d].hi < S[best].hi) then best = d end
  end
  local cap = best and S[best].hi or W.SLACK_MAX
  local ext, extLo = nil, huge
  for _, d in ipairs({1, -1}) do
    if not S[d].hi and S[d].lo < cap - 1e-9 and S[d].lo < extLo then ext, extLo = d, S[d].lo end
  end
  if ext then return ext, min(cap, extLo > 0 and 2 * extLo or W.SLACK_STEP) end
  if best and S[best].hi - S[best].lo > W.SLACK_RES then return best, (S[best].lo + S[best].hi) / 2 end
  return nil
end

function W.slack(T, line, prof, ego, iv, style, now, opts, ok, hint, budget)
  local skip = type(opts) == "table" and type(opts.skip) == "table" and opts.skip or {}
  local any = false
  for id, tr in pairs(T.tracks) do
    if tr.class == "oncoming" and not skip[id] then
      any = true
      break
    end
  end
  if not any then return nil end
  ok = ok == true
  -- the last record's state (the same lead and answer), widened by SLACK_DRIFT
  -- (the slack moves only with the own plan or a car's speed)
  local S = {[1] = newDir(), [-1] = newDir()}
  if type(hint) == "table" and hint.ok == ok and type(hint[1]) == "table" and type(hint[-1]) == "table" then
    for _, d in ipairs({1, -1}) do
      local h = hint[d]
      S[d] = newDir(max(0, h.lo - W.SLACK_DRIFT), h.hi and h.hi + W.SLACK_DRIFT)
    end
  end
  budget = budget or W.SLACK_CHECKS
  while budget > 0 do
    local d, t = nextProbe(S)
    if not d then break end
    budget = budget - 1
    local changed = (RS.check(shifted(T, d * t, skip), line, prof, ego, iv, style, now, opts) == true) ~= ok
    if changed then S[d].hi = min(S[d].hi or huge, t) else S[d].lo = max(S[d].lo, min(t, S[d].hi or huge)) end
  end
  -- the estimate: the nearest change's bracket mid, else the shift cleared both ways
  local est = nil
  for _, d in ipairs({1, -1}) do
    if S[d].hi then est = min(est or huge, (S[d].lo + S[d].hi) / 2) end
  end
  if not est then est = min(S[1].lo, S[-1].lo) end
  est = min(est, W.SLACK_MAX)
  S.ok = ok
  return ok and est or -est, S
end

-- (dRet: the horizon "sret" branch's return distance, with bound = passReach; 0.4.7 pass-047 5)
-- (gapId, gapWhy, gaps, dFront, dRear, nb, gapRef, queue: fearless/pass gapInfo and the bold need, 0.4.7 pass-047 3)
local PLAN_KEYS = {"mode", "dPass", "tPass", "need", "needSpawn", "np", "vWish", "vL", "gap", "sub", "bound", "dRet",
  "gapId", "gapWhy", "gaps", "dFront", "dRear", "nb", "gapRef", "queue"}

local function copyPlan(out, src)
  for _, key in ipairs(PLAN_KEYS) do
    if src[key] ~= nil then out[key] = src[key] end
  end
end

-- (fearless_vown passBold / boldLog: the bold sight's conditions and log fields, 0.4.5 PC 3; at a start's
-- margin SIGHT_HYST over the need as passBold's, 0.4.5 PC fix 3; still: a standing lead's, plan.standing)
local function boldOf(T, need, skip, hardMin, div, style, still)
  if not (finite(need) and finite(hardMin) and finite(div)) then return nil end
  return {free = RS.oncFree(T, need + RS.SIGHT_HYST, skip, style), min = hardMin, div = div, still = still == true}
end

-- (0.4.8 fix I) a refused sight (by nil): the bold condition that failed, reserve boldWhy, as out.boldWhy with
-- floor, hardMin, boldDiv (fearless_vown boldWhyLog); nothing when the bold sight is not considered ("off")
local function boldOut(out, by, needSpawn, bold, style, sight, sightOpts)
  out.bold, out.floor, out.hardMin, out.boldDiv, out.boldWhy = nil, nil, nil, nil, nil
  if by == nil and type(bold) == "table" then
    local why, fl = RS.boldWhy(sight, needSpawn, style, sightOpts)
    if why ~= nil and why ~= "off" then
      out.boldWhy, out.floor, out.hardMin, out.boldDiv = why, fl, bold.min, bold.div
    end
    return
  end
  if by ~= "bold" then return end
  out.bold, out.floor = true, RS.boldFloor(needSpawn, style, bold and bold.still)
  out.hardMin, out.boldDiv = bold and bold.min, bold and bold.div
end

function W.verdict(T, path, prof, ego, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  local rhd = opts.rhd == true
  local tr = W.lead(T, style)
  if not tr then return {verdict = "lead"} end
  local out = {id = tr.id}
  -- a road whose lanes are not known: the passing side beside the lead must
  -- fit the car (fearless_vown passRound / fearless/pass fits)
  if not path.laneKnown then
    local fit, info = PS.fits(tr, opts.hwCar, ego.dims.halfWidth, style, rhd)
    if not fit then
      out.verdict, out.fit = "fit", info
      return out
    end
  end
  -- (opts.stopA: the bold sight's hard minimum at the live braking, fearless_vown passRound's; 0.4.5 PC fix 4)
  local plan, why, info = PS.plan(T, path, prof, ego, style, {id = tr.id, now = now, rhd = rhd, stopA = opts.stopA})
  if not plan then
    out.verdict = why
    if type(info) == "table" then copyPlan(out, info) end
    return out
  end
  copyPlan(out, plan)
  out.ids = #plan.ids
  -- (fearless_vown passSightStart: the start's margin over the committed rounds' test, 0.4.5 PC 5)
  local sightOpts = {picAge = opts.picAge, picBad = opts.picBad, margin = RS.SIGHT_HYST}
  local skip = {}
  for _, id in ipairs(plan.ids) do skip[id] = true end
  if plan.mode == "oncoming" then
    -- (fearless_vown passRound's hold before the probe; the bold sight as its passBold, 0.4.5 PC 3)
    sightOpts.bold = boldOf(T, plan.need, skip, plan.boldMin, plan.boldDiv, style, plan.standing)
    local by = RS.sightOk(opts.sight, plan.need, plan.needSpawn, style, sightOpts)
    out.by = by
    boldOut(out, by, plan.needSpawn, sightOpts.bold, style, opts.sight, sightOpts)
    if not by then
      out.verdict = "sight"
      return out
    end
  end
  -- the acceptance on the stand-in pass line (the module header; fearless_vown
  -- passAccept), the passed cars skipped
  local line = W.passLine(path, plan, ego, rhd)
  if not line then
    out.verdict = "pass"
    return out
  end
  local q = P.pointAt(path, ego.s)
  local d = ego.dims
  local egoL = {s = P.project(line, q.x, q.y, nil, q.z).s, v = ego.v, dims = d, lat = 0}
  local g = type(opts.grip) == "table" and opts.grip or {}
  local lprof = type(opts.lineProf) == "function" and opts.lineProf(line, egoL.s, ego.v)
    or W.wish(line, egoL.s, ego.v, g.profile, g.cap, g.prior, g.surfs, g.mu, g.accel)
  local view = viewOn(plan, path, line)
  if plan.mode == "oncoming" then
    local s0, _, iv = RS.interval(line, {halfWidth = d.halfWidth}, {rhd = rhd, from = egoL.s,
      to = view.sRet + d.rear + 10, at = view.sIn})
    if s0 then
      local copts = {rhd = rhd, skip = skip}
      local free, cwhy, onc = RS.check(T, line, lprof, egoL, iv, style, now, copts)
      out.slackOf = function(hint, budget)
        return W.slack(T, line, lprof, egoL, iv, style, now, copts, free, hint, budget)
      end
      if not free then
        out.verdict, out.onc = cwhy or "oncoming", onc
        return out
      end
      -- the sight on the line's interval from the commitment (passAccept's R.by)
      out.need = RS.sightNeed(iv, egoL, lprof, style, {commit = true})
      out.needSpawn = RS.sightNeedSpawn(iv, egoL, lprof, style, {commit = true})
      out.np = RS.needInfo(iv, egoL, lprof, {commit = true})
      local hA, dv = RS.boldNeed(iv, egoL, lprof, style, {stopA = opts.stopA})
      sightOpts.bold = boldOf(T, out.need, skip, hA, dv, style)
      out.by = RS.sightOk(opts.sight, out.need, out.needSpawn, style, sightOpts)
      boldOut(out, out.by, out.needSpawn, sightOpts.bold, style, opts.sight, sightOpts)
      if not out.by then
        out.verdict = "sight"
        return out
      end
      -- closing on the lead with the divider near: passAccept waits ("divider";
      -- with style.passDividerT a body already over it at the car does not)
      out.dDiv = s0 - (egoL.s + d.front)
      local divT = finite(style.passDividerT) and style.passDividerT or W.DIVIDER_T
      local early = ego.v > (plan.vL or 0) + W.DIVIDER_DV and out.dDiv < ego.v * divT
      if early and out.dDiv <= 0 and finite(style.passDividerT) then early = false end
      if early then
        out.verdict = "divider"
        return out
      end
    end
  end
  -- (the passed cars are not swept, opts.skipPassed: the stand-in line from the human's late, close start runs
  -- through the lead, which the evader's real line never does - its side gap is the evader's, not included
  -- here; 0.4.7 pass-047 4, diag 5: #2, #4, #7, #10, #14 were "validate" on the passed lead itself)
  local okA, _, idA, mA, rejA = PS.validate(T, line, lprof, egoL, style, now, {plan = view, sRet = view.sRet,
    skipPassed = true})
  if not okA then
    out.verdict, out.onc = "validate", idA
    if rejA then out.vt, out.vlat = rejA.t, rejA.lat end
    return out
  end
  local okB = PS.backTrack(T, line, egoL, view, style, now, {})
  if not okB and not (type(mA) == "number" and mA >= (style.passMargin or 30)) then
    out.verdict = "validate"
    return out
  end
  out.verdict = "pass"
  return out
end

return W
