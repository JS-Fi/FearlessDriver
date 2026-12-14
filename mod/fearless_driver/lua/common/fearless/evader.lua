-- fearless/evader: the own driver's evasion decision and commitment
-- (docs/v0.3.3-evasion-plan.md 4). Pure logic, no game globals; loaded with
-- require("fearless/evader"). fearless_vown passes each frame's inputs (ctx)
-- and the ground probe functions of fearless_vobstacle (io), so the whole
-- decision runs in the tests without the game.
--
-- States: idle -> deciding (a confirmed obstacle: wait for its cell probe,
-- solve every candidate, ground-probe the valid solutions in pass time
-- order) -> active (committed: the obstacle is a constraint of the line,
-- fearless/cons, and the validated solution the driving path; every later
-- window is solved within the constraints and validated, 0.3.6 8.4) ->
-- idle once the car has passed every constraint and the driving path is
-- back within the line mode's own bounds (M.prune: a passed constraint
-- keeps its evasion corridor without its cut until then; a further
-- obstacle confirmed meanwhile is decided with the list, decision 4).
-- A rejection leaves the 0.3.2 stop plan
-- in force and is retried quietly from the state then at most REPLAN_HZ
-- times per second (the stop plan's braking may make a pass feasible; a
-- ground probe result is reused for a line within PROBE_REUSE of the probed
-- one), unless the cell map itself rules the pass out (FINAL). The decision
-- runs over frames (FRAME_SOLVES line solves each), and a car that came to
-- a stop before the obstacle with the decision open holds still for up to
-- DECIDE_HOLD s (M.holds) before the run parks. (The 0.3.3 frozen
-- manoeuvre, evade.plan / line / stitch, was removed in 8.4 part C2b.)
--
-- ctx: win (route window = the driving path while deciding, fearless/path,
-- with srcPts), seq (its GE seq), sCar (rear axle on win), v (m/s), obs
-- (fearless_vobstacle.tick result or nil), dt (frame s), car {halfWidth,
-- front, rear} (m from the rear axle), aBrake (the hardest braking),
-- pose {x, y (rear axle), fx, fy, rear} (cons.passed), list (the active
-- constraints, optional), solve(pts, list) -> path | nil, why (the line
-- within the constraints, anchored to the driving path; never unbounded),
-- popts(shoulder) -> the driving profile's speed.profile opts (aLat,
-- aAccel, aBrake, vMax; the shoulder's grip when shoulder); for M.prune
-- also path (the driving path), home (M.atHome of it at the car), t (s).
-- Optional (0.4.0 10.4): obs.retry = true marks an obstacle whose rejection
-- is never final (a synthetic probe of a parked car, fearless/parked: it may
-- leave, an oncoming car may pass): every failure, also a FINAL reason, is
-- retried quietly at most RETRY_HZ times per second (ev.retries[id], per
-- id), the id never counts as handled "rejected". ctx.accept(cons, sol,
-- popts) -> ok, why: asked for a candidate whose ground probe accepted it,
-- after its braking envelope holds (commitOrReplan); sol = {path, prof (the
-- speed profile from the car now: popts, v0 = v), s (the rear axle on
-- path), v, c (the gap candidate), list (the constraints with cons), line
-- (the probed line)}. false rejects the candidate with why ("oncoming" |
-- "sight"), the next one in order is tried, none left -> a retry. Without
-- ctx.accept nothing changes.
-- Optional (0.4.3, docs/briefs/v0.4.3-squeeze.md): ctx.squeeze = {gap (m),
-- v (m/s)} (fearless_vown for a standing car, obs.src "traffic": style
-- squeezeGap, squeezeV) lets a gap too narrow for EV.MARGIN be passed with
-- the side margin gap at a planned speed of at most v there (the
-- constraint's margin and vCap, fearless/cons; c.squeeze). A road
-- candidate whose solve fails "empty" or "anchor" is also tried as a
-- squeeze (with ctx.squeeze) and as a shoulder candidate of the same gap
-- when the gap reaches beyond the road edge (c.shoulder, shoulderMax from
-- the gap's outer edge); the swept ground probe still decides the shoulder.
-- A quiet retry's rejection is logged again when its reasons change and at
-- least every REJECT_LOG_S while it keeps failing.
-- Optional (q134b, docs/briefs/q134_standing_car.md): ctx.escalate = {level
-- (1..3), movable (cn) -> bool} (fearless_vown for a standing car the own
-- car has waited behind for stuckWait + N s, VEH.escalate) widens the
-- decision only for that standstill: level >= 1 with ctx.squeeze lowers
-- the default margin of the movable active constraints (ctx.list) to the
-- squeeze gap and tries each failed candidate again with the movable
-- constraints' passing sides flipped (c.flip: the car passes the old
-- obstacle on its other side); level >= 2 lets a shoulder candidate's
-- corners exceed the shoulder allowance by CN.EDGE_EXTRA (cons.edgeExtra;
-- the swept ground probe still decides the ground); level >= 3 (q156)
-- raises that extra to CN.EDGE_EXTRA3 and (q134c, docs/briefs/q134c_over.md)
-- tries each failed candidate once more as an "over" twin (c.over, suffix "o"):
-- the movable (static) constraints become over copies the solve ignores for
-- clearance (CN: no cut, no keep-clear) at the squeeze speed (their vCap), the
-- solution's ground probe is the swept crawl probe with opts.over = M.OVER_MAX
-- (the most obstacle top driven over), and a vehicle is never one of them.
-- io: probe(key, line, opts) -> bool (opts.swept, opts.kerb, opts.refStep: probe.newGround's),
-- result(key) -> nil | {state, ok, reason}, cancel(key), send(fields) (the
-- "evade" log message).
local EV = require("fearless/evade")
local P = require("fearless/path")
local CN = require("fearless/cons")
local SP = require("fearless/speed")

local M = {}
M.REACT = 0.25        -- s of reaction before the braking envelope applies (cons.REACT)
M.RAYS_PER_M = 28     -- ground probe rays per metre of line (fearless/probe: 5 downward
                      -- rays per 0.5 m sample, then the obstacle scan)
M.BUDGET = 120        -- probe rays per frame (fearless_vobstacle PROBE_BUDGET)
M.REPLAN_HZ = 10      -- a failed decision is tried again from the state then at most this often
M.RETRY_HZ = 2        -- ... and a retry obstacle's (obs.retry: a synthetic probe, its decision every time)
M.FRAME_SOLVES = 1    -- candidate line solves per frame while deciding (the frame's cost)
M.PROBE_REUSE = 0.3   -- m: a line this close to an earlier attempt's takes its ground probe result
M.PROBE_SHIFT_MAX = 20 -- m: ... or a retry obstacle's road line moved along the road at most this far with its
                      -- corridor (M.shifted; the ground it moved onto is not probed again, the radar still
                      -- scans the driving path; beyond it the decision probes again)
M.PROBE_SHIFT_LEN = 1 -- m: ... the corridor's front and back moved by the same distance within this
M.PROBE_SHIFT_N = 2   -- ... compared with the newest probes this many
M.PROBE_REFRESH = 5   -- m: a line taken this far moved probes itself in the background (ev.bg), so that the
                      -- next ones still find a probe within PROBE_SHIFT_MAX
M.CACHE_MAX = 8       -- an obstacle's ground probe results kept (the oldest dropped)
M.DECIDE_HOLD = 3     -- s the car may stand still before the obstacle while a decision is open
M.HOLD_V = 0.3        -- m/s: standing still (fearless_vown PARK_SPEED)
M.COMMIT_LAT = 0.3    -- m: a solution this far from the driving path at the car plans again (commit)
-- (q117) m: the same for a close overtake (ctx.close): from a few metres behind the lead the line out starts at once and the
-- probe's age (~0.5 s of travel) puts the car 0.4 - 0.9 m beside it; it came back to the line within its first metres
-- (a refusal "moved" every second held a pass that was wanted at 7 m for 11 s at 12 m/s). The acceptance checks the
-- solution from the car's place as before.
M.COMMIT_LAT_PASS = 0.6
-- (q117) m/s: the speed the braking envelope may be exceeded by for an overtake's line out (ctx.accept): from close
-- behind the lead the line out is at the grip's limit and the car's speed was 0.1 m/s over it at 20 m/s ("speed",
-- the pass held until the car had dropped back 25 m); the driving profile sheds that in the first metres.
M.SPEED_SLACK_PASS = 0.2
M.OVER_MAX = 0.5      -- m (q134c): the tallest obstacle top an over twin drives over (the ground probe's opts.over)
M.COMMIT_MARGIN = 0.5 -- m: the line's start must lie this far ahead of the rear axle
M.BRAKE_HEADROOM = 1.15 -- the braking to the entry speed planned with this headroom
M.SKIP_GAP = 0.3      -- m around the footprint in which a cluster is the passed obstacle
M.OWN_PAD = 0.15      -- m around the confirmed hit when the probe found no own run
M.RAYS_PER_M_SWEPT = 30 -- the swept ground probe of a shoulder (fearless/probe opts.swept: 6 rays per sample)
M.REF_STEP = 10       -- m: a road line's ground reference every this far along it (fearless/probe opts.refStep:
                      -- its z is a chord between window nodes up to ~46 m apart, ~0.45 m off a rolling road;
                      -- 0.4.8 fix M); a shoulder's swept probe keeps its ends
M.LOCAL_TAIL = 80     -- m of the local window beyond the evasion corridor's reach (its taper, the way back)
M.OUT_TOL = 0.05      -- m: a line this far outside the line mode's own bounds is off them (the probe's extent)
M.PROBE_TAIL = 25     -- m probed beyond the evasion corridor when a solution carries no own bounds
M.TIE = 0.05          -- s: pass times this close are a tie (the smaller offset, then the car's side)
M.RETURN_TOL = 0.1    -- m: a driving path this far outside the line mode's own bounds at the car is back (prune)
M.REJECT_LOG_S = 10   -- s: a quiet retry's unchanged rejection is logged again at least this often
M.TWIN_FAIL = {empty = true, anchor = true} -- a road candidate's solve failures that try its squeeze / shoulder twin
-- ctx.accept refusals that clear by themselves (the oncoming car passes, the
-- sight opens, an overtake's plan is rebuilt): a road candidate refused for
-- one of them keeps a shoulder squeeze waiting (step, "road_wait")
M.TRANSIENT_REFUSE = {pass_long = true, sight = true, oncoming = true, stopped = true, rebuild = true, confirm = true}
-- ... and those that retry a retry obstacle at REPLAN_HZ (retryLater): the
-- oncoming car and the sight, an overtake's moving footprints ("validate":
-- the oncoming car still meeting the line as it goes by) and its traffic
-- picture's age ("picture"); "confirm" (commitOrReplan) keeps the cadence.
-- Not "rebuild" (a stale plan: the next attempt probes a new line anyway,
-- and one begun sooner while the car still closes on the lead measured
-- its end on a changing speed: a 22 fps pass refused "short", 6.4 -> 13 s)
-- nor "divider" (it clears as the car comes nearer the lead: at REPLAN_HZ
-- the start came right at PASS_DIVIDER_T, too soon for the abort of a
-- lead speeding up to show before the divider)
M.QUICK_REFUSE = {sight = true, oncoming = true, stopped = true, validate = true, picture = true, confirm = true,
  pass_long = true} -- (q106 "pass_long": an overtake's longer line refused, decided again on the usual one)
-- ("stopped": fearless/reserve check's name for a stopped car beside the line, 0.4.7; refused as "oncoming" before)
-- A start after a quick retry (QUICK_REFUSE) waits until the acceptance
-- has held for the same candidate over this long (one REPLAN_HZ round,
-- commitOrReplan): a momentary opening of a hold asked 10 times a second
-- is not taken; a refusal meanwhile restarts it
M.CONFIRM_T = 0.1
-- (0.4.6 L) A way-out sample of a moved road line that lies laterally
-- between the line mode's own bound and the moved probed line (road between
-- two known-good places, M.shifted between) counts as covered only when the
-- car reaches the divider (ctx.divDist) no sooner than the background
-- probe's verdict (its expected duration, bgExpect) + BG_MARGIN: a bad
-- verdict still gives the pass up before the divider (fearless_vown "ground")
M.BG_MARGIN = 0.3     -- s
M.BG_FRAMES = 40      -- frames a background probe is expected to take before one was measured (~0.6 s at 60 fps)
M.DIV_ACC = 3         -- m/s^2: the time to the divider taken at most this acceleration from the speed now
-- (0.4.6 L part 4) A road line moved along the road whose new solve leaves
-- the moved probed line only farther out (consecutive solves of one
-- candidate swing their outward extent ~0.4 m) drives the moved probed line
-- itself (M.lineShift: the same plan moved with the car, its ground probed),
-- when the candidate's offset and the corridor's lateral faces stayed within
-- SHIFT_LINE_TOL and the car is on that line at its start (its place within
-- SHIFT_LINE_LAT of it, its heading within SHIFT_LINE_HEAD); the solve's
-- start and far end join it over SHIFT_LINE_RAMP
M.SHIFT_LINE_TOL = 0.05  -- m
M.SHIFT_LINE_LAT = 0.1   -- m
M.SHIFT_LINE_HEAD = 0.05 -- rad
M.SHIFT_LINE_RAMP = 10   -- m

local abs, min, max, huge = math.abs, math.min, math.max, math.huge

local function finite(x)
  return type(x) == "number" and x == x and x > -huge and x < huge
end

local function round2(x) return finite(x) and math.floor(x * 100 + 0.5) / 100 or nil end

function M.new()
  -- handled[id] = "rejected" | "passed"; keys numbers the ground probes of the run
  return {state = "idle", handled = {}, keys = 0, frames = 0}
end

local function send(io, fields)
  if io.send then io.send(fields) end
end

local function cancelAll(ev, io)
  -- (a cached result has no key; cancel(nil) would cancel every probe)
  for _, cd in ipairs(ev.cur and ev.cur.cands or {}) do if cd.key then io.cancel(cd.key) end end
end

-- Leaves the decision: rejected (handled, never decided again) or dropped
-- (the obstacle was lost or a nearer one appeared; it may come back).
-- The state once a decision ends: active while constraints remain (a
-- decision for a further obstacle ran beside them, 0.3.6 8.4 decision 4).
local function settle(ev)
  ev.state, ev.cur = ev.rec and "active" or "idle", nil
end

-- A retry obstacle's next attempt (obs.retry): at RETRY_HZ, never final;
-- at REPLAN_HZ while a road candidate the ground accepted is held by a
-- refusal that clears by itself (cur.quick: QUICK_REFUSE, e.g. an
-- overtake's oncoming car passing; 0.4.6 L: the RETRY_HZ wait was half of
-- the ~1.1 s from the hold's opening to the start)
local function retryLater(ev, cur, reason)
  ev.retries = ev.retries or {}
  local hz = cur.quick and M.REPLAN_HZ or M.RETRY_HZ
  ev.retries[cur.id] = {at = (ev.clock or 0) + 1 / hz, attempt = cur.attempt + 1, cache = cur.cache,
    reason = reason, quick = cur.quick or nil}
end

-- Whether a rejection of cur (key: its reason and the candidates' reasons)
-- is logged: always on a first attempt; a quiet retry's when the key
-- changed since the last one logged for the id or REJECT_LOG_S passed.
local function logDue(ev, cur, key)
  ev.logged = ev.logged or {}
  local lg = ev.logged[cur.id]
  local clock = ev.clock or 0
  if cur.quiet and lg and lg.key == key and clock - lg.at < M.REJECT_LOG_S - 1e-9 then return false end
  ev.logged[cur.id] = {key = key, at = clock}
  return true
end

local function leave(ev, ctx, io, reason, final)
  local cur = ev.cur
  cancelAll(ev, io)
  if final and cur.retry then
    retryLater(ev, cur, reason)
  elseif final then
    ev.handled[cur.id], ev.retry = "rejected", nil
  end
  if (not cur.quiet or final) and logDue(ev, cur, tostring(reason)) then
    send(io, {phase = "reject", id = cur.id, win = ctx.seq, reason = reason, attempt = cur.attempt,
      dropped = not final or nil, retry = cur.quiet or nil})
  end
  settle(ev)
  return nil
end

-- Road half-width at s on win as seen from the own path: the route's
-- half-width less the path's offset from the route (conservative, symmetric),
-- and the road's edge on each side of the path (the right one nearer by the
-- offset, lat > 0 = right): hw, hwL, hwR. way (a pass in the own direction's
-- lanes): the sides reach a one-way carriageway's paved room (q113: wl, wr).
local function roadHalf(win, s, way)
  local p = P.pointAt(win, s)
  local pr = P.project(win, p.x, p.y, nil, p.z)
  local a, b = win.pts[pr.i], win.pts[pr.i + 1]
  local da = a.dev or 0
  local db = b and b.dev or da -- a separate statement: in one, da would be the global
  local len = b and b.s - a.s or 0
  local t = len > 1e-9 and min(1, max(0, (pr.s - a.s) / len)) or 0
  local dev = da + (db - da) * t
  local wL, wR = p.hw, p.hw
  if way then wL, wR = max(p.hw, a.wl or 0), max(p.hw, a.wr or 0) end
  return max(0, p.hw - abs(dev)), max(0, wL + dev), max(0, wR - dev)
end

-- The side margin of an overtake's probe (ctx.obs.margin, fearless/pass
-- probe: style passSideGap to the passed cars; 0.4.3 Q) when it is usable,
-- else nil (EV.MARGIN).
local function passMarginOf(ctx)
  local m = type(ctx.obs) == "table" and ctx.obs.src == "pass" and ctx.obs.margin or nil
  return finite(m) and m >= 0 and m or nil
end

-- The obstacle's own run: the one at the confirmed hit, or a small one there.
local function ownRun(probe)
  local h = probe.hits and probe.hits[1]
  local best, bestD = nil, huge
  if finite(h) then
    for _, r in ipairs(probe.runs or {}) do
      local d = max(0, r.lo - h, h - r.hi)
      if d < bestD then best, bestD = r, d end
    end
  end
  if best and bestD <= 0.3 then return best end
  h = finite(h) and h or 0
  return {lo = h - M.OWN_PAD, hi = h + M.OWN_PAD, sFront = probe.sFront, sBack = probe.sBack, long = probe.long}
end

-- The runs the car sweeps over sideways on the way to off and back (its
-- half-width included), the own run always; long = one of them is long.
local function crossedRuns(probe, off, half)
  local lo, hi = min(0, off) - half, max(0, off) + half
  local own = ownRun(probe)
  local out, long = {own}, own.long == true
  for _, r in ipairs(probe.runs or {}) do
    if r ~= own and r.hi >= lo and r.lo <= hi then
      out[#out + 1] = r
      if r.long then long = true end
    end
  end
  return out, long
end

-- The path's offset from the raw route (its samples' dev) at s.
local function devOn(path, s)
  local pts = path.pts
  local i = 1
  while i < #pts - 1 and pts[i + 1].s < s do i = i + 1 end
  local a, b = pts[i], pts[i + 1] or pts[i]
  local da, db = finite(a.dev) and a.dev or 0, finite(b.dev) and b.dev or 0
  local len = b.s - a.s
  local t = len > 1e-9 and min(1, max(0, (s - a.s) / len)) or 0
  return da + (db - da) * t
end

-- (q134b) The standstill escalation level of the decision (ctx.escalate.level,
-- 0 = none): only for a standing car's probe (obs.src "traffic").
function M.escLevel(ctx)
  local e = ctx.escalate
  local l = type(e) == "table" and type(ctx.obs) == "table" and ctx.obs.src == "traffic" and e.level
  return finite(l) and l >= 1 and l or 0
end

-- The constraint (fearless/cons make) of passing the confirmed obstacle
-- through gap candidate c (evade.candidates, offsets on ctx.win): the car
-- passes on the gap's side of the obstacle's own run; the footprint is the
-- runs the car sweeps over on the way to c.off (0.3.3's crossedRuns) on
-- that side, the occupied runs beyond the gap cut the other bound (far).
-- Returns it or nil, why ("long_side" | "runs").
local function constraintFor(ctx, probe, c)
  local half = ctx.car.halfWidth
  local own = ownRun(probe)
  local passLeft = (own.lo + own.hi) / 2 >= (c.lo + c.hi) / 2
  local crossed, long = crossedRuns(probe, c.off, half)
  if long then return nil, "long_side" end
  local runs, far = {}, {}
  local sF, sB = huge, -huge
  for _, r in ipairs(crossed) do
    if r == own or (passLeft and r.lo >= c.hi - 1e-6) or (not passLeft and r.hi <= c.lo + 1e-6) then
      runs[#runs + 1] = r
      sF, sB = min(sF, r.sFront), max(sB, r.sBack)
    end
  end
  for _, r in ipairs(probe.runs or {}) do
    if (passLeft and r.hi <= c.lo + 1e-6) or (not passLeft and r.lo >= c.hi - 1e-6) then far[#far + 1] = r end
  end
  if #runs == 0 or not (finite(sF) and finite(sB)) then return nil, "runs" end
  -- an unbounded side (fearless/probe, the length probe): its occupied
  -- cells reached the edge of the probed side area, so nothing beside the
  -- run was measured over its length - never passed on that side
  for _, r in ipairs(runs) do
    if (passLeft and r.unboundedL) or (not passLeft and r.unboundedR) then return nil, "unbounded" end
  end
  -- the 0.3.3 limit of a shoulder candidate: the gap's outer edge, from the raw route
  -- a squeeze (c.squeeze): ctx.squeeze's side margin at most its speed
  local sq = c.squeeze and ctx.squeeze or nil
  local pm = passMarginOf(ctx)
  local margin = sq and sq.gap or pm or EV.MARGIN
  local shoulderMax = nil
  if c.shoulder then
    local dev = devOn(ctx.win, sF)
    shoulderMax = (passLeft and -(c.lo + dev) or (c.hi + dev)) - half - margin
  end
  local crawl = ctx.obs.crawl and ctx.crawlV
  local cons, why = CN.make(ctx.win, {id = ctx.obs.id, side = passLeft and "left" or "right", sFront = sF,
    sBack = sB, runs = runs, far = #far > 0 and far or nil, v = ctx.v, shoulder = c.shoulder,
    shoulderMax = shoulderMax, margin = ctx.obs.queueSqueeze and ctx.sideGap or sq and sq.gap or pm,
    vCap = crawl or ctx.obs.queueSqueeze and ctx.squeeze and ctx.squeeze.v or sq and sq.v or nil,
    edge = not sq and pm and finite(ctx.obs.edge) and ctx.obs.edge or nil, way = ctx.obs.way})
  -- the evasion corridor reaches back to the car's place at the decision
  -- (cons.apply c.from): a line left wide by the previous pass may turn
  -- from where the car is; the ground probe covers the line from the car
  if cons and type(ctx.pose) == "table" and finite(ctx.pose.x) and finite(ctx.pose.y) then
    cons.from = {x = ctx.pose.x, y = ctx.pose.y}
  end
  if cons and ctx.obs.queueSqueeze then cons.queueSqueeze, cons.wideRight = true, c.wideRight end
  -- (q134b review) whether this constraint's passing side may be flipped later (escalated): the
  -- other side of the run was mapped (no unbounded run on it) and no other occupied run lies on it
  -- (the constraint keeps neither, so a flip without this would pass an unmeasured or crowded side)
  if cons then
    local ok = true
    for _, r in ipairs(runs) do
      if (passLeft and r.unboundedR) or (not passLeft and r.unboundedL) then ok = false end
    end
    for _, r in ipairs(probe.runs or {}) do
      if r ~= own and ((passLeft and r.lo >= own.hi - 1e-6) or (not passLeft and r.hi <= own.lo + 1e-6)) then ok = false end
      -- (re-review) any run's unmeasured edge toward the new side, swept by the line or not
      if (passLeft and r.unboundedR) or (not passLeft and r.unboundedL) then ok = false end
    end
    cons.flipOk = ok or nil
  end
  -- (q134b) a standstill's shoulder candidate: corners a little beyond the allowance
  if cons and c.shoulder and M.escLevel(ctx) >= 2 then
    cons.edgeExtra = M.escLevel(ctx) >= 3 and CN.EDGE_EXTRA3 or CN.EDGE_EXTRA
  end
  if cons and crawl then
    cons.crawl, cons.kerbProbe = true, c.shoulder
    -- Reserve the centre margin in the solve. The yawed body's corners
    -- can use the rest of the gap if the swept ground probe clears it.
    if shoulderMax then cons.shoulderEdge = shoulderMax + half + margin end
  end
  return cons, why
end

-- The probe line of a solution: the path's points (world {x, y, z}) over
-- [s0, s1], its ends interpolated.
local function probeLine(path, s0, s1)
  s0, s1 = max(0, s0), min(path.length, s1)
  if s1 - s0 < 1 then return nil end
  local function pt(s)
    local p = P.pointAt(path, s)
    return {x = p.x, y = p.y, z = p.z or 0}
  end
  local out = {pt(s0)}
  for _, p in ipairs(path.pts) do
    if p.s > s0 + 1e-6 and p.s < s1 - 1e-6 then out[#out + 1] = {x = p.x, y = p.y, z = p.z or 0} end
  end
  out[#out + 1] = pt(s1)
  return out, s1 - s0
end

-- Whether sample p carries the line mode's own bounds, and lies outside them.
local function bounded(p) return finite(p.nlo) and finite(p.nhi) and finite(p.dev) end
local function outside(p) return p.dev < p.nlo - M.OUT_TOL or p.dev > p.nhi + M.OUT_TOL end

-- The last arc length on path where its line lies outside the line mode's
-- own bounds (fearless/cons apply's nlo, nhi on the samples: the evasion
-- corridor's widening, taper included), nil when nowhere; false when the
-- samples carry no such bounds.
function M.lastOutside(path)
  local last, known = nil, false
  for _, p in ipairs(path.pts) do
    if bounded(p) then
      known = true
      if outside(p) then last = p.s end
    end
  end
  return known and last
end

-- Where a solution's ground probe ends: the car's front past the last
-- stretch where the line lies outside the line mode's own bounds (only the
-- probe proves the ground there), at least the end of the obstacle's
-- influence interval (the edge map's records next to the obstacle are
-- ignored, fearless/cons). Inside those bounds the edge probe already
-- covers the line, which may stay off-centre after the pass (the normal
-- full-road line); a second obstacle ahead is the radar's and a new
-- decision's. Samples without the bounds: the corridor's end + PROBE_TAIL.
local function probeEnd(path, sB, car, cons)
  local s0 = sB + car.rear + EV.FACE_GAP
  local last = M.lastOutside(path)
  if last == false then return s0 + cons.reach + M.PROBE_TAIL end
  return max(s0, (last or s0) + car.front)
end

-- True when every stretch of path outside the line mode's own bounds lies
-- on the ground-probed line of rec (rec.probeLine, world points; its end
-- rec.probeEnd): a rebuilt window (fearless_vown consWindow) may not lead
-- the line off the bounds beyond what the probe proved, neither past its
-- end nor sideways off it. Every such sample from the line's start on lies
-- within PROBE_REUSE of the line (the tolerance within which a line counts
-- as the probed one, cachedResult; the probe's outer rays run at the car's
-- edges, fearless/probe, so it proves no more beside them).
function M.probeCovers(rec, path)
  if not (rec and rec.probeEnd) then return true end
  local last = M.lastOutside(path)
  if not last then return last == nil end
  if last > P.project(path, rec.probeEnd.x, rec.probeEnd.y).s + 1e-6 then return false end
  local line = rec.probeLine
  if type(line) ~= "table" or #line < 2 then return false end
  local s0 = P.project(path, line[1].x, line[1].y).s
  local out = {}
  for _, p in ipairs(path.pts) do
    if p.s >= s0 - 1e-6 and bounded(p) and outside(p) then out[#out + 1] = p end
  end
  return #out == 0 or M.sameLine(out, line, M.PROBE_REUSE)
end

-- The braking headroom of a new driving path while evading (fearless_vown
-- consWindow, every accepted switch): the least braking with which path
-- holds the braking envelope from the car at sCar with speed v (cons
-- brakeNeed, stopA capped by popts.stopMax), with BRAKE_HEADROOM as at the
-- commitment, so the speed profile (vown's aNeed) plans with what the new
-- path needs. Raises rec.aNeed, never lowers it, never above the cap.
-- Returns true, or false, "speed" (rec unchanged) when the path needs more
-- than the cap; a last-resort record keeps its full braking.
function M.retarget(rec, path, popts, sCar, v, stopA)
  local cap = CN.stopOf(popts, stopA)
  if rec.lastResort then
    rec.aNeed = cap
    return true
  end
  local need = CN.brakeNeed(path, popts, sCar, v, stopA, M.REACT)
  if not need then return false, "speed" end
  rec.aNeed = min(cap, max(rec.aNeed or 0, need * M.BRAKE_HEADROOM))
  return true
end

-- The car's rear axle on path (ctx.pose).
local function carS(ctx, path)
  return P.project(path, ctx.pose.x, ctx.pose.y).s
end

-- The feasibility check of a solution at the car (cons validate opts).
local function checkOpts(ctx, path, popts, react)
  local s = carS(ctx, path)
  local v = ctx.close and ctx.v - M.SPEED_SLACK_PASS or ctx.v
  return {from = s, feasible = {popts = popts, sCar = s, v = v, stopA = ctx.aBrake, react = react}}, s
end

-- True when line a (world points) lies within tol of polyline b at every
-- point: the same ground-probed line (a retry's solution moved by the car's
-- progress, or nearly the same line again). a may be shorter than b (it
-- starts at the car), never longer by more than tol at either end.
function M.sameLine(a, b, tol)
  local nb, j = #b, 1
  if #a < 1 or nb < 2 then return false end
  local tol2 = tol * tol
  for _, p in ipairs(a) do
    local best = huge
    -- a and b run the same way: the nearest segment never lies far behind
    for i = max(1, j - 2), nb - 1 do
      local q, r = b[i], b[i + 1]
      local ex, ey = r.x - q.x, r.y - q.y
      local l2 = ex * ex + ey * ey
      local t = l2 > 1e-12 and min(1, max(0, ((p.x - q.x) * ex + (p.y - q.y) * ey) / l2)) or 0
      local dx, dy = p.x - q.x - t * ex, p.y - q.y - t * ey
      local d = dx * dx + dy * dy
      if d < best then best, j = d, i end
      if best <= tol2 and d > best + 4 * tol2 then break end
    end
    if best > tol2 then return false end
  end
  return true
end

-- The ground probe's kind for candidate c, its ray set: a shoulder line's
-- probe runs its outer rays CN.SWEPT_PAD beyond the car's edges (io.probe's
-- swept), a road line's at the edges (Codex re-review of P1c: a shoulder
-- line accepted on a road probe's result never had its outer ray checked).
-- A side opened with no road room (cons kerbProbe) adds the low kerb chords
-- (probe KERB_H): its own kind (PF fix 2).
local function probeKind(c, cons)
  -- (q134c) an over solution's own kind: its result depends on the obstacle top limit and on the
  -- line's swept widths (ctx.sweep), so it never matches another kind's cached result
  if c and c.over then return "over:" .. tostring(M.OVER_MAX) end
  if cons and cons.queueSqueeze then return cons.wideRight and "queue_wide" or "queue" end
  if not (c and c.shoulder) then return "road" end
  return "shoulder:" .. tostring(CN.SWEPT_PAD) .. (cons and cons.kerbProbe and ":kerb" or "")
end

-- io.probe's opts for candidate c (its constraint cons).
local function probeOpts(c, cons)
  -- (q134c) an over twin: the swept crawl probe (the car crawls over the obstacle) that lets a hit
  -- up to M.OVER_MAX high pass (probe opts.over); a road candidate's too, whatever its side
  if c and c.over then
    return {swept = 0, kerb = true, scanSwept = true, crawl = true, over = M.OVER_MAX}
  end
  if not (c and c.shoulder) then return {refStep = M.REF_STEP} end
  return {swept = CN.SWEPT_PAD, kerb = cons and cons.kerbProbe == true or nil,
    scanSwept = cons and cons.crawl or nil}
end

-- The distance cache entry e's corridor moved along win to cons (front and
-- back by the same d within PROBE_SHIFT_LEN, |d| <= PROBE_SHIFT_MAX), nil
-- when it moved otherwise.
local function shiftOf(e, cons, win)
  if not (e.front and e.back and cons and cons.front and cons.back and win) then return nil end
  local function sOn(q) return P.project(win, q.x, q.y).s end
  local dF, dB = sOn(cons.front) - sOn(e.front), sOn(cons.back) - sOn(e.back)
  if abs(dF - dB) > M.PROBE_SHIFT_LEN or abs(dF) > M.PROBE_SHIFT_MAX then return nil end
  return (dF + dB) / 2
end

-- e's probed line in road coordinates on win ({s, lat}), moved by d (its
-- points behind the window's start dropped: their projection clamps to
-- it); nil with fewer than 2 points.
local function movedLine(e, win, d)
  local old = {}
  for _, q in ipairs(e.line) do
    local pq = P.project(win, q.x, q.y)
    if pq.s > 1e-3 and (#old == 0 or pq.s + d > old[#old].s) then old[#old + 1] = {s = pq.s + d, lat = pq.lat} end
  end
  return #old >= 2 and old or nil
end

-- The lateral of moved line old at s and its slope there (old's span
-- clamped); j: the segment to search from (returned for the next call).
local function latOn(old, s, j)
  j = j or 1
  while j < #old - 1 and old[j + 1].s < s do j = j + 1 end
  local a, b = old[j], old[j + 1]
  local ds = b.s - a.s
  local t = ds > 1e-9 and (s - a.s) / ds or 0
  return a.lat + t * (b.lat - a.lat), ds > 1e-9 and (b.lat - a.lat) / ds or 0, j
end

-- True when a retry obstacle's road solution (path, its probe line from
-- s0, its constraint cons) is the probed line of cache entry e moved along
-- the road (0.4.6 L: an overtake held by an oncoming car is decided again
-- every round while the car and the lead drive on, the same corridor
-- shifted with them): on win (the driving path, road coordinates) the
-- constraint's front and back moved by the same d (within PROBE_SHIFT_LEN:
-- no car joined or left the corridor), |d| <= PROBE_SHIFT_MAX, and every
-- sample of path off the line mode's own bounds lies on the probed line
-- moved by d within tol, inside its span. The samples within the bounds
-- need no probe (the line mode's own driving, as M.probeCovers). A line
-- moved sideways, a longer or shorter corridor, a span the moved probe does
-- not cover or a shift beyond the bound is probed again. sNear (optional,
-- on win): no sample off the bounds outside the span the probe itself ran
-- over (the ground it never saw: the return's end moved on, or the way out
-- moved back) lies before it (0.4.6 L: the car's reach in 2 s and its stop).
-- between (optional): a sample off the bounds farther than tol from the
-- moved line but laterally between the line mode's own bound and it (the
-- probed line farther out at the same s) counts too; the third result is
-- the number of such samples (the caller decides whether they may count).
-- between "beyond" (M.lineShift): a sample farther out than the moved line
-- counts too (the fourth result: their number); "beyond" and "line" (no
-- sample off the moved line at all): an off-bounds far end past the moved
-- span beyond sNear is allowed (the fifth result: its samples).
function M.shifted(e, path, s0, cons, win, tol, sNear, between)
  if not path then return false end
  local d = shiftOf(e, cons, win)
  if not d then return false end
  local last = M.lastOutside(path)
  if last == false then return false end
  local old = movedLine(e, win, d)
  if not old then return false end
  local oLo, oHi = old[1].s - d, old[#old].s - d
  local j, nB, nO, nF = 1, 0, 0, 0
  for _, p in ipairs(path.pts) do
    if p.s >= s0 - 1e-6 and bounded(p) and outside(p) then
      local pq = P.project(win, p.x, p.y)
      while j < #old - 1 and old[j + 1].s < pq.s do j = j + 1 end
      local a, b = old[j], old[j + 1]
      -- (a moved line taken itself, between "beyond" / "line": its far end
      -- may run on past the moved span beyond sNear, as the rest of the
      -- ground the probe never saw)
      local far = pq.s > b.s + 1e-6 and (between == "beyond" or between == "line") and sNear and pq.s >= sNear
      if not far and (pq.s < a.s - 1e-6 or pq.s > b.s + 1e-6) then return false end
      if sNear and (pq.s < oLo or pq.s > oHi) and pq.s < sNear then return false end
      local t = b.s - a.s > 1e-9 and (pq.s - a.s) / (b.s - a.s) or 0
      local lo = a.lat + t * (b.lat - a.lat)
      if far then
        nF = nF + 1
      elseif abs(pq.lat - lo) > tol then
        -- (the side the sample left the bounds on: dev and lat both grow to
        -- the right, fearless/cons frame and fearless/path project)
        local out = p.dev > p.nhi + M.OUT_TOL and 1 or -1
        if between and between ~= "line" and out * (lo - pq.lat) > tol then
          nB = nB + 1
        elseif between == "beyond" then
          nO = nO + 1
        else
          return false
        end
      end
    end
  end
  return true, d, nB, nO, nF
end

-- (0.4.6 L part 4) The moved probed line of cache entry e as the pass line
-- of sl (a retry obstacle's road solution; its probe line starting at s0 on
-- sl.path), or nil: when the corridor only moved along the road (shiftOf,
-- the candidate's offset and the corridor's lateral faces on win within
-- SHIFT_LINE_TOL) and sl's new solve leaves the moved line only farther out
-- than it (M.shifted's other conditions holding: its span, sNear), the
-- solve is moved onto that line (P.shift; from its start over
-- SHIFT_LINE_RAMP, its far end back to the solve over SHIFT_LINE_RAMP) -
-- the same plan moved with the car - when the line lies at the car's place
-- (sl's start) within SHIFT_LINE_LAT of the solve and its heading within
-- SHIFT_LINE_HEAD of the car's (pose: {x, y, fx, fy}). The result must
-- itself lie on the moved line off the own bounds (M.shifted strict, tol
-- PROBE_REUSE); the caller validates it as any line. Returns the path, d.
function M.lineShift(e, sl, s0, win, sNear, pose)
  if not (e.kind == "road" and e.res and e.res.ok and finite(e.off) and sl.c and finite(sl.c.off)) then return nil end
  if sl.c.shoulder or abs(e.off - sl.c.off) > M.SHIFT_LINE_TOL then return nil end
  local cons, path = sl.cons, sl.path
  local d = shiftOf(e, cons, win)
  if not d then return nil end
  local function lat(q) return P.project(win, q.x, q.y).lat end
  if abs(lat(cons.front) - lat(e.front)) > M.SHIFT_LINE_TOL or abs(lat(cons.back) - lat(e.back)) > M.SHIFT_LINE_TOL then
    return nil
  end
  -- the solve leaves the moved line only farther out (else the strict or
  -- between reuse decided), nowhere farther in (0.4.6 L review: a solve
  -- that keeps off an island nose at one sample and lies beyond elsewhere)
  local okO, _, nB, nO = M.shifted(e, path, s0, cons, win, M.PROBE_REUSE, sNear, "beyond")
  if not (okO and nO > 0 and nB == 0) then return nil end
  local old = movedLine(e, win, d)
  if not old then return nil end
  -- the car on the moved line at the line's start: its place and heading
  local q0 = P.pointAt(path, s0)
  local w0 = P.project(win, q0.x, q0.y)
  if w0.s < old[1].s - 1e-6 or w0.s > old[#old].s then return nil end
  local l0, k0 = latOn(old, w0.s)
  if abs(l0 - w0.lat) > M.SHIFT_LINE_LAT then return nil end
  if not (pose and finite(pose.fx) and finite(pose.fy)) then return nil end
  local wc = P.pointAt(win, P.project(win, pose.x, pose.y).s)
  local hn = math.sqrt(pose.fx * pose.fx + pose.fy * pose.fy)
  if hn < 1e-6 then return nil end
  -- the car's heading against the road (right-positive, as lat) and the line's
  local hCar = math.asin(max(-1, min(1, (wc.tx * pose.fy - wc.ty * pose.fx) / hn))) * -1
  if abs(math.atan(k0) - hCar) > M.SHIFT_LINE_HEAD then return nil end
  local sEnd = old[#old].s
  local by, j, dEnd = {}, 1, nil
  local ramp = M.SHIFT_LINE_RAMP
  for _, p in ipairs(path.pts) do
    local o = 0
    if p.s >= s0 - 1e-6 then
      local pq = P.project(win, p.x, p.y)
      if pq.s <= sEnd then
        local lo
        lo, _, j = latOn(old, max(pq.s, old[1].s), j)
        o = (lo - pq.lat) * min(1, (p.s - s0) / ramp)
        dEnd = o
      elseif dEnd then
        o = dEnd * max(0, 1 - (pq.s - sEnd) / ramp)
      end
    end
    by[p.s] = o
  end
  local moved = P.shift(path, function(s) return by[s] or 0 end)
  if not moved then return nil end
  -- (0.4.6 L review) inside the solve's corridor at every sample (fearless/
  -- cons apply's blo, bhi: the constraints' bounds the solve kept; a sample
  -- where the solve itself lies outside them only no farther out)
  for i, q in ipairs(moved.pts) do
    local p = path.pts[i]
    if finite(q.blo) and finite(q.bhi) and finite(q.dev) and finite(p.dev) then
      if q.dev > q.bhi + M.OUT_TOL and q.dev > p.dev + 1e-6 then return nil end
      if q.dev < q.blo - M.OUT_TOL and q.dev < p.dev - 1e-6 then return nil end
    end
  end
  moved.line = path.line
  if not M.shifted(e, moved, s0, cons, win, M.PROBE_REUSE, sNear, "line") then return nil end
  return moved, d
end

-- The ground probe result kept for a line like this one probed the same
-- kind (cur.cache: the results of this obstacle's earlier attempts), nil
-- when none. sl, win (optional): the solution of a retry obstacle's road
-- candidate and the driving path, which also take an accepted probe of the
-- same corridor moved along the road (M.shifted; the PROBE_SHIFT_N newest;
-- then also the distance it moved and the entry; sNear: M.shifted's).
-- A probe result joins an obstacle's cache (at most CACHE_MAX, the oldest
-- dropped; e.at the clock then, for the reuse's log).
local function remember(cache, e, clock)
  e.at = e.at or clock
  cache[#cache + 1] = e
  if #cache > M.CACHE_MAX then table.remove(cache, 1) end
end

-- divOk (optional, a pass: ctx.divDist): whether sl may take a moved probe
-- at all (0.4.6 L review: its divider after the background verdict, the
-- strict reuse's too; M.shifted between only with it).
local function cachedResult(cache, line, kind, sl, win, sNear, divOk)
  for _, e in ipairs(cache or {}) do
    if e.kind == kind and M.sameLine(line, e.line, M.PROBE_REUSE) then return e.res end
  end
  if sl and win and kind == "road" then
    local s0 = P.project(sl.path, line[1].x, line[1].y).s
    local n = 0
    for i = #cache, 1, -1 do
      local e = cache[i]
      if e.kind == kind then
        n = n + 1
        if e.res and e.res.ok then
          local ok, d = M.shifted(e, sl.path, s0, sl.cons, win, M.PROBE_REUSE, sNear)
          if ok and (not divOk or divOk(sl)) then return e.res, d, e end
          if divOk then
            local okB, dB, nB = M.shifted(e, sl.path, s0, sl.cons, win, M.PROBE_REUSE, sNear, true)
            if okB and nB > 0 and divOk(sl) then return e.res, dB, e, nB end
          end
        end
        if n >= M.PROBE_SHIFT_N then break end
      end
    end
  end
  return nil
end

-- True when constraint id is on rec's list.
local function listed(rec, id)
  for _, c in ipairs(rec.list or {}) do if c.id == id then return true end end
  return false
end

-- Reasons a retry cannot change (the cell probe's map, the gaps in it):
-- the obstacle is rejected for good.
local FINAL = {unmapped = true, long = true, unseen = true, no_gap = true, long_side = true, runs = true,
  unbounded = true}

-- True when the stop plan can no longer stop the car before the obstacle:
-- its speed above the braking envelope to it (ctx.aBrake after REACT; obs.d
-- the car's front to the obstacle). A pass is then the last resort: one
-- that only fails the braking envelope ("speed") is accepted and braked
-- through at ctx.aBrake (0.3.6 8.4 part C2, the late obstacle (b)).
local function cannotStop(ctx)
  local d, v, a = ctx.obs and ctx.obs.d, ctx.v, ctx.aBrake
  if not (finite(d) and finite(v) and finite(a) and a > 0) then return false end
  local room = d - max(v, 0) * M.REACT
  return room <= 0 or v * v > 2 * a * room
end

-- A decision that found no pass (reason): logged on the first attempt and
-- again when a quiet retry's reasons change or REJECT_LOG_S passed (logDue),
-- then retried from the state then, at most
-- REPLAN_HZ times per second (0.3.6 8.4 decision 3: the stop plan's braking
-- lowers the speed meanwhile), unless the reason is FINAL. Also the id
-- counts as rejected meanwhile (the radar stops for it; M.holds).
-- Every candidate's reason (0.3.6 8.4 C2: the final reason alone hides
-- the informative one), e.g. "L:empty,R:anchor"; a shoulder candidate's
-- side carries an "s", a squeeze's a "q".
local function why(cur, c, reason)
  local w = cur.why
  if not w then return end
  w[#w + 1] = (c.side or "?") .. (c.shoulder and "s" or "") .. (c.squeeze and "q" or "") .. (c.flip and "f" or "") .. (c.over and "o" or "") .. ":" .. tostring(reason)
end

local function reasons(cur)
  return cur.why and #cur.why > 0 and table.concat(cur.why, ",") or nil
end

local function fail(ev, ctx, io, reason)
  local cur = ev.cur
  cancelAll(ev, io)
  local rs = reasons(cur)
  if logDue(ev, cur, tostring(reason) .. "|" .. tostring(rs)) then
    -- (a validate "edge" failure's place: the corner's s on the solution,
    -- its lateral and the allowance there, 0.4.4 P1a)
    local e = cur.edgeInfo
    -- (an "empty" solve's failing sample, 0.4.5 PF 1)
    local m = cur.emptyInfo
    -- (a ground probe's height / step / slope reject: its failing sample,
    -- fearless/probe groundResult at; 0.4.8 fix M)
    -- (0.4.8 Codex fix 3) only with the reason of the candidate it came from (cur.groundWhy): a later
    -- candidate's other reject (e.g. "blocked") no longer carries an earlier one's height sample
    local g, hit = cur.groundWhy == reason and cur.groundInfo or nil, cur.scanHit
    send(io, {phase = "reject", id = cur.id, win = ctx.seq, reason = reason, attempt = cur.attempt,
      hit = hit and {s = round2(hit.s + (cur.scanStart or M.COMMIT_MARGIN)), lat = round2(hit.lat), h = round2(hit.h)}
        or nil,
      reasons = rs, retry = cur.retry, edge_s = e and round2(e.s), edge_lat = e and round2(e.lat),
      edge_allow = e and round2(e.allow), empty_cand = m and m.cand, empty_i = m and m.i,
      empty_s = m and round2(m.s), empty_lo = m and round2(m.lo), empty_hi = m and round2(m.hi),
      empty_hw = m and round2(m.hw), empty_bad = m and m.bad, empty_bad_s = m and round2(m.badS),
      hw_l = m and round2(m.hwL), hw_r = m and round2(m.hwR),
      -- (0.4.7 pass-047 1) empty_fl / empty_fh: the cut face lateral (raw
      -- route, right-positive) that set the sample's lo / hi, empty_gl /
      -- empty_gh the gap kept to it (margin + halfWidth + track); empty_dev:
      -- the driving path's dev at the sample; empty_ld / empty_din: the
      -- overtake's lead route offset d and the path's dev at sIn
      empty_fl = m and round2(m.faceLo), empty_gl = m and round2(m.gapLo),
      empty_fh = m and round2(m.faceHi), empty_gh = m and round2(m.gapHi),
      empty_dev = m and round2(m.dev), empty_ld = m and round2(m.leadD), empty_din = m and round2(m.devIn),
      height_s = g and round2(g.s), height_dz = g and round2(g.dz), height_k = g and g.k,
      height_d = g and round2(g.d), height_zref = g and round2(g.zRef), line_len = g and round2(g.len)})
  end
  if cur.retry then
    retryLater(ev, cur, reason)
    settle(ev)
    return nil
  end
  ev.handled[cur.id] = "rejected"
  ev.retry = not FINAL[reason] and {id = cur.id, at = ev.clock + 1 / M.REPLAN_HZ, attempt = cur.attempt + 1,
    cache = cur.cache, reason = reason} or nil
  settle(ev)
  return nil
end

-- The decision's work (0.3.6 8.4 decision 3), spread over frames so that
-- none costs more than about one line solve (fearless_vown solveCons: ~3-5
-- ms on a 400 m local window, the whole window up to 15 ms):
--   begin   - the gap candidates and their constraints, the local window
--             (from the window and the car's place of this frame);
--   solve   - per frame M.FRAME_SOLVES candidates: a local solution
--             anchored to the driving path (ctx.solve on cons.localPts of the
--             window, the active constraints and the new one) and its probe
--             line;
--   finish  - the solutions validated from the car's place now with the
--             braking envelope (cons.validate + feasible, the reaction
--             including the ground probes queued before the result), their
--             pass times (cons.passTime on the driving profile: ctx.popts,
--             the shoulder's grip for a shoulder candidate), the valid ones
--             ground-probed in pass time order (a shoulder over the car's
--             swept width; a line like an earlier attempt's within
--             PROBE_REUSE takes its result instead of a new probe).
-- cur.work holds the state between frames; cur.ms the decision's solve
-- time in all, cur.frameMs its largest frame.
-- ctx.squeeze when it is usable ({gap, v} finite, gap below EV.MARGIN), else nil.
local function squeezeOf(ctx)
  local sq = ctx.squeeze
  if type(sq) == "table" and finite(sq.gap) and sq.gap >= 0 and sq.gap < EV.MARGIN and finite(sq.v) and sq.v > 0 then
    return sq
  end
  return nil
end

-- (q134b) Whether active constraint x may be changed by the escalation: the
-- caller's movable(x) (a static obstacle's or a standing car's, never a
-- moving car's or a passed one's).
local function movable(ctx, x)
  local e = ctx.escalate
  return type(x) == "table" and not x.returning and not x.lastResort and type(e) == "table"
    and type(e.movable) == "function" and e.movable(x) == true
end

-- (q134b) Constraint x's copy as the escalation sees it: its default margin
-- at most the squeeze gap, with flip its passing side the other one (only a
-- plain constraint: no far runs, no shoulder or strip, whose sides the
-- footprint alone cannot mirror; and x.flipOk: constraintFor measured its other side).
local function escalated(ctx, x, flip)
  if not movable(ctx, x) then return x end
  local sq = squeezeOf(ctx)
  local t = x
  if sq and (x.margin or EV.MARGIN) > sq.gap then
    t = {}
    for k, v in pairs(x) do t[k] = v end
    t.margin = sq.gap
    -- (q134b review) the narrowed pass is a squeeze: its speed cap too, as constraintFor's squeeze
    t.vCap = min(x.vCap or huge, sq.v)
  end
  if flip and x.flipOk and not x.far and not x.shoulder and not x.strip then
    if t == x then
      t = {}
      for k, v in pairs(x) do t[k] = v end
    end
    t.side = x.side == "left" and "right" or "left"
    t.flipped = true
  end
  return t
end

-- (q134b) Whether any active constraint can be flipped (a candidate's flip twin).
local function flippable(ctx)
  for _, x in ipairs(ctx.list or {}) do
    if movable(ctx, x) and x.flipOk and not x.far and not x.shoulder and not x.strip then return true end
  end
  return false
end

-- (q134c) Whether an over twin exists: a movable active constraint to drive over, and the squeeze
-- speed it is driven over at (squeezeOf: none, no over twin).
local function overable(ctx)
  if not squeezeOf(ctx) then return false end
  for _, x in ipairs(ctx.list or {}) do
    if movable(ctx, x) then return true end
  end
  return false
end

-- A gap candidate's gap; with kinds also its kind (squeeze, shoulder).
local function gapKey(c, kinds)
  local k = string.format("%.3f:%.3f", c.lo, c.hi)
  if kinds then k = k .. (c.squeeze and "q" or "") .. (c.shoulder and "s" or "") .. (c.flip and "f" or "") .. (c.over and "o" or "") end
  return k
end

-- Adds candidate c with its constraint to the decision's work (once per
-- gap and kind), or its reason.
local function addCand(cur, ctx, probe, work, c)
  local key = gapKey(c, true)
  if work.tried[key] then return end
  work.tried[key] = true
  local cons, reason = constraintFor(ctx, probe, c)
  if cons then
    work.cands[#work.cands + 1] = {c = c, cons = cons}
  else
    work.reason = reason
    why(cur, c, reason)
  end
end

-- A copy of candidate c as a squeeze or a shoulder candidate of its gap.
local function twin(c, kind)
  local t = {}
  for k, x in pairs(c) do t[k] = x end
  if kind == "squeeze" then t.squeeze = true elseif kind == "flip" then t.flip = true
  elseif kind == "over" then t.over = true else t.shoulder = true end
  return t
end

-- The twins of candidate c whose solve failed with reason (M.TWIN_FAIL):
-- its squeeze (ctx.squeeze) and, when its gap reaches beyond the road edge
-- on its side (the probe's shoulder cells), its shoulder candidate.
local function addTwins(cur, ctx, probe, work, c, reason)
  if ctx.obs.queueSqueeze then return end
  if not M.TWIN_FAIL[reason] then return end
  -- (q134c) an over twin is the last resort of its gap: no further twins of it
  if c.over then return end
  if not c.squeeze and squeezeOf(ctx) then addCand(cur, ctx, probe, work, twin(c, "squeeze")) end
  -- (q134b) a standstill's escalation: the old obstacle passed on its other side
  if not c.flip and M.escLevel(ctx) >= 1 and flippable(ctx) then addCand(cur, ctx, probe, work, twin(c, "flip")) end
  -- (q134c) level 3: the movable (static) constraints driven over at the squeeze speed
  if not c.over and M.escLevel(ctx) >= 3 and overable(ctx) then addCand(cur, ctx, probe, work, twin(c, "over")) end
  if not c.shoulder then
    local own = ownRun(probe)
    local passLeft = (own.lo + own.hi) / 2 >= (c.lo + c.hi) / 2
    local beyond
    if passLeft then beyond = finite(work.hwL) and -c.lo > work.hwL + 1e-6
    else beyond = finite(work.hwR) and c.hi > work.hwR + 1e-6 end
    if beyond then addCand(cur, ctx, probe, work, twin(c, "shoulder")) end
  end
end

local function planBegin(ev, ctx, probe)
  local cur, half = ev.cur, ctx.car.halfWidth
  local gaps = EV.gaps(probe.cells, {hits = probe.hits})
  local hw, hwL, hwR = roadHalf(ctx.win, probe.sFront, ctx.obs.way)
  -- an overtake: its own margin to the passed cars and none at the road's
  -- edge (the line's bounds keep the body on the road there)
  local pm = passMarginOf(ctx)
  local cands = EV.candidates(gaps, {halfWidth = half, hw = hw, hwL = hwL, hwR = hwR, lat0 = 0,
    margin = ctx.obs.queueSqueeze and ctx.sideGap or pm,
    edgeMargin = pm and 0 or ctx.obs.queueSqueeze and EV.MARGIN or nil})
  -- a squeeze (ctx.squeeze): a gap too narrow for EV.MARGIN with the squeeze's margin
  local sq = squeezeOf(ctx)
  if sq and not ctx.obs.queueSqueeze then
    local wide = {}
    for _, c in ipairs(cands) do wide[gapKey(c)] = true end
    for _, c in ipairs(EV.candidates(gaps, {halfWidth = half, hw = hw, hwL = hwL, hwR = hwR, lat0 = 0,
      margin = sq.gap})) do
      if not wide[gapKey(c)] then
        c.squeeze = true
        cands[#cands + 1] = c
      end
    end
  end
  -- the local window reaches past the evasion corridor's end, so that the
  -- solution is back within the line mode's bounds on it (probeEnd)
  local reach = max(CN.LOCAL_REACH, finite(ctx.obs.reach) and ctx.obs.reach or 0, (probe.sBack or ctx.sCar) - ctx.sCar + CN.rampReach(ctx.v) + M.LOCAL_TAIL)
  local pts = CN.localPts(ctx.win.srcPts, ctx.win, ctx.sCar, reach)
  local work = {i = 0, cands = {}, sols = {}, queue = 0, reason = pts and "no_gap" or "local", pts = pts,
    hwL = hwL, hwR = hwR, tried = {}}
  cur.why, cur.groundInfo, cur.groundWhy = cur.why or {}, nil, nil
  local own = ownRun(probe)
  for _, c in ipairs(pts and cands or {}) do
    if not ctx.obs.queueSqueeze or (not c.shoulder and c.lo + c.hi > own.lo + own.hi) then
      c.wideRight = cur.wideRight
      addCand(cur, ctx, probe, work, c)
    end
  end
  cur.work, cur.ms, cur.frameMs = work, 0, 0
end

local function planSolve(cur, ctx, work, probe)
  for _ = 1, M.FRAME_SOLVES do
    work.i = work.i + 1
    local cd = work.cands[work.i]
    if not cd then return end
    local c, cons = cd.c, cd.cons
    local list = {}
    local esc = M.escLevel(ctx) >= 1
    -- (q134b review) the escalation level this solution needs (commitOrReplan drops it once the level is lower):
    -- 1 = a narrowed or flipped old constraint, 2 = the shoulder's edge extra, 3 = its level-3 extra (q156)
    local need = cons.edgeExtra and (cons.edgeExtra > CN.EDGE_EXTRA and 3 or 2) or 0
    local sqv = c.over and squeezeOf(ctx)
    -- (q134c review 3) an over candidate needs level 3 even when no movable constraint is left to copy
    if c.over then need = 3 end
    for _, x0 in ipairs(ctx.list or {}) do
      local x = x0
      if x.over and not c.over then
        -- (q134c review 4) a committed over run's copy in the next decision's list: a plain constraint
        -- again (a solve that is not an over twin keeps clear of it)
        x = {}
        for k, v in pairs(x0) do x[k] = v end
        x.over = nil
      end
      local t = esc and escalated(ctx, x, c.flip) or x
      if sqv and movable(ctx, x) then
        -- (q134c) driven over: a copy cons ignores for clearance, its speed capped at the squeeze's
        -- (the escalated copy's narrowed margin and cap stay; the lower cap wins)
        local o = {}
        for k, v in pairs(t) do o[k] = v end
        o.over, o.vCap = true, min(t.vCap or huge, sqv.v)
        t = o
        need = 3
      end
      if t ~= x then need = max(need, 1) end
      list[#list + 1] = t
    end
    list[#list + 1] = cons
    local path, failed, sinfo = ctx.solve(work.pts, list)
    if path then
      local sF = P.project(path, cons.front.x, cons.front.y).s
      local sB = P.project(path, cons.back.x, cons.back.y).s
      -- (q134c) an over solution's probe starts at the rear axle like a crawl's: the car stands at the
      -- obstacle it drives over, and its swept probe (over) judges the ground under the car as well
      local start = carS(ctx, path) + ((cons.crawl or c.over) and 0 or M.COMMIT_MARGIN)
      local line, len = probeLine(path, start, probeEnd(path, sB, ctx.car, cons))
      if line then
        if cons.crawl and c.shoulder and ctx.sweep then ctx.sweep(line) end
        -- (q134c) the over probe is the swept crawl probe: it needs the line's swept widths too
        if c.over and ctx.sweep then ctx.sweep(line) end
        work.queue = work.queue + len * (c.shoulder and M.RAYS_PER_M_SWEPT or M.RAYS_PER_M)
        -- a squeeze's speed cap (cons vCap) on the solution's profile and envelope
        local popts = ctx.popts(c.shoulder)
        local caps = CN.caps(path, list, ctx.car)
        -- (q134c review 2) the over probe lets any low obstacle on the line pass, not only the listed ones:
        -- the whole over line at the squeeze speed
        if c.over then
          local sq = squeezeOf(ctx)
          if sq then
            caps = caps or {}
            caps[#caps + 1] = {-1e9, 1e9, sq.v}
          end
        end
        if caps then
          local po = {}
          for k, x in pairs(popts) do po[k] = x end
          po.caps = caps
          popts = po
        end
        work.sols[#work.sols + 1] = {c = c, cons = cons, list = list, path = path, line = line, sF = sF, sB = sB,
          popts = popts, escNeed = need > 0 and need or nil}
      else
        work.reason = "line"
        why(cur, c, "line")
      end
    else
      work.reason = failed or "solve"
      why(cur, c, work.reason)
      -- an "empty" solve's failing sample (cons apply info), the last one
      -- (0.4.5 PF 1: which sample, its bounds, a bad side, the road's half
      -- widths at the obstacle)
      if failed == "empty" and type(sinfo) == "table" and finite(sinfo.s) then
        -- (0.4.7 pass-047 1) the cut faces at the sample (cons: lateral on
        -- the raw route) and the driving path's dev there; an overtake's
        -- lead route offset d and the path's dev at sIn (fearless/pass probe)
        local dev = nil
        if finite(sinfo.x) and finite(sinfo.y) then
          local pr = P.project(ctx.win, sinfo.x, sinfo.y)
          if pr and finite(pr.s) then dev = devOn(ctx.win, pr.s) end
        end
        local o = type(ctx.obs) == "table" and ctx.obs or {}
        cur.emptyInfo = {cand = (c.side or "?") .. (c.shoulder and "s" or "") .. (c.squeeze and "q" or "") .. (c.flip and "f" or "") .. (c.over and "o" or ""),
          i = sinfo.i, s = sinfo.s, lo = sinfo.lo, hi = sinfo.hi, hw = sinfo.hw, bad = sinfo.bad,
          badS = sinfo.badS, hwL = work.hwL, hwR = work.hwR, faceLo = sinfo.faceLo, gapLo = sinfo.gapLo,
          faceHi = sinfo.faceHi, gapHi = sinfo.gapHi, dev = dev, leadD = o.leadD, devIn = o.devIn}
      end
      addTwins(cur, ctx, probe, work, c, failed)
    end
  end
end

-- Starts the background probe of sl's line (ev.bg; obstacle id, its cache):
-- a line taken on a moved probe (M.shifted) is probed itself meanwhile, the
-- result joins the cache (pollBg); a running one of another line is
-- dropped first.
function M.bgProbe(ev, io, id, cache, sl)
  if ev.bg then
    if ev.bg.e.line == sl.line then return end
    io.cancel(ev.bg.key)
    ev.bg = nil
  end
  ev.keys = ev.keys + 1
  local key = "evade" .. ev.keys
  if io.probe(key, sl.line, probeOpts(sl.c, sl.cons)) then
    ev.bg = {key = key, id = id, cache = cache, t0 = ev.clock or 0, f0 = ev.frames or 0, e = {line = sl.line, kind = probeKind(sl.c, sl.cons),
      front = sl.cons.front, back = sl.cons.back, off = sl.c.off}}
  end
end

-- The background probe's expected duration (M.BG_MARGIN): the last one's
-- measured time, at least its frames at this frame's dt (BG_FRAMES before
-- one was measured: a lower frame rate takes longer).
local function bgExpect(ev, dt)
  return max(ev.bgDur or 0, (ev.bgFrames or M.BG_FRAMES) * (finite(dt) and dt or 0))
end

-- The time sl's car (at sl.sAt on its path, speed v) takes at most to reach
-- the divider (ctx.divDist: the front's distance to it on sl's path), nil
-- when unknown; at most DIV_ACC from v, nor slower than sl's profile.
local function divTime(ctx, sl)
  if not (ctx.divDist and sl.sAt) then return nil end
  local dd = ctx.divDist(sl.path, sl.sAt)
  if not finite(dd) then return nil end
  if dd <= 0 then return 0 end
  local v = finite(ctx.v) and max(ctx.v, 0) or 0
  local tA = (math.sqrt(v * v + 2 * M.DIV_ACC * dd) - v) / M.DIV_ACC
  local tP = sl.prof and CN.passTime(sl.path, sl.prof, sl.sAt, sl.sAt + dd) or huge
  return min(tA, tP)
end

-- Takes the moved probed line for sl (M.lineShift; the PROBE_SHIFT_N
-- newest road probes of cur.cache) when it holds as any line does
-- (CN.validate from the car, react: planFinish's) and, with divOk (a pass),
-- its divider comes after the background verdict: sl's path, line, profile
-- and pass time become that line's, sl.cached its probe's result.
local function shiftLine(ev, ctx, cur, sl, sNear, react, divOk)
  local s0 = P.project(sl.path, sl.line[1].x, sl.line[1].y).s
  local n = 0
  for i = #cur.cache, 1, -1 do
    local e = cur.cache[i]
    if e.kind == "road" then
      n = n + 1
      local path, d = M.lineShift(e, sl, s0, ctx.win, sNear, ctx.pose)
      if path then
        local opts, s = checkOpts(ctx, path, sl.popts, react)
        local sB = P.project(path, sl.cons.back.x, sl.cons.back.y).s
        local line = probeLine(path, s0, probeEnd(path, sB, ctx.car, sl.cons))
        if line and CN.validate(path, sl.list, ctx.car, opts) then
          local po = {}
          for k, x in pairs(sl.popts) do po[k] = x end
          po.v0, po.sStart = ctx.v, s
          local on = {path = path, prof = SP.profile(path, po), sAt = s}
          if not divOk or divOk(on) then
            sl.path, sl.line, sl.sB = path, line, sB
            sl.sF = P.project(path, sl.cons.front.x, sl.cons.front.y).s
            sl.prof, sl.sAt, sl.divT = on.prof, s, on.divT
            sl.t = CN.passTime(path, sl.prof, s, sB + ctx.car.rear + EV.FACE_GAP + CN.PASS_AFTER)
            sl.cached, sl.shift, sl.shiftAge, sl.shiftLine = e.res, d, e.at and (ev.clock or 0) - e.at or nil, true
            return true
          end
        end
      end
      if n >= M.PROBE_SHIFT_N then break end
    end
  end
  return false
end

local function planFinish(ev, ctx, io, probe)
  local cur, work = ev.cur, ev.cur.work
  local reason = work.reason
  -- every result comes after all the lines requested (conservative; a
  -- cached result needs no rays, but the order of the others is unknown)
  local react = M.REACT + work.queue / M.BUDGET * ctx.dt
  local late = cannotStop(ctx)
  local list = work.valid or {}
  local nCands = #work.cands
  for _, sl in ipairs(work.sols) do
    local opts, s = checkOpts(ctx, sl.path, sl.popts, react)
    local ok, failed, info = CN.validate(sl.path, sl.list, ctx.car, opts)
    -- (validate checks the clearance and the road edge before the speed)
    if not ok and failed == "speed" and late then ok, sl.lastResort = true, true end
    -- a corner over the road's or the shoulder's allowance: the squeeze
    -- twin's smaller margin needs less of a sidestep (0.4.4 P1a: a ~1 m
    -- sidestep within a few metres failed "edge" on every retry)
    if not ok and failed == "edge" then
      if type(info) == "table" then cur.edgeInfo = info end
      if not ctx.obs.queueSqueeze and not sl.c.squeeze and squeezeOf(ctx) then
        addCand(cur, ctx, probe, work, twin(sl.c, "squeeze"))
      end
    end
    if ok then
      local po = {}
      for k, x in pairs(sl.popts) do po[k] = x end
      po.v0, po.sStart = ctx.v, s
      sl.prof, sl.sAt = SP.profile(sl.path, po), s
      sl.t = CN.passTime(sl.path, sl.prof, s, sl.sB + ctx.car.rear + EV.FACE_GAP + CN.PASS_AFTER)
      list[#list + 1] = sl
    else
      reason = failed
      why(cur, sl.c, failed)
    end
  end
  -- (twins added: solved first, then this round's valid solutions joined by theirs)
  if #work.cands > nCands then
    work.valid, work.sols, work.reason = list, {}, reason
    return nil
  end
  local dev0 = devOn(ctx.win, ctx.sCar)
  -- A shoulder never wins on pass time over a road pass (0.3.3, decision 3:
  -- the road is left only when no road candidate is acceptable); a last
  -- resort comes after every feasible pass.
  table.sort(list, function(a, b)
    if (a.lastResort == true) ~= (b.lastResort == true) then return b.lastResort == true end
    -- (q134c) driving over an obstacle comes after every pass that leaves it alone
    if (a.c.over == true) ~= (b.c.over == true) then return b.c.over == true end
    if (a.c.shoulder == true) ~= (b.c.shoulder == true) then return b.c.shoulder == true end
    if abs(a.t - b.t) >= M.TIE then return a.t < b.t end
    local oa, ob = abs(a.c.off), abs(b.c.off)
    if abs(oa - ob) > 1e-6 then return oa < ob end
    return (a.c.off > 0) == (dev0 >= 0) and (b.c.off > 0) ~= (dev0 >= 0)
  end)
  local probed = {}
  -- (a moved probe leaves no unseen ground within the car's reach in 2 s and its stop)
  local v = finite(ctx.v) and max(ctx.v, 0) or 0
  local aB = finite(ctx.aBrake) and ctx.aBrake > 0 and ctx.aBrake or nil
  local sNear = (ctx.sCar or 0) + v * 2 + (aB and v * v / (2 * aB) or huge)
  -- (a pass: any moved probe only with the divider reached after the
  -- background verdict, its start after the confirmation; 0.4.6 L review)
  local need = bgExpect(ev, ctx.dt) + M.BG_MARGIN + (cur.confirm and M.CONFIRM_T or 0) + (ctx.dt or 0)
  local function divOk(sl)
    local tD = divTime(ctx, sl)
    sl.divT = tD
    return tD ~= nil and tD >= need
  end
  for _, sl in ipairs(list) do
    local shift, e, nB
    -- (q134c) an over solution's result depends on the line's swept widths (ctx.sweep) like a crawl's: no
    -- cached, shifted or remembered result for it, every decision probes its own line
    if not sl.cons.crawl and not sl.c.over then
      sl.cached, shift, e, nB = cachedResult(cur.cache, sl.line, probeKind(sl.c, sl.cons), cur.retry and sl or nil,
        ctx.win, sNear, ctx.divDist and divOk or nil)
    end
    if shift then sl.shift, sl.shiftAge = shift, e and e.at and (ev.clock or 0) - e.at or nil end
    sl.between = nB
    -- (0.4.6 L part 4) the new solve only farther out than a moved probed
    -- line: that line itself (M.lineShift), validated as any line
    if not sl.cons.crawl and not sl.c.over and not sl.cached and cur.retry and not sl.lastResort and probeKind(sl.c, sl.cons) == "road" then
      shiftLine(ev, ctx, cur, sl, sNear, react, ctx.divDist and divOk or nil)
    end
    -- a line taken moved along the road probes itself meanwhile (one at a
    -- time): its result joins the cache for the next decisions, before the
    -- probe it was taken on lies PROBE_SHIFT_MAX behind (M.step)
    if sl.cached and sl.cached.ok and shift and abs(shift) >= M.PROBE_REFRESH and not ev.bg then
      M.bgProbe(ev, io, cur.id, cur.cache, sl)
    end
    if sl.cached then
      if sl.cached.ok or (ctx.obs.queueSqueeze and sl.cached.reason == "blocked") then
        probed[#probed + 1] = sl
      else
        reason = sl.cached.reason or "ground"
        -- (0.4.8 Codex fix 3) the sample kept with its own candidate and reason, none carried over
        cur.groundInfo, cur.groundWhy = sl.cached.at, reason
        if sl.cached.hit and (not cur.scanHit or sl.cached.hit.s < cur.scanHit.s) then cur.scanHit = sl.cached.hit end
        why(cur, sl.c, reason)
      end
    else
      -- (a background probe of an older line would delay this one's: dropped,
      -- not a committed line's own)
      if ev.bg and not ev.bg.rec then
        io.cancel(ev.bg.key)
        ev.bg = nil
      end
      ev.keys = ev.keys + 1
      sl.key = "evade" .. ev.keys
      if io.probe(sl.key, sl.line, probeOpts(sl.c, sl.cons)) then
        probed[#probed + 1] = sl
      else
        sl.key, reason = nil, "probe"
        why(cur, sl.c, reason)
      end
    end
  end
  cur.work = nil
  if #probed == 0 then return fail(ev, ctx, io, cur.attempt > 0 and reason == "speed" and "late" or reason) end
  for _, sl in ipairs(probed) do
    for _, o in ipairs(probed) do
      if o.cons.side ~= sl.cons.side then sl.alt = sl.alt and min(sl.alt, o.t) or o.t end
    end
  end
  cur.cands = probed
  if not cur.quiet then
    local first = probed[1]
    send(io, {phase = "plan", id = cur.id, win = ctx.seq, n = #probed, side = first.c.side, off = first.c.off,
      shoulder = first.c.shoulder, d = ctx.obs.d, attempt = cur.attempt, probe_age = probe.age,
      t_pass = first.t, alt = first.alt, cons = #first.list, decide_v = ctx.v, retries = cur.attempt,
      path_ms = cur.ms, frame_ms = cur.frameMs, last_resort = first.lastResort, reasons = reasons(cur),
      len = probe.len, steps = probe.steps and #probe.steps or 0, shift_d = round2(first.shift),
      shift_age = round2(first.shiftAge), shift_between = first.between,
      div_t = first.shift and round2(first.divT) or nil, shift_line = first.shiftLine})
    cur.planned = true
  end
  return nil
end

-- One frame of the decision's work (see planBegin); its time joins cur.ms.
local function plan(ev, ctx, io, probe)
  local cur = ev.cur
  local t0 = os.clock()
  local res = nil
  -- Synthetic pass runs are relative to their original window. Solve and
  -- probe that corridor; commitOrReplan still checks the live window.
  if ctx.probeWin and ctx.probeWin ~= ctx.win then
    ctx.win = ctx.probeWin
    ctx.sCar = P.project(ctx.win, ctx.pose.x, ctx.pose.y, nil, ctx.pose.z).s
  end
  if not cur.work then
    -- the begin's frame solves nothing (its local window costs a few ms)
    planBegin(ev, ctx, probe)
  else
    local work = cur.work
    if work.i < #work.cands then planSolve(cur, ctx, work, probe) end
    if work.i >= #work.cands then res = planFinish(ev, ctx, io, probe) end
  end
  local ms = (os.clock() - t0) * 1000
  -- (cur is gone when the decision failed in this frame)
  cur.ms, cur.frameMs = (cur.ms or 0) + ms, max(cur.frameMs or 0, ms)
  return res
end

-- Commits to sl if its solution still holds the braking envelope from the
-- car's place now (the ground probe took time; a last resort while the car
-- still cannot stop; else false, "late": the next candidate) and the car is
-- still on its line (a car that stood still for DECIDE_HOLD while the probe
-- ran may be metres from it), else fails (a retry plans again from the
-- state then). The commitment: the
-- constraint (with the accepted shoulder strip) joins the list, the
-- solution becomes the driving path. With constraints active the record
-- takes the new list (theirs and the new one) and keeps their tracking;
-- the entry braking holds for the farther obstacle not yet reached.
local function commitOrReplan(ev, ctx, io, probe, sl)
  local cur, t0 = ev.cur, os.clock()
  -- (q134b review) the escalation that made this candidate possible has ended meanwhile (the own car or the
  -- blocker moved while the ground probe ran): the old limits hold again, the next decision plans from them
  if sl.escNeed and M.escLevel(ctx) < sl.escNeed then return false, "esc_reset" end
  local _, s = checkOpts(ctx, sl.path, sl.popts, M.REACT)
  local ok, fi = CN.feasible(sl.path, sl.popts, s, ctx.close and ctx.v - M.SPEED_SLACK_PASS or ctx.v, ctx.aBrake, M.REACT)
  local lastResort = not ok and sl.lastResort == true and cannotStop(ctx)
  -- (Codex review of P1a: a candidate that lost its braking margin since
  -- planFinish, e.g. carried over a twin round, is refused like the
  -- caller's refusal: the next accepted candidate is tried; "late" ends the
  -- attempt only when none is left)
  if not (ok or lastResort) then return false, "late" end
  -- the solution against the driving path at the car (both anchored to it
  -- while the car drives on; apart once the car stood still for long)
  local pose = ctx.pose
  local onSol = P.project(sl.path, pose.x, pose.y)
  if sl.cons.crawl then
    if not (ctx.obs.crawl and ctx.crawlV and onSol.dist <= M.COMMIT_LAT
      and pose.fx * onSol.tx + pose.fy * onSol.ty >= math.cos(math.rad(45))
      and P.project(sl.path, sl.line[1].x, sl.line[1].y).s <= s + M.COMMIT_LAT) then
      return false, "moved"
    end
  elseif abs(onSol.lat - P.project(ctx.win, pose.x, pose.y).lat) > (ctx.close and M.COMMIT_LAT_PASS or M.COMMIT_LAT) then
    return fail(ev, ctx, io, "moved")
  end
  -- the caller's acceptance (10.4: the oncoming lane's reservation and sight)
  if ctx.accept then
    local po = {}
    for k, x in pairs(sl.popts) do po[k] = x end
    po.v0, po.sStart = ctx.v, s
    local sol = {path = sl.path, prof = SP.profile(sl.path, po), s = s, v = ctx.v, c = sl.c, list = sl.list,
      line = sl.line}
    local okA, whyA = ctx.accept(sl.cons, sol, sl.popts)
    if not okA then return false, whyA or "accept" end
  end
  -- after a quick retry the acceptance must hold over CONFIRM_T for this
  -- candidate (M.CONFIRM_T; the decision stays open meanwhile, step)
  if cur.confirm and not sl.okAt then
    sl.okAt = ev.clock or 0
    return nil
  end
  -- a pass's line taken on a moved probe (any reuse: strict, between,
  -- lineShift): the divider still after the background verdict from now
  -- (planFinish), else the next decision probes (the divider nearer: no
  -- reuse then); the pass crosses it only once that verdict is in
  -- (rec.bgWait, fearless_vown VEH.passGround)
  if sl.shift and ctx.divDist then
    sl.sAt = s
    local tD = divTime(ctx, sl)
    if not (tD and tD >= bgExpect(ev, ctx.dt) + M.BG_MARGIN) then return false, "late" end
    sl.divT = tD
  end
  cancelAll(ev, io)
  -- a line taken on a moved probe gets its own full probe (pollBg: a bad
  -- result marks the record, rec.groundBad; fearless_vown gives a pass up
  -- for it before the divider)
  if sl.shift then M.bgProbe(ev, io, cur.id, cur.cache, sl) end
  local cons = sl.cons
  if sl.c.shoulder then cons.strip = {pts = sl.line, side = cons.side, outer = CN.SWEPT_PAD} end
  cons.off, cons.cand, cons.minClear, cons.lastResort = sl.c.off, sl.c.side, huge, lastResort or nil
  -- the braking the pass may plan: the stopping capability, a shoulder's
  -- grip on a shoulder (popts.stopMax, cons stopOf)
  local cap = CN.stopOf(sl.popts, ctx.aBrake)
  local need = (not lastResort and CN.brakeNeed(sl.path, sl.popts, s, ctx.v, ctx.aBrake, M.REACT)) or cap
  local old = ev.rec
  local shoulder = false
  for _, c in ipairs(sl.list) do shoulder = shoulder or c.shoulder == true end
  local rec = {id = cur.id, path = sl.path, list = sl.list, cons = cons, side = sl.c.side, off = sl.c.off,
    -- (q134c review 2) an over run's speed cap on the whole driving path while it lasts (fearless_vown)
    overV = sl.c.over and squeezeOf(ctx) and squeezeOf(ctx).v or nil,
    shoulder = shoulder, aNeed = min(cap, need * M.BRAKE_HEADROOM), footprint = cons.footprint,
    s1 = {x = cons.front.x, y = cons.front.y}, clock = ctx.obs.t, minClear = old and old.minClear or huge,
    maxErr = old and old.maxErr or 0, tPass = sl.t, popts = sl.popts, probeEnd = sl.line[#sl.line],
    probeLine = sl.line, lastResort = lastResort or nil, bgWait = sl.shift ~= nil or nil}
  if lastResort then rec.aNeed = cap end
  if old and not old.pastS1 then
    rec.aNeed = min(cap, max(rec.aNeed, old.aNeed or 0))
    local sOld = P.project(sl.path, old.s1.x, old.s1.y).s
    if sOld > P.project(sl.path, rec.s1.x, rec.s1.y).s then rec.s1 = old.s1 end
  end
  if not cur.planned then
    -- a quiet retry: its plan is logged with the commitment
    send(io, {phase = "plan", id = cur.id, win = ctx.seq, n = #cur.cands, side = sl.c.side, off = sl.c.off,
      shoulder = sl.c.shoulder, d = ctx.obs.d, attempt = cur.attempt, probe_age = probe.age, t_pass = sl.t,
      alt = sl.alt, cons = #sl.list, decide_v = ctx.v, retries = cur.attempt, path_ms = cur.ms,
      frame_ms = cur.frameMs, last_resort = lastResort or nil, reasons = reasons(cur), len = probe.len,
      steps = probe.steps and #probe.steps or 0, shift_d = round2(sl.shift), shift_age = round2(sl.shiftAge),
      shift_between = sl.between, div_t = sl.shift and round2(sl.divT) or nil, shift_line = sl.shiftLine})
  end
  -- the driving path's switch (ctx.commit, fearless_vown: the local
  -- solution, the whole window solved within the constraints) runs in this
  -- frame: commit_ms is the frame's commitment in all
  ev.handled[cur.id], ev.retry = nil, nil
  if ev.retries then ev.retries[cur.id] = nil end
  if ev.bg and ev.bg.id == cur.id and ev.bg.e.line == sl.line then ev.bg.rec = rec end
  ev.state, ev.cur, ev.rec = "active", nil, rec
  if ctx.commit then ctx.commit(rec) end
  local commitMs = (os.clock() - t0) * 1000
  send(io, {phase = "start", id = cur.id, win = ctx.seq, side = rec.side, off = rec.off,
    len = probe.len or sl.sB - sl.sF, span = sl.sB - sl.sF, steps = probe.steps and #probe.steps or 0,
    d = ctx.obs.d, a_need = need, shoulder = rec.shoulder, attempt = cur.attempt,
    probe_age = probe.age, cons = #sl.list, t_pass = sl.t, alt = sl.alt, decide_v = ctx.v,
    retries = cur.attempt, margin = fi and fi.margin, path_ms = cur.ms, frame_ms = cur.frameMs,
    commit_ms = commitMs, last_resort = lastResort or nil, reasons = reasons(cur), squeeze = sl.c.squeeze,
    -- (q134c) a solution driven over the movable obstacles: the escalation level it needed and the highest
    -- obstacle top the ground probe measured (nil when the probe does not report one)
    over = sl.c.over or nil, esc_need = sl.escNeed, over_top = sl.c.over and sl.cached and round2(sl.cached.top) or nil,
    shift_d = round2(sl.shift), shift_age = round2(sl.shiftAge), confirm = sl.okAt and round2((ev.clock or 0) - sl.okAt),
    shift_between = sl.between, div_t = sl.shift and round2(sl.divT) or nil, bg_t = sl.shift and round2(bgExpect(ev,
    ctx.dt)) or nil, shift_line = sl.shiftLine})
  return rec
end

-- One frame of a decision. Returns the committed record when a
-- manoeuvre is accepted in this frame, else nil. A rejected obstacle (fail)
-- is decided again quietly once its retry is due while it is the one ahead.
-- While active (ev.rec), a further confirmed obstacle (ctx.obs: the radar
-- skips the listed footprints) is decided the same way with the active
-- constraints (ctx.list) in every solve: they keep their sides, the new one
-- takes the side of the least pass time (0.3.6 8.4 decision 4); the state
-- stays "active" meanwhile (ev.cur holds the decision).
local function step(ev, ctx, io)
  local obs = ctx.obs
  if ev.cur and not (obs and obs.id == ev.cur.id) then
    leave(ev, ctx, io, obs and "nearer" or "lost", false)
  end
  if not ev.cur then
    if not obs then return nil end
    local rt = ev.retry
    local rr = obs.retry and ev.retries and ev.retries[obs.id]
    local cur
    if rr and not ev.handled[obs.id] and not (ev.rec and listed(ev.rec, obs.id)) then
      if ev.clock < rr.at - 1e-9 then return nil end
      cur = {id = obs.id, attempt = rr.attempt, quiet = true, cache = rr.cache or {}, retry = true,
        confirm = rr.quick}
    elseif ev.handled[obs.id] == "rejected" and rt and rt.id == obs.id then
      if ev.clock < rt.at - 1e-9 then return nil end
      cur = {id = obs.id, attempt = rt.attempt, quiet = true, cache = rt.cache or {}}
    elseif ev.handled[obs.id] or (ev.rec and listed(ev.rec, obs.id)) then
      return nil
    else
      cur = {id = obs.id, attempt = 0, cache = {}, retry = obs.retry == true or nil}
      send(io, {phase = "probe", id = obs.id, win = ctx.seq, d = obs.d, lat = obs.lat, cons = ev.rec and #ev.rec.list
        or nil})
    end
    ev.cur, ev.state = cur, ev.rec and "active" or "deciding"
  end
  local cur, probe = ev.cur, obs.probe
  if not cur.cands then
    if not (probe and probe.state == "done") then return nil end
    if not probe.mapped then return leave(ev, ctx, io, "unmapped", true) end
    -- long: beyond the length probe's LONG_MAX, unseen in front or not
    -- measured clearly (fearless/probe) -> the stop plan stays
    if probe.long then return leave(ev, ctx, io, "long", true) end
    -- The cells show nothing at the radar's hit: the map cannot be trusted
    -- around this obstacle (e.g. a shape between the probe heights).
    if probe.own == false then return leave(ev, ctx, io, "unseen", true) end
    cur.probe = probe
    return plan(ev, ctx, io, probe)
  end
  -- (q104) a later picture of the obstacle may come without its cell probe (7.12.: the driver
  -- fell over in the commitment's log at 26 m/s): the one the decision was planned on
  probe = probe or cur.probe or {}
  -- The first candidate in order whose ground probe accepts it, once all
  -- before it are rejected; every result joins the obstacle's cache. Each
  -- one goes through the caller's acceptance (ctx.accept) on its own: a
  -- road candidate refused for its traffic leaves a shoulder candidate its
  -- own traffic check (0.4.3 review: no blanket "road busy" veto). Only a
  -- shoulder squeeze (c.squeeze, its cons vCap: a crawl over the shoulder)
  -- waits while a road candidate is refused for a reason that clears by
  -- itself (M.TRANSIENT_REFUSE): the road's pass a moment later beats it;
  -- the decision retries. (Shoulders come after the road ones, planFinish.)
  -- The refusal stays on the attempt (cur.roadWait): a road candidate still
  -- probing ends this frame, and the refused one is skipped in the next.
  local roadWait = cur.roadWait == true
  for _, cd in ipairs(cur.cands) do
    if not cd.rejected and roadWait and cd.c.shoulder and (cd.c.squeeze or (cd.cons and cd.cons.vCap)) then
      cd.rejected, cur.reason = true, "road_wait"
      why(cur, cd.c, cur.reason)
    end
    if not cd.rejected then
      local res = cd.cached
      if not res then
        res = io.result(cd.key)
        if res and res.state == "probing" then return nil end
        res = res or {state = "done", ok = false, reason = "ground"}
        cd.cached = res
        if not cd.cons.crawl and not cd.c.over then
          remember(cur.cache, {line = cd.line, res = res, kind = probeKind(cd.c, cd.cons),
            front = cd.cons.front, back = cd.cons.back, off = cd.c.off}, ev.clock)
        end
      end
      -- (accepted once after a quick retry: asked again once CONFIRM_T has passed)
      if res.ok and cd.okAt and (ev.clock or 0) < cd.okAt + M.CONFIRM_T - 1e-9 then return nil end
      if res.ok then
        -- false: the caller's acceptance refused it (ctx.accept), try the next
        local rec, refused = commitOrReplan(ev, ctx, io, probe, cd)
        if rec ~= false then return rec end
        cd.rejected, cur.reason = true, refused
        cur.groundInfo, cur.groundWhy = nil, nil
        if not cd.c.shoulder and M.TRANSIENT_REFUSE[refused] then roadWait, cur.roadWait = true, true end
        if not cd.c.shoulder and M.QUICK_REFUSE[refused] then cur.quick = true end
      else
        cd.rejected, cur.reason = true, res.reason or "ground"
        cur.groundInfo, cur.groundWhy = res.at, cur.reason
        if res.hit and (not cur.scanHit or res.hit.s < cur.scanHit.s) then
          cur.scanHit = res.hit
          cur.scanStart = (cd.cons.crawl or cd.c.over) and 0 or M.COMMIT_MARGIN
        end
      end
      why(cur, cd.c, cur.reason)
      if not res.ok and res.reason == "blocked" and ctx.obs.queueSqueeze and not cur.wideRight then
        cancelAll(ev, io)
        cur.cands, cur.wideRight = nil, true
        return nil
      end
    end
  end
  return fail(ev, ctx, io, cur.reason)
end

-- The background probe of a moved line (planFinish): its result joins its
-- obstacle's cache once done.
local function pollBg(ev, io)
  local bg = ev.bg
  if not bg then return end
  local res = io.result(bg.key)
  if res and res.state == "probing" then return end
  if res and res.state == "done" then
    bg.e.res = res
    remember(bg.cache, bg.e, ev.clock)
    -- (its duration: the next between-reuse's expected verdict, bgExpect)
    ev.bgDur, ev.bgFrames = (ev.clock or 0) - (bg.t0 or 0), (ev.frames or 0) - (bg.f0 or 0)
  end
  -- the committed line's own probe refused its ground: marked (and logged)
  -- while that record drives
  -- (a probe dropped meanwhile, no result, proves nothing either way)
  -- (0.4.6 L review: an accepted one lets the pass cross the divider,
  -- rec.bgWait; one dropped or lost keeps it waiting)
  if bg.rec and ev.rec == bg.rec and res and res.state == "done" and res.ok then bg.rec.bgWait = nil end
  if bg.rec and ev.rec == bg.rec and res and res.state == "done" and not res.ok then
    bg.rec.groundBad = true
    send(io, {phase = "ground", id = bg.id, ok = false, reason = res.reason or "ground"})
  end
  io.cancel(bg.key)
  ev.bg = nil
end

function M.step(ev, ctx, io)
  local dt = finite(ctx.dt) and ctx.dt or 0
  ev.clock = (ev.clock or 0) + dt
  ev.frames = (ev.frames or 0) + 1
  pollBg(ev, io)
  local rec = step(ev, ctx, io)
  -- the time the car has stood still while a decision was open (M.holds)
  local obs = ctx.obs
  local open = ev.cur ~= nil or (obs ~= nil and ev.retry ~= nil and ev.retry.id == obs.id)
    or (obs ~= nil and obs.retry == true and ev.retries ~= nil and ev.retries[obs.id] ~= nil)
  ev.open = open
  ev.still = open and finite(ctx.v) and ctx.v < M.HOLD_V and (ev.still or 0) + dt or 0
  return rec
end

-- True while the run should hold still instead of parking for the
-- obstacle ahead (0.3.6 8.4 DECIDE_HOLD): a decision is open for it
-- (deciding, also beside active constraints, or its retry pending) and
-- the car has stood still for less than DECIDE_HOLD seconds. The car then
-- passes from standstill once a retry commits, or parks as before.
function M.holds(ev)
  if not ev then return false end
  return ev.open == true and (ev.still or 0) < M.DECIDE_HOLD
end

-- Gives up an active manoeuvre that cannot be driven (its line no longer fits
-- the window at the commitment): the obstacle counts as rejected. retry
-- (optional, 10.4: a reservation lost before the return point): the record's
-- obstacle is decided again at RETRY_HZ instead (its obs.retry), never
-- rejected for good.
function M.abort(ev, ctx, io, reason, retry)
  local rec = ev.rec
  if not rec then return end
  -- (0.4.6 L review) the record's own background probe still running (a
  -- pass given up "ground_late"): it took at least this long, the next
  -- reuse expects no sooner a verdict (bgExpect), and it is dropped (its
  -- cache is gone: the retry's is new, its first decision probes again)
  local bg = ev.bg
  if bg and bg.rec == rec then
    ev.bgDur = max(ev.bgDur or 0, (ev.clock or 0) - (bg.t0 or 0))
    ev.bgFrames = max(ev.bgFrames or 0, (ev.frames or 0) - (bg.f0 or 0))
    io.cancel(bg.key)
    ev.bg = nil
  end
  if retry then
    retryLater(ev, {id = rec.id, attempt = 0, cache = {}}, reason)
  else
    ev.handled[rec.id] = "rejected"
  end
  send(io, {phase = "reject", id = rec.id, win = ctx.seq, reason = reason, retry = retry or nil})
  ev.state, ev.rec = "idle", nil
end

local function onFootprint(rec, x, y)
  if not (finite(x) and finite(y)) then return false end
  local p = {x = x, y = y}
  local q = {p, p, p, p}
  for _, c in ipairs(rec.list or {{footprint = rec.footprint}}) do
    for _, f in ipairs(c.footprint or {}) do
      if EV.quadGap(f, q) <= M.SKIP_GAP then return true end
    end
  end
  return false
end

-- True for a radar hit {x, y} the tracker must not see while a manoeuvre is
-- active: one on the passed obstacle's footprint. Every other hit counts,
-- also one at the same s that the tracker would join to the passed cluster.
function M.skipsHit(ev, hit)
  local rec = ev.rec
  return rec ~= nil and onFootprint(rec, hit.x, hit.y)
end

-- True for a cluster the radar must not stop for: the obstacle being passed
-- (by id, or any cluster on its footprint: the tracker may re-confirm it
-- under a new id) and obstacles already passed. A cluster hit after the
-- commitment (cl.last > rec.clock, both the radar's clock) got a hit off the
-- footprint (skipsHit drops the rest): another obstacle, never skipped.
function M.skips(ev, cl)
  if ev.handled[cl.id] == "passed" then return true end
  local rec = ev.rec
  if not rec then return false end
  if finite(cl.last) and finite(rec.clock) and cl.last > rec.clock then return false end
  if cl.id == rec.id or listed(rec, cl.id) then return true end
  return onFootprint(rec, cl.x, cl.y)
end

-- Distance beyond the off-road limit in road coordinates (the window): latW, hw = the rear
-- axle's place on the window; the allowed corridor widens by the shoulder the
-- manoeuvre accepted at the car's place (l = its offset there) plus margin.
function M.offRoadOver(latW, hw, l, margin)
  local pR, pL = max(0, l - hw), max(0, -l - hw)
  return max(latW - (hw + pR + margin), (-hw - pL - margin) - latW)
end

function M.offRoad(latW, hw, l, margin)
  return M.offRoadOver(latW, hw, l, margin) > 0
end

-- Per frame while active: the car's rectangle against the footprint and the
-- tracking error on the driving path (for the "done" log).
function M.track(rec, quad, lat)
  for _, c in ipairs(rec.list or {{footprint = rec.footprint}}) do
    for _, f in ipairs(c.footprint or {}) do
      local g = EV.quadGap(quad, f)
      c.minClear, rec.minClear = min(c.minClear or huge, g), min(rec.minClear, g)
    end
  end
  if finite(lat) then rec.maxErr = max(rec.maxErr, abs(lat)) end
end

-- True once the car (pose: cons.passed's) has passed every constraint of
-- the active record (0.3.6 8.4: the evasion is done there; the driving
-- path's return to the line is the window's own).
function M.passedAll(rec, pose)
  for _, c in ipairs(rec.list or {}) do
    if not CN.passed(c, pose) then return false end
  end
  return true
end

-- True when path (the driving path; pr: the rear axle on it, P.project's)
-- lies within the line mode's own bounds at the car (fearless/cons apply's
-- nlo, nhi on the samples) + RETURN_TOL; also for samples without them.
function M.atHome(path, pr)
  local pts = type(path) == "table" and path.pts
  local a = pts and type(pr) == "table" and pts[pr.i]
  if not (a and finite(a.nlo) and finite(a.nhi) and finite(pr.s)) then return true end
  local b = pts[pr.i + 1]
  if not (b and finite(b.nlo) and finite(b.nhi) and finite(b.s)) then b = a end
  local span = b.s - a.s
  local t = span > 1e-9 and min(1, max(0, (pr.s - a.s) / span)) or 0
  local function lerp(x, y) return x + (y - x) * t end
  local dev = lerp(finite(a.dev) and a.dev or 0, finite(b.dev) and b.dev or 0)
  return dev >= lerp(a.nlo, b.nlo) - M.RETURN_TOL and dev <= lerp(a.nhi, b.nhi) + M.RETURN_TOL
end

-- The constraints of the active record (0.3.6 8.4 decision 4): one the car
-- (ctx.pose) has passed (cons.passed) is logged "done", counts as passed
-- and turns returning (its cut gone, its evasion corridor kept up to
-- cons.returnEnd on ctx.path), so the windows of the way back are solved
-- within the corridor the driving path still uses: within the line mode's
-- own bounds the anchor would leave the samples under the car free and
-- the path would kink there (#11). A returning one leaves (logged
-- "returned") once the driving path at the car is back within those
-- bounds (ctx.home, M.atHome). Returns ended, changed: ended once none is
-- left (the record ended, idle or deciding when a decision runs beside
-- it); changed when the list or its shoulder changed.
function M.prune(ev, ctx, io)
  local rec = ev.rec
  if not rec then return false, false end
  local keep, shoulder, changed = {}, false, false
  for _, c in ipairs(rec.list or {}) do
    if not c.returning and CN.passed(c, ctx.pose) then
      ev.handled[c.id] = "passed"
      send(io, {phase = "done", id = c.id, win = ctx.seq, side = c.cand or c.side, off = c.off,
        min_clear = finite(c.minClear) and c.minClear or nil, max_track_err = rec.maxErr, rebuild_ms = rec.rebuildMs})
      c.returning, c.retEnd, changed = true, CN.returnEnd(c, ctx.path, ctx.car), true
      c.tReturn = ctx.t
    end
    if c.returning and (ctx.home or not c.retEnd) then
      send(io, {phase = "returned", id = c.id, win = ctx.seq,
        t_return = finite(ctx.t) and finite(c.tReturn) and ctx.t - c.tReturn or nil})
      changed = true
    else
      keep[#keep + 1] = c
      shoulder = shoulder or (c.shoulder == true and not c.returning)
    end
  end
  if not changed then return false, false end
  rec.list, rec.shoulder = keep, shoulder
  if #keep > 0 then return false, true end
  ev.rec = nil
  ev.state = ev.cur and "deciding" or "idle"
  return true, true
end

-- Ends an active manoeuvre: logged, the obstacle counts as passed.
function M.finish(ev, ctx, io)
  local rec = ev.rec
  if not rec then return end
  ev.handled[rec.id] = "passed"
  send(io, {phase = "done", id = rec.id, win = ctx.seq, side = rec.side, off = rec.off,
    min_clear = rec.minClear < huge and rec.minClear or nil, max_track_err = rec.maxErr})
  ev.state, ev.rec = "idle", nil
end

return M
