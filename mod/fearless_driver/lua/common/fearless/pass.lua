-- fearless/pass: the overtake of a slower car ahead in the own lane as a
-- bounded manoeuvre (docs/v0.4-traffic-plan.md 3.7, 10.4, 10.5; brief
-- docs/briefs/v0.4-task5-brief.md). Pure maths, no game globals: fearless_vown
-- passes fearless/traffic's state T (tracked, projected and classified: tr.x,
-- y, z, vx, vy, speed, len, wid, class, d, t), a path (fearless/path; its
-- samples' s, x, y, z, dev, hw, lf, lb from the route, optional junction =
-- true), a speed profile on it (fearless/speed), ego = {s (rear axle on the
-- path), v, dims = {front, rear, halfWidth}} and the style (fearless/style).
-- The pass is the evader's third obstacle source (beside the radar's and
-- fearless/parked's): the lead's lane closed over [sIn, sEnd] as a synthetic
-- probe, so fearless/evader + fearless/cons plan the line and commit it.
--
--   plan(T, path, prof, ego, style, opts) -> plan | nil, why[, gain info]
--        prof = the own wish profile on path from ego (the driving one
--        without leadStop's stop and the comfort target). The lead: track
--        opts.id, else the nearest "lead" or "stopped" car ahead whose side
--        projection is within (its half-width + ego's) + style.sideGap of the
--        own car (ego.lat: its offset on path, default 0); it keeps its speed along the path (v = (vx, vy) . tangent, at
--        least 0) from its last observation (opts.now - tr.t older). On the
--        own wish track (fearless/guard egoTrack): tIn = the first time the own
--        front reaches the lead's rear - style.minGap, sIn = the own front then
--        (the catch-up point: the line has room to leave the lane before it);
--        tPass = the first time the own rear is style.passGap ahead of the
--        passed cars' foremost front, sEnd = the own rear then. A car ahead in
--        the lead's lane (|d - the lead's d| < laneHalf) whose rear at tPass is
--        less than the own length + 2 passGap beyond that front joins the
--        passed cars (tPass, sEnd again; so does one whose rear, at the
--        time the own rear reaches the return's end sRet, is within the
--        follow gap max(minGap, vEnd style.headway) of the own front there:
--        the return would reach it, or, standing, whose guard leadStop point
--        now falls short of sRet + the own rear: the committed profile would
--        stop behind it before leaving the oncoming lane, 0.4.5 PA; a moving
--        one's stop moves with it, the committed rounds follow it by its
--        motion: fearless_vown VEH.wishProf's prof.lead, 0.4.5 PD. Else the
--        return comes into the gap behind it, plan.gap; class "lead", "stopped" or
--        "parked": a parked car continues a standing queue, never the lead),
--        at most MAX_CARS, MAX_CARS_STILL while every car of the group and
--        the joining one stands (v < TR.STILL_V or class "stopped" or
--        "parked"), MAX_CARS_MOVING while every one moves (v >= TR.SLOW_V,
--        not "stopped" / "parked"; 0.4.7 pass-047 3). A gap return needs
--        dFront >= max(minGap, vR GAP_HEADWAY) and dRear >= max(passGap,
--        vP REAR_T); one finish refuses lets the group grow, and when the
--        group then reaches its bound the skip is that refusal's (why and
--        values, gapRef = 1, queue = the bound), not "queue". ramp = cons
--        rampReach(the wish speed at tPass), sRet = sEnd + ramp (the return's
--        end). opts.rhd: left-hand traffic.
--        why: "lead" (no lead ahead of the own front), "gain" (the wish speed
--        GAIN_T s ahead <= v_L + style.passGain and the lead not standing;
--        a third value {vWish, vL, gap (the lead's rear less the own front),
--        trkD, trkV, trkMin, trkMinD (M.trackInfo, 0.4.8 N3)} for the log,
--        TR.STILL_V or class "stopped"), "horizon" (no tPass within MAX_T, more
--        than the bound (MAX_CARS, _MOVING, _STILL) cars, sRet - ego.s > style.passReach (else
--        trackRange), or on a two-way road the profile stopping before s1
--        or the sight need beyond fearless/reserve needFits (trackRange);
--        a third value {sub ("tpass", "queue", "sret", "tout", "need"),
--        cars, vWish, vL, gap, tPass, need, dRet, bound, nb (the bold
--        sight's need of a "need" skip, reserve boldFits), trkD, trkV, trkMin,
--        trkMinD (M.trackInfo: the wish track, 0.4.8 N3)} for the log;
--        with any car ahead judged for a gap return also gaps, gapId,
--        gapWhy, dFront, dRear (gapInfo)). A gap return whose need fits
--        only by the bold need ("bold" in gaps) is the fallback: the group
--        pass is planned first. (0.4.7 pass-047 6d) So is every fitting gap
--        return: the group grows past it, the group pass over the queue is
--        taken when planned and no known oncoming car meets it (plan.onc),
--        else the first gap return none meets, else the first.
--        "two_way" (a one-way road that turns two-way before sRet),
--        "junction" (mode "oncoming": a sample
--        with junction = true, a main crossing (q114), over [ego.s, sRet]). On a two-way road the
--        sight need's bound is needFits, or in bold mode (0.4.7 pass-047 3,
--        "Rohkea ohitus kaikkialle") reserve boldFits: the bold sight's need
--        within trackRange; plan.needBold then holds it.
--        plan = {id (the lead's track id), ids = {track ids, the lead first},
--        cars = {{id, s (centre s on path at plan.t), v, hl, hw, lat (on path),
--        d (from the route: lat + dev)}}, t = opts.now, s = ego.s, sIn, sEnd,
--        sRet, ramp, tIn, tPass, dPass = sEnd - ego.s, vL, vWish (GAIN_T s
--        ahead), vEnd, gap (0.4.5 PD: the return into the gap behind the next
--        car ahead in the lead's lane, nil without one: {front (its id),
--        dFront (its rear less the own front at the return's end, at least
--        follow), dRear (the own rear less the passed cars' front then),
--        follow, cars (#ids), platoon (with the cars left ahead)}), mode ("oncoming": a two-way road, the pass uses the
--        oncoming lanes - reservation and sight; "lanes": lf >= 2 or one way,
--        a neighbouring own lane, neither), need (two-way: reserve
--        sightNeed with opts.commit over {s0 = sIn, s1 = sEnd + ramp / 2}:
--        (s1 - ego.s) + style.vAssume (tOut - tIn) + style.passMargin, the
--        acceptance's measure before a line exists (the line crosses the
--        divider before sIn: the acceptance's need is at least this), at
--        most trackRange; nil for "lanes"), needSpawn (the same with reserve
--        sightNeedSpawn: the respawned car, 0.4.3 5f), boldMin, boldDiv (reserve
--        boldNeed over the same: the bold sight's hard minimum and the divider's
--        crossing, at opts.stopA; 0.4.5 PC 3), np (reserve needInfo over the
--        same: the need's parts for the log, 0.4.7 pass-047 2; also in the
--        horizon "need" skip's values), needBold (the bold need when only
--        it fits, else nil), gaps (the gap returns judged: gapInfo's list,
--        0.4.7 pass-047 3), onc (6d: the id of a known oncoming car whose
--        front reaches the own at s1 by reserveTail after the own rear, nil
--        without), oncAny (6e: the id of any known oncoming car coming on the
--        path ahead, nil without: a group pass with one is not clean,
--        fearless_vown VEH.passRound), alts (6d: on a group pass, the gap returns it was taken
--        over in the fallback order: fearless_vown's sight hold and a
--        refused acceptance take them), standing (the lead stands: v <
--        TR.STILL_V or class "stopped"; the bold sight's boldSightSlackStill,
--        reserve boldFloor, 0.4.6 B review), dLead (the lead's d), laneHalf (half a
--        lane's width there, >= LANE_MIN), rhd, sideGap, passSideGap (the
--        style's, nil without it)}.
--   probe(path, ego, plan, opts) -> obs
--        the synthetic cell probe of a plan for fearless/evader ctx.obs
--        (fearless/parked's form, its cells builder): over [-hwL, hwR] at sIn
--        (path's hw, dev there). "oncoming": with plan.passSideGap (the
--        style's) the passed cars' bodies occupied from their side nearest
--        the oncoming lanes to the own side's edge, one run, obs.margin =
--        passSideGap (fearless/evader's side margin to them; none at the
--        road's edge); without it the lead's lane from the divider
--        (fearless/lanes; the centre without lane data) to the own side's
--        edge; "lanes": each passed car's side projection (its body; the
--        evader's own MARGIN to it, once) a run (the own direction's other lanes stay free, the
--        evader picks the side) and, when the road has oncoming lanes, those
--        an occupied run too (no reservation is made for them). Every run
--        spans s [sIn, sEnd]. ego = {s, front} (or dims.front). opts = {step
--        (parked.STEP), now}. obs = {id = id(plan.id), track = plan.id, d =
--        sIn - the own front, lat (the lead's), x, y, z (the path at sIn beside
--        it), t = opts.now, retry = true, src = "pass", members = plan.ids,
--        margin (above, nil: evade MARGIN), probe = {state = "done", mapped = true, own = true, long = false,
--        cells, hits = {the lead's lat}, runs = {{lo, hi, sFront, sBack, long =
--        false}}, sFront = sIn, sBack = sEnd, len, age = 0}}.
--   validate(T, path, prof, ego, style, now, opts) -> ok, why, id, margin, rej, tMargin
--        the moving footprints against a candidate (its path and profile, no
--        following bound): every tracked car but "off" ones, "behind" ones in
--        the lead's lane (|d - plan.dLead| < plan.laneHalf: the start lane;
--        all of them without opts.plan; the other behind ones, not passed,
--        at the start (no opts.keep) also stretched over REAR_T s ahead of
--        their prediction: a headway, 0.4.8 fix M2 / Codex fix 2), cars ahead of the passed ones in the
--        start lane (the following bound keeps them after the return) and
--        opts.skip = {[track id] = true}, is swept (fearless/traffic sweep, its
--        prediction from its last observation) against the own box on prof
--        over [0, tRet + style.reserveTail], tRet = the own rear passing
--        opts.sRet (plan.sRet; path.length without either). The passed cars
--        (plan.ids; opts.skipPassed: none) are swept with style.sideGap as the
--        pad and style.guardLat0; on a two-way plan with passSideGap the
--        moving ones as the probe takes them (no guardLat0) with
--        plan.passSideGap as the pad at the start, less KEEP_SLACK under way
--        (opts.keep: a hysteresis), standing ones (TR.STILL_V) with sideGap
--        and guardLat0 under way too; and no sideways growth (they keep their lane; after tRet only
--        while ahead of the own car: one behind follows it), the others with
--        style.guardLat0 (a car standing still without growth), oncoming cars
--        with style.oncomingGap as the pad (0 without it). A conflict ->
--        false, "validate", its id (the earliest; nil when the profile never
--        reaches the return: tRet huge), nil, and rej = {t (s from now: the
--        sweep's meeting time), lat (m: the grown lateral margin about the
--        other car's body there, its box's lat0 + latRate (t + the track's
--        age) + the pad)} for the log (vown's passAccept skip / passStep abort
--        "validate", fearless/watch: vt / vlat; 0.4.7 pass-047 5; nil when
--        tRet is huge). Else true, nil, nil, margin: on a
--        two-way plan the least distance from sRet to an oncoming car's near
--        face at tRet (cars whose near face is ahead of the own front now),
--        huge without one or for "lanes" (choose's marginA), and tMargin:
--        the least of those distances over the closing speed (the own speed
--        at sRet plus the oncoming car's), s, huge likewise (0.4.7 int-047:
--        vown's pass skip log, tm).
--   backTrack(T, path, ego, plan, style, now, opts) -> ok, margin, sRet, info
--        the way back (the plan's (b)): from ego on path (the pass line, the
--        car out of its lane) brake at a = max(the need, the bound's need,
--        BACK_A) (at most opts.stopA, 7) to the lead's speed so that the own
--        front stays at least style.minGap (the need) and the following
--        bound (below) behind its rear (the lead on its prediction:
--        T's track, else the plan's); sRet = the own front when the speeds
--        match (ego's front when already no faster). Then back over cons
--        rampReach(vRet): validate's sweep of that track (opts.skipPassed)
--        until its rear passes s1 = sRet + ramp, + reserveTail, and the
--        return gap: no other car in the start lane (not passed; lead,
--        stopped, behind, parked or crossing ones whose d is on it) within
--        style.minGap of the own body from the match until the ramp is
--        driven (a follower that would be in it), and none ahead of the own
--        front then closer than the following bound's gap (bound below, at
--        the own speed then and the car's along the path). The way back
--        keeps the following bound (fearless/guard leadStop's stopping point
--        as a bumper gap: comfort's boundGap with no slack, at stopA after
--        REACT + obsDelay, the lead braking at leadDecelMax) to the lead
--        from the return on (Codex 0.4.0 #4; on the pass line beside the
--        lead's lane it is no threat): a = at least the braking that leaves
--        boundGap(vL, vL) at the match, more than stopA -> "bound"; the
--        return now (opts.now) holds it from now (not now -> no return now;
--        dipping under on the braking -> at stopA, the bound then only
--        grows). opts.soft (fearless_vown after the divider: a way back
--        under the bound beats none, an oncoming car met out there): the
--        bound's refusal tries the way back without it (the need and
--        BACK_A, back now as before), and a refused way to the match
--        tries the return now under the bound at the own speed now (at a,
--        as before); ok -> margin -huge (choose takes it only when (a) does
--        not count), info.soft = true, info.need, gap.
--        ok -> true, margin (validate's from s1), sRet, info; else
--        false, nil, sRet or nil, info. info = {why ("alongside": the front
--        not minGap behind the lead's rear now | "brake": the need > stopA |
--        "bound": no braking up to stopA keeps the following bound |
--        "validate" | "follower" | "ahead": a car of the start lane ahead
--        of the return the own car cannot stop behind), id, a, aNeed, tRet
--        (the match's time), vRet,
--        s1, caps = {{sRet - front, s1, vRet}} (fearless/speed opts.caps for
--        the rear axle: the speed held behind the lead)}. opts.now: when that
--        way is refused (any need up to stopA, 0.4.8 A; before, only up to
--        BACK_NOW_A), the return starting now is tried (sRet = the own front, its ramp at
--        ego's speed, the braking on the sweep's profile; no caps: the
--        following bound brakes in the lane): ok -> info.now = true.
--        opts.preferNow (fearless_vown, q132b): an accepted way back is replaced by the return now (info.now,
--        info.pref; info.bound: it meets the following bound at the own speed now, else it is soft as above).
--        opts.hard (fearless_vown "none" behind the lead: 0.4.8 A F2): the
--        return now's sweep conflict does not refuse it (info.hard, vid: the
--        car), the return gap's checks do; ok -> margin -huge, soft.
--        Standing or crawling behind a lead no slower, the way back moves at
--        min(BACK_CRAWL, the lead's speed) (0.4.8 A: at v 0 it never did).
--   choose(a, b, style, lock) -> choice, lock, margin
--        the choice after the divider (plan 3.7, 10.5 decision 6): a = {ok
--        (validate), margin}, b = {ok (backTrack), margin}. A lock (a table
--        from an earlier call) is kept: its choice again. a ok with margin >=
--        style.passMargin -> "a", nil (go on, nothing locked). Else (a)
--        counts when ok with margin >= passMargin / 2, (b) when ok; both ->
--        the larger margin (a on a tie), one -> it; the choice is locked
--        (lock = {choice, margin}: no switch through the lead's footprint).
--        Neither -> "none", nil (fearless_vown: noneWay).
--   noneWay(T, path, prof, ego, style, now, opts) -> way, id
--        "none"'s way out (decision 6: an emergency stop only when the
--        guard's checker rates it better than (a)), with the guard's sweep
--        (every tracked car but behind and off ones; a conflict from behind
--        does not count): the emergency stop (fearless/guard curtain at
--        opts.stopA (STOP_A) after GD.REACT) swept until it has stood for
--        style.guardHorizon, the guard's sideways uncertainty -> clear:
--        "stop" (the guard brakes as usual). Else (a), the driving profile
--        prof over style.guardHorizon with the guard's base sideways
--        uncertainty style.guardLat0 (no growth: the nominal 0.3 m pass of a
--        car met is too thin to hold the guard on) -> clear: "a" (a stop out in the oncoming lane only
--        waits for the car met there: no guard braking). Else "guard" (both
--        conflict: the guard's braking at least lowers the impact speed);
--        id: the stop's conflict car ("a"), (a)'s ("guard").
--   drift(plan, T, path, now) -> m, id
--        the most a passed car is ahead of its plan prediction (s + v dt +
--        a dt^2 / 2, dt = now - plan.t, its speed capped at max(v, plan.vL))
--        now (> 0: it accelerated more; a gone one counts 0), and its id.
--   endOn(T, path, prof, ego, plan, style, now, gap) -> sEnd, tPass   (gap: instead of style.passGap)
--        plan's end (the own rear passGap ahead of the group's front, as in
--        plan) for ego driving prof on path: the passed cars from T (on
--        path; the plan's prediction for a gone one). nil when never.
--   id(trackId) -> "pass:" .. trackId; trackOf(id) -> its track id or nil
-- The skip codes "busy", "sight", "oncoming", "validate", "rebuild" of the
-- pass log are fearless_vown's (evader state, reserve, validate, drift).
local M = {}

local P = require("fearless/path")
local GD = require("fearless/guard")
local TR = require("fearless/traffic")
local SP = require("fearless/speed")
local CN = require("fearless/cons")
local LANES = require("fearless/lanes")
local PK = require("fearless/parked")
local RS = require("fearless/reserve")

M.PREFIX = "pass:"
M.MAX_T = 60          -- s: the wish track's horizon (no tPass within it: "horizon")
M.DT = 0.1            -- s: the search step of tIn / tPass (then bisected)
M.BISECT = 20         -- bisections of a found time
M.GAIN_T = 2          -- s: the wish speed this far ahead (plan 3.7)
M.MAX_CARS = 3        -- the most cars one pass takes (a queue) with a car of it creeping (< TR.SLOW_V)
M.MAX_CARS_MOVING = 5 -- ... when every car of it moves (>= TR.SLOW_V, not "stopped" / "parked": a moving
                      -- platoon, 0.4.7 pass-047 3, the customer's "Rohkea ohitus kaikkialle", d2 (a): a platoon
                      -- of 4 at 16-22 m/s, bumper gaps 11-17 m, refused "queue" for 27 s)
M.MAX_CARS_STILL = 8  -- ... when every car of it stands (a standing queue, 0.4.3 C)
-- (0.4.5 PD review) s: a gap return's least time gap from the passed cars' front car (at its speed) to the own
-- rear at the return (dRear, at least passGap). 0.4.7 pass-047 3 (the customer's decision 29.11. "Sinun
-- tasollesi", d2 (a)): 0.8 -> 0.5 s, about one reaction; validate's and backTrack's minGap / passGap and the
-- abort paths (no_exit, validate) stay. With GAP_HEADWAY the gap a return needs is ~19-22 m (27-33 m before).
M.REAR_T = 0.5
-- s: the follow headway of a gap return's front car (gapOf's follow, at least minGap); the style's headway
-- (0.5 s, the comfort target) before 0.4.7 pass-047 3
M.GAP_HEADWAY = 0.3
-- m/s^2: (0.4.7 pass-047 5, 2) the braking a gap return's track brakes into its slot with (the follow target
-- fearless/guard slotV at GAP_HEADWAY: prof.lead.slot), near the customer's ~5 m/s^2 into a ~15 m slot; before,
-- the comfort target's boundGap at leadDecelMax 10 (~47 m at 25 m/s) held the own car beside the passed ones
M.GAP_BRAKE = 5
-- s: the slot's delay beyond the reaction and the observation delay (one round of the guard's)
M.GAP_SLOT_DT = 0.2
-- the slot model (prof.lead.slot, fearless/guard slotV) for style
function M.gapSlot(style)
  style = type(style) == "table" and style or {}
  return {h = M.GAP_HEADWAY, a = M.GAP_BRAKE, minGap = style.minGap or 4,
    t = GD.REACT + (style.obsDelay or 0) + M.GAP_SLOT_DT}
end
M.BACK_A = 4          -- m/s^2: the least braking of the way back (b)
M.BACK_NOW_A = 2.5    -- m/s^2: (before 0.4.8) the need up to which a (b) refused returned now; kept for the tests
M.BACK_CRAWL = 4      -- m/s: the way back's least speed (standing behind the lead out past the divider: 0.4.8 A)
M.STOP_A = 7          -- m/s^2: backTrack's default stopA
M.LANE_MIN = 1        -- m: the least half lane of the start lane test
M.HW_DEFAULT = 3.5    -- m: a sample without a half-width
M.DZ = 3              -- m: a car this far above or below the path is on another level
M.FOLLOW_N = 8        -- backTrack's follower test: samples over the return
M.PRUNE_M = 10        -- m beyond both cars' travel: out of reach
M.KEEP_SLACK = 0.1    -- m: validate's pad to the passed cars under way (opts.keep) below the start's
-- m: the probe's length step (0.4.7 pass-047 1): the passed cars' runs are laid along the road
-- (their route offset d less the path's dev at each step), a quad per step, so a path whose
-- offset from the route changes over [sIn, sEnd] (the full line cutting a bend, a prep line)
-- does not carry the cars' boxes with it
M.PROBE_STEP = 5
                      -- plan.passSideGap (a hysteresis: a start's line passes its check by a few cm)

local abs, min, max, sqrt, cos, sin, huge = math.abs, math.min, math.max, math.sqrt, math.cos, math.sin, math.huge

local function finite(x) return type(x) == "number" and x == x and x > -huge and x < huge end

function M.id(trackId) return M.PREFIX .. tostring(trackId) end

function M.trackOf(id)
  if type(id) ~= "string" or id:sub(1, #M.PREFIX) ~= M.PREFIX then return nil end
  local rest = id:sub(#M.PREFIX + 1)
  return tonumber(rest) or rest
end

local function dimsOf(ego)
  local d = type(ego.dims) == "table" and ego.dims or {}
  return {front = finite(d.front) and d.front or 3.6, rear = finite(d.rear) and d.rear or 1,
    halfWidth = finite(d.halfWidth) and d.halfWidth or 0.95}
end

-- The sample before s (its lanes) and the path's offset from the route at s.
local function sampleAt(path, s)
  local pts = path.pts
  local i = 1
  while i < #pts - 1 and pts[i + 1].s < s do i = i + 1 end
  local a, b = pts[i], pts[i + 1] or pts[i]
  local da, db = finite(a.dev) and a.dev or 0, finite(b.dev) and b.dev or 0
  local len = b.s - a.s
  local t = len > 1e-9 and min(1, max(0, (s - a.s) / len)) or 0
  return a, da + (db - da) * t
end

-- The road at s: half-width, lanes, the path's offset, the divider (from
-- the route, right-positive; nil one way), the mode and half a lane.
local function roadAt(path, s, rhd)
  local q = P.pointAt(path, s)
  local a, dev = sampleAt(path, s)
  local hw = finite(q.hw) and q.hw > 0 and q.hw or M.HW_DEFAULT
  local lf, lb = a.lf, a.lb
  local div = nil
  if not (type(lb) == "number" and lb <= 0) then
    div = LANES.divider(lf, lb, hw, rhd)
    if not div then div = (type(lf) == "number" and lf <= 0) and (rhd and -hw or hw) or 0 end
  end
  local mode = ((type(lf) == "number" and lf >= 2) or not div) and "lanes" or "oncoming"
  local n = (type(lf) == "number" and lf > 0 and type(lb) == "number" and lb >= 0) and lf + lb or 2
  return {q = q, hw = hw, dev = dev, lf = lf, lb = lb, div = div, mode = mode,
    laneHalf = max(M.LANE_MIN, hw / n)}
end

-- A track beside path: {id, s (centre, now), v (along the path), hl, hw,
-- lat, d, tr}, or nil (beyond the path's ends, another level).
local function carOn(path, tr, now, hint)
  if not (finite(tr.x) and finite(tr.y)) then return nil end
  local c = P.project(path, tr.x, tr.y, hint, tr.z)
  if not (c.s > 0 and c.s < path.length) then return nil end
  local p = P.pointAt(path, c.s)
  if finite(tr.z) and finite(p.z) and abs(tr.z - p.z) > M.DZ then return nil end
  local v
  if finite(tr.vx) and finite(tr.vy) then v = tr.vx * c.tx + tr.vy * c.ty else v = (tr.speed or 0) * (tr.cosPsi or 1) end
  local age = (finite(now) and finite(tr.t)) and max(0, now - tr.t) or 0
  local _, dev = sampleAt(path, c.s)
  return {id = tr.id, s = c.s + v * age, v = v, hl = (finite(tr.len) and tr.len or 4.5) / 2,
    hw = (finite(tr.wid) and tr.wid or 1.9) / 2, lat = c.lat, d = c.lat + dev, tr = tr, i = c.i}
end

-- (0.4.8 fix K D2) The way a passed car covers in t s from speed v accelerating at a (>= 0; nil: 0) up to vCap
-- (max(v, the platoon's vL)), then at that speed: a car re-accelerating from a crawl is predicted ahead of a
-- constant speed one, never past the platoon's speed.
local function travel(v, a, vCap, t)
  a = finite(a) and max(0, a) or 0
  local tA = (a > 0 and finite(vCap) and vCap > v) and min(t, (vCap - v) / a) or 0
  return v * t + a * tA * (t - 0.5 * tA)
end

-- A car's measured acceleration, >= 0 (0 when unknown).
local function accelOf(tr)
  local a = type(tr) == "table" and tr.accel
  return finite(a) and max(0, a) or 0
end

-- The first t in [0, tMax] with fn(t) <= 0 (searched every DT, bisected), or nil.
local function firstRoot(fn, tMax)
  if fn(0) <= 0 then return 0 end
  local t = 0
  while t < tMax do
    local tn = min(tMax, t + M.DT)
    if fn(tn) <= 0 then
      local lo, hi = t, tn
      for _ = 1, M.BISECT do
        local mid = (lo + hi) / 2
        if fn(mid) <= 0 then hi = mid else lo = mid end
      end
      return hi
    end
    t = tn
  end
  return nil
end

local LEADS = {lead = true, stopped = true}
-- the cars that continue a pass group behind the lead (a parked one at a
-- standing queue's end too; it is never the lead, 0.4.3 C)
local GROUP = {lead = true, stopped = true, parked = true}
-- the cars of the start lane the way back's return gap looks at (behind:
-- a follower; parked and crossing ones on it: obstacles the return meets)
local START_LANE = {lead = true, stopped = true, behind = true, parked = true, crossing = true}

-- The plan ---------------------------------------------------------------------------------------

local function findLead(T, path, ego, dims, style, opts)
  local side = style.sideGap or 0.5
  local egoFront = ego.s + dims.front
  local lat0 = finite(ego.lat) and ego.lat or 0
  if opts.id ~= nil then
    local tr = T.tracks[opts.id]
    local c = tr and not tr.velBad and not tr.vUnk and carOn(path, tr, opts.now) or nil
    if c and c.s - c.hl > egoFront then return c end
    return nil
  end
  local best = nil
  for _, tr in pairs(T.tracks) do
    -- (no lead from a rejected velocity, fearless/traffic tr.velBad: 0.4.3 5e case E)
    -- (nor from a new track's unknown speed, tr.vUnk: 0.4.8 fix B F4)
    if LEADS[tr.class] and not tr.velBad and not tr.vUnk then
      local c = carOn(path, tr, opts.now)
      if c and c.s - c.hl > egoFront and abs(c.lat - lat0) < c.hw + dims.halfWidth + side
        and (not best or c.s < best.s) then
        best = c
      end
    end
  end
  return best
end

-- Whether the passing side beside the lead (track tr) fits the own car on a
-- road without lane counts (0.4.3 5f; fearless_vown VEH.passFits and
-- fearless/watch): from the lead's inner side (its measured d and width on
-- the traffic centre, the oncoming side rhd-aware) to the road's edge on
-- that side (the narrower half-width of the car's place, hwCar, and the
-- lead's) at least the car's width (halfWidth) + the pass's side gap
-- (style.passSideGap, else sideGap) + the line's tracking allowance (line
-- TRACK_FLOOR) on the cut side + M.edge() on the edge side: the evader's pass
-- line keeps exactly these (fearless/cons: the cut passSideGap + halfWidth +
-- track, the passing side's edge obs.edge = M.edge(); 0.4.6 E), so a fit is a
-- line and no "empty" is found only after the probes.
-- Returns fit, {hw, room, need} (0.01 m) for the "fit" skip.
local function n2(x) return finite(x) and math.floor(x * 100 + 0.5) / 100 or nil end

-- The pass line's edge margin on its passing side, from the car's side to the
-- road's edge: the tracking allowance (line TRACK_FLOOR) + NARROW_EDGE_MARGIN
-- in place of EDGE_MARGIN (0.35 m for 0.4; 0.4.6 E). Every edge keeps the
-- tracking allowance (Codex review B of 0.4.6: NARROW_EDGE_MARGIN alone left
-- 0.15 m, a 0.20 m outward tracking error put the side past the edge, beyond
-- the ground the line's probe looked at).
-- (0.4.18 log 20261206_005702 ge_t 362.7) With the passing speed v (m/s) the
-- margin grows by EDGE_PER_MS m per m/s above EDGE_V0, at most EDGE_V_ADD m:
-- a pass line at 0.35 m from the edge at 36 m/s left no room for the car's
-- sway (fishtail, a wheel over the edge, airborne). The speed counts in
-- EDGE_V_STEP m/s steps (rounded down): the plan's speed moves with every
-- round, and a bound that moved with it would void the probes' reuse
-- (fearless/evader shifted) and the line's stability. Without v (the fit's
-- test, the shoulder gate: the speed is not known there) and below
-- EDGE_V0 + EDGE_V_STEP it is the plain margin; the pass line's probe (M.probe obs.edge)
-- does NOT pass the plan's speed yet: with it the held-verdict test "ground_late"
-- (test_vown_pass 3478) loses its second crossing (HANDOFF 75c, open).
M.EDGE_V0, M.EDGE_PER_MS, M.EDGE_V_ADD, M.EDGE_V_STEP = 20, 0.02, 0.4, 5
function M.edge(v)
  local LN = require("fearless/line")
  local e = LN.NARROW_EDGE_MARGIN + LN.TRACK_FLOOR
  if finite(v) and v >= M.EDGE_V0 + M.EDGE_V_STEP then
    local vq = M.EDGE_V0 + math.floor((v - M.EDGE_V0) / M.EDGE_V_STEP) * M.EDGE_V_STEP
    e = e + min(M.EDGE_V_ADD, M.EDGE_PER_MS * (vq - M.EDGE_V0))
  end
  return e
end

-- 0.4.7 pass-047 5 S, the shoulder (the customer's clean passes reached the
-- body 0.16 m beyond the paved edge; the decided cap): the pass line's body
-- may be up to SHOULDER m beyond the paved edge on its passing side, the
-- tracking allowance included (M.shoulderEdge, fearless/cons c.edge < 0),
-- where the edge map surveyed that side flat beyond it (fearless/cons shoulderGround)
-- and no oncoming car is within the meeting reach (M.shoulderFree); the
-- solved line beyond the lane mode's bounds is ground-probed as before
-- (fearless/evader: a ditch, step or no ground refuses it). The own side's
-- return keeps its bounds.
M.SHOULDER = 0.5

function M.shoulderEdge()
  local LN = require("fearless/line")
  return LN.TRACK_FLOOR - M.SHOULDER
end

-- True when no oncoming car (track class "oncoming") is on path within the
-- meeting reach ahead of ego.s: with plan, the own travel to its return's
-- end (sRet) + the car's travel over the plan's time out (tPass + the ramp
-- at vEnd) + PRUNE_M; without one, style.passReach or trackRange (the fit
-- before the plan). (0.4.7 pass-047 6, Codex M3) A known oncoming car
-- beyond the path's end counts at the path's length plus its straight
-- distance from the end (at its speed: 215 m away with the line ending at
-- 200 m was out of reach and reached the pass area); one behind the path's
-- start or on another level is out of reach.
function M.shoulderFree(T, path, ego, plan, now, style)
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table"
    or not finite(ego.s) then
    return false
  end
  local reachOwn, tOut = style.passReach or style.trackRange or 400, nil
  if type(plan) == "table" and finite(plan.sRet) and finite(plan.tPass) then
    reachOwn = plan.sRet - ego.s
    tOut = plan.tPass + (plan.ramp or 0) / max(plan.vEnd or 0, 1)
  end
  for _, tr in pairs(T.tracks) do
    if tr.class == "oncoming" then
      local c = carOn(path, tr, now)
      if not c and finite(tr.x) and finite(tr.y) and finite(path.length) and path.length > 0 then
        local q = P.project(path, tr.x, tr.y, nil, tr.z)
        local e = P.pointAt(path, path.length)
        if q.s >= path.length - 1e-6 and not (finite(tr.z) and finite(e.z) and abs(tr.z - e.z) > M.DZ) then
          local sp = finite(tr.vx) and finite(tr.vy) and sqrt(tr.vx * tr.vx + tr.vy * tr.vy) or abs(tr.speed or 0)
          local age = (finite(now) and finite(tr.t)) and max(0, now - tr.t) or 0
          local dEnd = sqrt((tr.x - e.x) ^ 2 + (tr.y - e.y) ^ 2)
          c = {s = path.length + max(0, dEnd - sp * age), v = sp, hl = (finite(tr.len) and tr.len or 4.5) / 2}
        end
      end
      if c then
        local reach = reachOwn + (tOut and abs(c.v) * tOut or 0) + M.PRUNE_M + c.hl
        if c.s - ego.s > -c.hl and c.s - ego.s <= reach then return false, tr.id end
      end
    end
  end
  return true
end

-- shoulder (0.4.7 S): the passing side's edge margin is M.shoulderEdge()
-- in place of M.edge() (the caller's gates: fearless_vown passShoulder);
-- info.shoulder true when the room fits only with it.
function M.fits(tr, hwCar, halfWidth, style, rhd, shoulder)
  style = type(style) == "table" and style or {}
  local pr = type(tr) == "table" and tr.pr or nil
  local hw = finite(hwCar) and hwCar or nil
  if pr and finite(pr.hw) and pr.hw > 0 then hw = hw and min(hw, pr.hw) or pr.hw end
  local gap = finite(style.passSideGap) and style.passSideGap or style.sideGap or 0.5
  local LN = require("fearless/line")
  local needRoad = 2 * halfWidth + gap + LN.TRACK_FLOOR + M.edge()
  local need = shoulder == true and needRoad - M.edge() + M.shoulderEdge() or needRoad
  if not (hw and pr and finite(pr.d)) then return false, {hw = n2(hw), need = n2(need)} end
  local side = rhd == true and 1 or -1
  local room = hw - side * pr.d - (tr.wid or TR.DEFAULT_WID) / 2
  return room >= need, {hw = n2(hw), room = n2(room), need = n2(need),
    shoulder = (room >= need and room < needRoad) or nil}
end

-- (0.4.8 N3) the wish track's facts for a skip's log, into f: trkD (m) and trkV (m/s) its reach from s0 and speed
-- at MAX_T, trkMin (m/s) its least speed and trkMinD (m from s0) where, sampled every TRACK_LOG_DT s (a track
-- standing at the window's end, or crawling through the bends, gives no tPass: the "horizon" / "gain" cause)
M.TRACK_LOG_DT = 0.5
function M.trackInfo(f, info, s0)
  if type(info) ~= "table" or type(info.sOf) ~= "function" or type(info.vOf) ~= "function" then return f end
  local vMin, dMin = huge, 0
  for t = 0, M.MAX_T, M.TRACK_LOG_DT do
    local v = info.vOf(t)
    if v < vMin then vMin, dMin = v, info.sOf(t) - s0 end
  end
  f.trkD, f.trkV, f.trkMin, f.trkMinD = info.sOf(M.MAX_T) - s0, info.vOf(M.MAX_T), vMin, dMin
  return f
end

function M.plan(T, path, prof, ego, style, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(path.pts) ~= "table"
    or type(prof) ~= "table" or type(ego) ~= "table" or not finite(ego.s) then
    return nil, "lead"
  end
  local dims = dimsOf(ego)
  local rhd = opts.rhd == true
  local lead = findLead(T, path, ego, dims, style, opts)
  if not lead then return nil, "lead" end
  lead.v = max(0, lead.v)
  local _, info = GD.egoTrack(path, prof, ego.s, ego.v, dims, M.MAX_T)
  local sOf, tOf = info.sOf, info.tOf
  local vWish = SP.at(path, prof, sOf(M.GAIN_T))
  local standing = lead.v < TR.STILL_V or lead.tr.class == "stopped"
  local gap = lead.s - lead.hl - (ego.s + dims.front)
  if not standing and vWish <= lead.v + (style.passGain or 2) then
    return nil, "gain", M.trackInfo({vWish = vWish, vL = lead.v, gap = gap}, info, ego.s)
  end
  local road = roadAt(path, lead.s, rhd)
  -- (q124c) a pass on the near side over the shoulder: no oncoming lane, no sight, a lanes-like plan
  if opts.near == true and road.mode == "oncoming" then road.mode = "near" end
  local minGap, passGap = style.minGap or 4, style.passGap or 5
  local ownLen = dims.front + dims.rear
  -- the cars ahead in the lead's lane, nearest first
  local others = {}
  for id, tr in pairs(T.tracks) do
    if id ~= lead.id and GROUP[tr.class] and not tr.vUnk then
      local c = carOn(path, tr, opts.now)
      if c and c.s > lead.s and abs(c.d - lead.d) < road.laneHalf then
        c.v = max(0, c.v)
        others[#others + 1] = c
      end
    end
  end
  table.sort(others, function(a, b) return a.s < b.s end)
  local group, nextIdx = {lead}, 1
  local function still(c) return c.v < TR.STILL_V or c.tr.class == "stopped" or c.tr.class == "parked" end
  -- (a car that moves: at least TR.SLOW_V and not "stopped" / "parked", 0.4.7 pass-047 3)
  local function moving(c) return c.v >= TR.SLOW_V and c.tr.class ~= "stopped" and c.tr.class ~= "parked" end
  -- the bound on the group: MAX_CARS_STILL while it and the joining car all stand, MAX_CARS_MOVING while they
  -- all move, else MAX_CARS
  local function bound(nx)
    local allStill, allMoving = still(nx), moving(nx)
    for _, c in ipairs(group) do
      allStill, allMoving = allStill and still(c), allMoving and moving(c)
    end
    return allStill and M.MAX_CARS_STILL or allMoving and M.MAX_CARS_MOVING or M.MAX_CARS
  end
  local function frontAt(t)
    local f = -huge
    for _, c in ipairs(group) do f = max(f, c.s + travel(c.v, accelOf(c.tr), max(c.v, lead.v), t) + c.hl) end
    return f
  end
  local tPass
  -- a horizon skip's values for the log (sub: the branch)
  local gaps
  local function horizon(sub, more)
    local f = M.trackInfo({sub = sub, cars = #group, vWish = vWish, vL = lead.v, gap = gap, tPass = tPass}, info, ego.s)
    for key, x in pairs(more or {}) do f[key] = x end
    M.gapInfo(f, gaps)
    return nil, "horizon", f
  end
  -- (0.4.5 PA) a car the own front would reach before the return's end:
  -- its rear at that time (the own rear at sRet) within the follow gap at
  -- the return's speed (minGap, headway) of the own front there. (0.4.5 PD)
  -- else the return comes into the gap behind it: gapOf's {front, dFront
  -- (its rear less the own front then), dRear (the own rear less the
  -- group's front then)}; nil when the return's time is not known
  local function gapOf(nx)
    -- (a standing car's stopping point is its place: the committed rounds'
    -- profile stops behind it, fearless/guard leadStop, so one short of the
    -- return's end is reached)
    local vNow = max(ego.v or 0, 0)
    local stopNow = nx.s - nx.hl + nx.v * nx.v / (2 * (style.leadDecelMax or 10)) - minGap - dims.front
      - vNow * (GD.REACT + (style.obsDelay or 0))
    local sOfG, tOfG, vOfG, profG, tP = sOf, tOf, nil, prof, tPass
    if not still(nx) then
      -- a moving one's stop moves with it: the own track follows it (the
      -- committed rounds' model, fearless_vown VEH.wishProf's prof.lead)
      -- (and its follow target: the slot's, fearless/guard slotV, 0.4.7 pass-047 5)
      profG = setmetatable({lead = {s = stopNow, v = nx.v, a = opts.stopA, r = nx.s - nx.hl, ca = opts.stopA,
        style = style, aL = finite(nx.tr.accel) and max(0, -nx.tr.accel) or 0, D = style.leadDecelMax,
        slot = M.gapSlot(style)}},
        {__index = prof})
      local _, gi = GD.egoTrack(path, profG, ego.s, ego.v, dims, M.MAX_T)
      sOfG, tOfG, vOfG = gi.sOf, gi.tOf, gi.vOf
      tP = firstRoot(function(t) return frontAt(t) + passGap - (sOfG(t) - dims.rear) end, M.MAX_T)
      if not tP then return false, nil, "tpass" end
    end
    local sE = sOfG(tP) - dims.rear
    local vE = vOfG and vOfG(tP) or SP.at(path, prof, sOfG(tP))
    local sR = sE + CN.rampReach(vE)
    local tR = tOfG(sR + dims.rear)
    if still(nx) and stopNow < sR + dims.rear then return false, nil, "still" end
    -- (0.4.7 pass-047 6, Codex M2) a return point the own track never
    -- reaches (its model stopped short) is no room: the planner tries the
    -- group pass (a 1-car plan without a return slot was taken as "free")
    if tR == huge then return false, nil, "tout" end
    -- the follow gap at the return's speed
    local vR = vOfG and vOfG(tR) or vE
    local follow = max(minGap, vR * M.GAP_HEADWAY)
    -- (M2) the gap's front car where the return time's model has it: braking
    -- at its seen rate (fearless/guard's lead.aL, LEAD_BRAKE_A) to its stop
    local aN = finite(nx.tr.accel) and max(0, -nx.tr.accel) or 0
    local xN = nx.v * tR
    if aN >= GD.LEAD_BRAKE_A then
      local tS = nx.v / aN
      xN = tR >= tS and nx.v * nx.v / (2 * aN) or nx.v * tR - 0.5 * aN * tR * tR
    end
    local dFront = (nx.s + xN - nx.hl) - (sR + ownLen)
    if dFront < follow then return false, nil, "dFront", {dFront = dFront, follow = follow} end
    -- (a standing one: no gap return, its stop is a wall as before)
    if still(nx) then return true, nil, "free" end
    -- (0.4.5 PD review) and the passed cars' rear gap then: the group's front
    -- car REAR_T s at its speed (at least passGap) behind the own rear, so
    -- it still stops behind the own car braking for the gap's front car
    local dRear, vP = sR - frontAt(tR), 0
    for _, c in ipairs(group) do
      if c.s + c.v * tR + c.hl >= sR - dRear - 1e-6 then vP = max(vP, c.v) end
    end
    local rearNeed = max(passGap, vP * M.REAR_T)
    if dRear < rearNeed then
      return false, nil, "dRear", {dFront = dFront, follow = follow, dRear = dRear, rear = rearNeed}
    end
    return true, {front = nx.id, dFront = dFront, dRear = dRear, follow = follow, tPass = tP,
      sOf = sOfG, tOf = tOfG, vOf = vOfG, prof = profG}, "fits", {dFront = dFront, follow = follow, dRear = dRear,
      rear = rearNeed}
  end
  local gapAt = nil
  -- (0.4.7 pass-047 3) the log of every car ahead judged for a gap return: {id, why ("room": the bumper gap at
  -- tPass under the own length + 2 passGap; "tpass", "still", "dFront", "dRear", "fits", "free": no return
  -- gap needed; "sret" / "need" / "tout" / "junction": a fitting gap's plan refused by finish; "bold": it fits
  -- only by the bold need, the fallback), dF (dFront), fl (its follow), dR (dRear), rr (its need), gap (the
  -- bumper gap at tPass)}; gapId / gapWhy the last one's
  gaps = {}
  local function gapLog(nx, why, g, room)
    g = type(g) == "table" and g or {}
    gaps[#gaps + 1] = {id = nx.id, why = why, dF = n2(g.dFront), fl = n2(g.follow), dR = n2(g.dRear),
      rr = n2(g.rear), gap = n2(room)}
  end
  -- (0.4.7 pass-047 6d) the id of a known oncoming car (class "oncoming", on the path, coming) whose front at its
  -- speed reaches the own front at s1 (the return's middle) within style.reserveTail after tOut, the own rear's
  -- time there (fearless/reserve check's frozen tail), else nil: only the choice between the group pass and a
  -- gap return reads it (the acceptance checks every car on the real line)
  local function oncMeets(s1, tOut)
    local t1 = tOut + (style.reserveTail or 2)
    for id, tr in pairs(T.tracks) do
      if tr.class == "oncoming" then
        local c = carOn(path, tr, opts.now)
        if c and c.v < 0 and c.s > ego.s and c.s - c.hl + c.v * t1 < s1 + dims.front then return id end
      end
    end
    return nil
  end
  -- (0.4.7 pass-047 6e, Codex X-C1) the id of any known oncoming car (class "oncoming", on the path, coming,
  -- ahead), else nil: oncMeets' model let a group pass by a car the acceptance's validate then refused it for (two
  -- cars at 11 m/s 31 m apart, 901 from 500 m: the gap return started a second late and was hit), so a group
  -- pass's line is clean only without one (fearless_vown VEH.passRound takes a clean gap return first)
  local function oncAnyId()
    for id, tr in pairs(T.tracks) do
      if tr.class == "oncoming" then
        local c = carOn(path, tr, opts.now)
        if c and c.v < 0 and c.s > ego.s then return id end
      end
    end
    return nil
  end
  -- the plan from the group (and the gap return, gapAt) on: the plan, or nil, why and the horizon's values
  local function finish(gapAt)
    -- (the cars ahead in the lead's lane the pass leaves ahead: the platoon's
    -- rest; the own track from here on the gap's, following its front car)
    local tPass, sOf, tOf, prof, vOfT = tPass, sOf, tOf, prof, nil
    if gapAt then
      gapAt.cars, gapAt.platoon = #group, #group + #others - nextIdx + 1
      tPass, sOf, tOf, vOfT, prof = gapAt.tPass, gapAt.sOf, gapAt.tOf, gapAt.vOf, gapAt.prof
      gapAt.tPass, gapAt.sOf, gapAt.tOf, gapAt.vOf, gapAt.prof = nil, nil, nil, nil, nil
    end
    local tIn = firstRoot(function(t) return (lead.s + lead.v * t - lead.hl - minGap) - (sOf(t) + dims.front) end,
      tPass) or tPass
    local sIn = sOf(tIn) + dims.front
    local sEnd = sOf(tPass) - dims.rear
    local vEnd = vOfT and vOfT(tPass) or SP.at(path, prof, sOf(tPass))
    local ramp = CN.rampReach(vEnd)
    local sRet = sEnd + ramp
    -- the planning's reach for the return (style.passReach, within the tracking's)
    local range = style.passReach or style.trackRange or 400
    if sRet - ego.s > range then return horizon("sret", {dRet = sRet - ego.s, bound = range}) end
    local need, needSpawn, boldMin, boldDiv, np, needBold, onc, oncAny = nil, nil, nil, nil, nil, nil, nil, nil
    if road.mode == "oncoming" then
      -- the sight the acceptance will ask (fearless/reserve sightNeed from the
      -- commitment, bounded by needFits as fearless_vown passSightOk): the
      -- oncoming lane's stretch estimated from sIn (the line leaves the lane
      -- before it, so the acceptance's need is at least this) to s1, half way
      -- through the return; a stricter gate here in another unit would refuse
      -- passes the acceptance judges on the real line and sight
      local s1 = sEnd + ramp / 2
      if tOf(s1 + dims.rear) == huge then return horizon("tout") end
      onc = oncMeets(s1, tOf(s1 + dims.rear))
      oncAny = oncAnyId()
      need = RS.sightNeed({s0 = sIn, s1 = s1, path = path}, ego, prof, style, {commit = true})
      -- (and the respawned car's, 0.4.3 5f: fearless_vown's hold before the probe trusts the tracking)
      needSpawn = RS.sightNeedSpawn({s0 = sIn, s1 = s1, path = path}, ego, prof, style, {commit = true})
      -- (the bold sight's, 0.4.5 PC 3: fearless_vown's hold before the probe and fearless/watch)
      boldMin, boldDiv = RS.boldNeed({s0 = sIn, s1 = s1, path = path}, ego, prof, style, {stopA = opts.stopA})
      -- (the need's parts for the log, 0.4.7 pass-047 2: reserve needInfo)
      np = RS.needInfo({s0 = sIn, s1 = s1, path = path}, ego, prof, {commit = true})
      local k = type(opts.explore) == "table" and opts.explore.k or nil
      if not RS.needFits(need * (k or 1), style) then
        -- (0.4.7 pass-047 3: the bold sight's need within the reach plans it: fearless_vown's hold and
        -- acceptance judge the sight, RS.check and validate every tracked car)
        local bOk, nb = RS.boldFits(needSpawn, boldMin, boldDiv, style, standing, k)
        if not bOk then
          return horizon("need", {need = need, bound = style.trackRange or RS.TRACK_RANGE, np = np, nb = nb})
        end
        needBold = nb
      end
    end
    -- (q114) only a main crossing is marked (window markCrossings); the own direction's lanes pass over any
    for _, p in ipairs(road.mode == "oncoming" and path.pts or {}) do
      if p.s > sRet then break end
      if p.s >= ego.s and p.junction == true then return nil, "junction", {jleg = p.jleg, jown = p.jown} end
    end
    -- a one-way road's pass is back before the road turns two-way: the corridor knows no divider there
    for _, p in ipairs(road.div == nil and path.pts or {}) do
      if p.s > sRet then break end
      if p.s >= ego.s and type(p.lb) == "number" and p.lb >= 1 then return nil, "two_way" end
    end
    local ids, cars = {}, {}
    for k, c in ipairs(group) do
      ids[k] = c.id
      -- a: its acceleration now (>= 0), for the predictions up to the platoon's vL (0.4.8 fix K D2)
      cars[k] = {id = c.id, s = c.s, v = c.v, hl = c.hl, hw = c.hw, lat = c.lat, d = c.d, a = accelOf(c.tr)}
    end
    return {id = lead.id, ids = ids, cars = cars, t = opts.now, s = ego.s, sIn = sIn, sEnd = sEnd, sRet = sRet,
      ramp = ramp, tIn = tIn, tPass = tPass, dPass = sEnd - ego.s, vL = lead.v, vWish = vWish, vEnd = vEnd,
      gap = gapAt, mode = road.mode, need = need, needSpawn = needSpawn, boldMin = boldMin, boldDiv = boldDiv,
      np = np, needBold = needBold, onc = onc, oncAny = oncAny, standing = standing, dLead = lead.d,
      explore = opts.explore,
      laneHalf = road.laneHalf, rhd = rhd,
      sideGap = style.sideGap or 0.5, passSideGap = finite(style.passSideGap) and style.passSideGap >= 0
        and style.passSideGap or nil}
  end
  -- (0.4.7 pass-047 3) the last fitting gap return finish refused: its why and values
  local refused = nil
  -- (0.4.7 pass-047 3) a gap return whose sight need fits only by the bold need (plan.needBold): the group pass
  -- is tried first (the gap return's own track follows the gap's front car, so it can stay out longer than the
  -- group pass: test_vown_pass "two cars 28 m apart at 11 m/s", need 700 vs the group's 397), this the fallback
  local boldGap = nil
  -- (0.4.7 pass-047 6d, the senior's decision) the group pass comes first: a gap return that fits (and not only by
  -- the bold need) is kept in alts (the group then 1, 2, ... cars) and the group grows past it as when it did not
  -- fit; the group pass over the queue is taken when it is planned and no known oncoming car meets it (pl.onc),
  -- the gap return (the first one, as 0.4.6 took it) is the fallback (the sight, an oncoming car, the reach, a
  -- too long queue; fearless_vown also after a refused acceptance). A 7.5 m gap return
  -- vanished when its front car braked (test_vown_pass C1 sweep) where 0.4.6 passed the pair as a group.
  local alts = {}
  -- the fallbacks in their order: the gap returns no oncoming car meets, then the others, each the first one
  -- (0.4.6's: over the fewest cars) first
  local function altList()
    local out = {}
    for k = 1, #alts do
      if not alts[k].onc then out[#out + 1] = alts[k] end
    end
    for k = 1, #alts do
      if alts[k].onc then out[#out + 1] = alts[k] end
    end
    return out
  end
  local function alt() return altList()[1] end
  local function done(pl)
    pl.gaps = gaps
    -- (a group pass's fallbacks for fearless_vown's sight hold and a refused acceptance: VEH.passRound)
    if not pl.gap and #alts > 0 then
      pl.alts = altList()
      for _, a in ipairs(pl.alts) do a.gaps = gaps end
    end
    return pl
  end
  while true do
    tPass = firstRoot(function(t) return frontAt(t) + passGap - (sOf(t) - dims.rear) end, M.MAX_T)
    if not tPass then
      if alt() then return done(alt()) end
      return horizon("tpass", {bound = M.MAX_T})
    end
    local nx = others[nextIdx]
    local fits = true
    if nx then
      local room = (nx.s + nx.v * tPass - nx.hl) - frontAt(tPass)
      fits = room >= ownLen + 2 * passGap
      if fits then
        local gWhy, gInfo
        fits, gapAt, gWhy, gInfo = gapOf(nx)
        gapLog(nx, gWhy, gInfo, room)
      else
        gapLog(nx, "room", nil, room)
      end
    end
    -- (0.4.5 PD review) a gap return refused by any later check (the
    -- horizon, the sight's need, a junction) does not end the group: the
    -- next car joins, the group pass planned and checked as before
    if fits and gapAt then
      local pl, why, info = finish(gapAt)
      if pl and not pl.needBold then
        alts[#alts + 1] = pl
      elseif pl then
        boldGap = boldGap or pl
        gaps[#gaps].why = "bold"
      else
        -- (logged with its own reason, not as the queue's, 0.4.7 pass-047 3)
        local sub = type(info) == "table" and info.sub or why
        gaps[#gaps].why = sub
        refused = {why = why, info = info, sub = sub}
      end
      fits, gapAt = false, nil
    end
    if fits then break end
    local nMax = bound(nx)
    if #group >= nMax then
      if alt() then return done(alt()) end
      if boldGap then return done(boldGap) end
      if refused then
        -- the refusal of the gap return ends it: its reason (the group's bound beside it)
        local f = type(refused.info) == "table" and refused.info or {}
        f.gapRef, f.queue = 1, nMax
        M.gapInfo(f, gaps)
        return nil, refused.why, f
      end
      return horizon("queue", {bound = nMax})
    end
    group[#group + 1] = nx
    nextIdx = nextIdx + 1
  end
  local pl, why, info = finish(gapAt)
  if pl and not (pl.onc and alt()) then return done(pl) end
  if alt() then return done(alt()) end
  if pl then return done(pl) end
  if boldGap then return done(boldGap) end
  if type(info) == "table" then M.gapInfo(info, gaps) end
  return pl, why, info
end

-- (0.4.7 pass-047 3) A plan skip's values f get the gap returns' log (plan's gaps list: per car ahead judged,
-- its id, why and gaps in m) and the last one's id and why, flat: gapId, gapWhy, dFront, dRear. f is returned.
function M.gapInfo(f, gaps)
  if type(f) ~= "table" or type(gaps) ~= "table" or #gaps == 0 then return f end
  local g = gaps[#gaps]
  f.gaps, f.gapId, f.gapWhy, f.dFront, f.dRear = gaps, g.id, g.why, g.dF, g.dR
  return f
end

-- The probe --------------------------------------------------------------------------------------

-- (0.4.5 PD review) Whether track tr's body stays within the return lane on
-- path (plan's: its lead's lane, plan.cars[1].d and plan.laneHalf, and the
-- divider's side of it, rhd-aware): its edge towards the passing side
-- short of the lane's edge there, so the pass line's swept band beside the
-- lane never reaches it. false beyond the path or with no plan's lane.
function M.inLane(plan, path, tr, now)
  local c = type(tr) == "table" and type(plan) == "table" and type(plan.cars) == "table" and plan.cars[1]
    and carOn(path, tr, now) or nil
  local leadD, half = c and plan.cars[1].d, plan and plan.laneHalf
  if not (c and finite(leadD) and finite(half)) then return false end
  local side = plan.rhd == true and 1 or -1
  local bound = side * leadD + half
  local div = roadAt(path, c.s, plan.rhd == true).div
  if finite(div) then bound = min(bound, side * div) end
  return side * c.d + c.hw <= bound
end

-- (0.4.8 fix D, M1) Whether track tr's body lies entirely on the passing side of the divider (the lane the own
-- car leaves on its way back; one way: beyond the lead's lane), rhd-aware: a car reaching over the divider into
-- the return's lane is not. false beyond the path or with no plan's lane.
function M.offLane(plan, path, tr, now)
  local c = type(tr) == "table" and type(plan) == "table" and type(plan.cars) == "table" and plan.cars[1]
    and carOn(path, tr, now) or nil
  local leadD, half = c and plan.cars[1].d, plan and plan.laneHalf
  if not (c and finite(leadD) and finite(half)) then return false end
  local side = plan.rhd == true and 1 or -1
  local div = roadAt(path, c.s, plan.rhd == true).div
  local bound = finite(div) and side * div or side * leadD + half
  return side * c.d - c.hw >= bound
end

function M.probe(path, ego, plan, opts)
  opts = type(opts) == "table" and opts or {}
  if type(path) ~= "table" or type(ego) ~= "table" or type(plan) ~= "table" or not finite(plan.sIn) then
    return nil
  end
  local step = finite(opts.step) and opts.step > 0.01 and opts.step or PK.STEP
  local front = finite(ego.front) and ego.front or dimsOf(ego).front
  local sIn, sEnd = plan.sIn, plan.sEnd
  local road = roadAt(path, sIn, plan.rhd)
  local rhd = plan.rhd == true
  local lead = plan.cars[1]
  local margin = (plan.mode == "oncoming" or plan.mode == "near") and plan.passSideGap or nil
  -- a car's lateral on the path at s: its route offset d (carOn: measured at
  -- its own place) less the path's dev at s (0.4.7 pass-047 1: the car keeps
  -- its place on the road, not on the own path; its lat at its own place
  -- without d)
  local function latOf(c, dev)
    if finite(c.d) then return c.d - dev end
    return c.lat
  end
  -- the runs at s ({lo, hi} lateral on the path), the same list at every s
  local function runsAt(s)
    local _, dev = sampleAt(path, s)
    local q = P.pointAt(path, s)
    local hw = finite(q.hw) and q.hw > 0 and q.hw or road.hw
    local wL, wR = hw, hw
    if plan.mode == "lanes" then
      -- (q113) a one-way carriageway's paved room beyond the map's width
      local a = sampleAt(path, s)
      wL, wR = max(hw, a.wl or 0), max(hw, a.wr or 0)
    end
    local hwL, hwR = max(0, wL + dev), max(0, wR - dev)
    local divLat = road.div and road.div - dev or nil
    local out = {}
    if plan.mode == "near" then
      -- (q124c) the near side's pass: everything up to the passed cars' far side is occupied (the oncoming
      -- lane included), the free gap beyond them reaches over the shoulder (cells to opts.near m beyond hw)
      local reach = finite(opts.near) and opts.near or 0
      if rhd then
        local lo = huge
        for _, c in ipairs(plan.cars) do lo = min(lo, latOf(c, dev) - c.hw) end
        out[1] = {lo, hwR + reach}
      else
        local hi = -huge
        for _, c in ipairs(plan.cars) do hi = max(hi, latOf(c, dev) + c.hw) end
        out[1] = {-hwL - reach, hi}
      end
    elseif plan.mode == "oncoming" then
      if margin then
        -- the passed cars' bodies to the own side's edge, the evader keeping
        -- passSideGap to them (obs.margin) and the line's own bounds at the
        -- road's edge (0.4.3 Q, Q2: every pass of a style with passSideGap)
        local near = rhd and -huge or huge
        for _, c in ipairs(plan.cars) do
          local l = latOf(c, dev)
          if rhd then near = max(near, l + c.hw) else near = min(near, l - c.hw) end
        end
        -- (0.4.7 S, opts.shoulder: the cells reach SHOULDER beyond each
        -- edge, the own side's run covers its own)
        local sh = opts.shoulder == true and M.SHOULDER + 1 or 0
        if rhd then out[1] = {-hwL - sh, min(near, hwR)} else out[1] = {max(near, -hwL), hwR + sh} end
      else
        -- the lead's lane from the divider to the own side's edge
        divLat = divLat or -dev
        if rhd then out[1] = {-hwL, divLat} else out[1] = {divLat, hwR} end
      end
    else
      -- each passed car's body: the evader keeps its own side margin to it
      -- (obs.margin nil: EV.MARGIN) once (0.4.7 pass-047 1b: sideGap on the
      -- run as well kept two side margins and refused a pass in the next
      -- own lane on a 12 m road)
      for _, c in ipairs(plan.cars) do
        local l = latOf(c, dev)
        out[#out + 1] = {l - c.hw, l + c.hw}
      end
      if divLat then
        if rhd then out[#out + 1] = {divLat, hwR} else out[#out + 1] = {-hwL, divLat} end
      end
    end
    return out, hwL, hwR, dev
  end
  local at, hwL, hwR, devIn = runsAt(sIn)
  -- the length steps: each step's run at its front and back faces (a quad
  -- per step, fearless/evade footprint loB / hiB); none when every step
  -- equals sIn's
  local sts, varies = {}, false
  local n = finite(sEnd) and sEnd > sIn and math.ceil((sEnd - sIn) / M.PROBE_STEP - 1e-9) or 0
  local prev = at
  for j = 1, n do
    local sa, sb = sIn + (sEnd - sIn) * (j - 1) / n, sIn + (sEnd - sIn) * j / n
    local cur = runsAt(sb)
    for k = 1, #at do
      local a, b = prev[k], cur[k]
      if abs(b[1] - at[k][1]) > 1e-3 or abs(b[2] - at[k][2]) > 1e-3 then varies = true end
      sts[k] = sts[k] or {}
      sts[k][j] = {sFront = sa, sBack = sb, lo = a[1], hi = a[2], loB = b[1], hiB = b[2]}
    end
    prev = cur
  end
  local runs = {}
  for k, r in ipairs(at) do
    runs[k] = {lo = r[1], hi = r[2], sFront = sIn, sBack = sEnd, long = false, steps = varies and sts[k] or nil}
  end
  local cells = PK.cells(hwL, hwR, step, runs, plan.mode == "near" and finite(opts.near) and opts.near > 0
    and {shoulder = opts.near} or opts.shoulder == true and margin and {shoulder = M.SHOULDER} or nil)
  if not cells then return nil end
  local q = road.q
  local off = latOf(lead, devIn)
  return {id = M.id(plan.id), track = plan.id, d = sIn - (ego.s + front), lat = off,
    x = q.x + off * q.ty, y = q.y - off * q.tx, z = q.z or 0, t = opts.now, retry = true, src = "pass",
    members = plan.ids, margin = margin, way = plan.mode == "lanes" or nil,
    -- (the passing side's edge margin, as M.fits: fearless/cons c.edge)
    -- (0.4.7 S: opts.shoulder, the caller's gates passed: the shoulder's)
    edge = margin and (opts.shoulder == true and M.shoulderEdge() or M.edge()) or nil,
    shoulderPass = margin and opts.shoulder == true or nil,
    -- (q124c: the local window's least reach, a near pass's route to its return and the braking after it)
    reach = finite(opts.reach) and opts.reach or nil,
    -- (0.4.7 pass-047 1: the lead's route offset and the path's dev at sIn,
    -- the evader's "empty" reject logs them)
    leadD = finite(lead.d) and lead.d or nil, devIn = devIn,
    probe = {state = "done", mapped = true, own = true, long = false, cells = cells, hits = {off},
      runs = runs, sFront = sIn, sBack = sEnd, len = sEnd - sIn, age = 0}}
end

-- Validation -------------------------------------------------------------------------------------

-- The plan's passed cars predicted now (s + travel(v, a, max(v, vL), now - plan.t)): their front.
local function groupFront(plan, now)
  local dt = (finite(now) and finite(plan.t)) and max(0, now - plan.t) or 0
  local f = -huge
  for _, c in ipairs(plan.cars or {}) do
    f = max(f, c.s + travel(c.v, c.a, max(c.v, finite(plan.vL) and plan.vL or c.v), dt) + c.hl)
  end
  return f
end

local function onStart(plan, d)
  return plan ~= nil and finite(d) and finite(plan.dLead) and abs(d - plan.dLead) < (plan.laneHalf or M.LANE_MIN)
end

-- The least distance from sClear to an oncoming car's near face at tClear,
-- and the least time to its meeting from there (that distance over the
-- closing speed, vClear the own speed at sClear; 0.4.7 int-047).
local function oncomingMargin(T, path, ego, dims, sClear, tClear, now, vClear)
  local m, tm = huge, huge
  for _, tr in pairs(T.tracks) do
    if tr.class == "oncoming" then
      local c = carOn(path, tr, now)
      -- one still to be met: its near face ahead of the own front (one
      -- alongside or past is the sweep's)
      if c and c.s - c.hl > ego.s + dims.front then
        local mc = (c.s + c.v * tClear - c.hl) - sClear
        m = min(m, mc)
        local close = max(vClear or 0, 0) - min(c.v, 0)
        tm = min(tm, mc <= 0 and 0 or close > 0.1 and mc / close or huge)
      end
    end
  end
  return m, tm
end

function M.validate(T, path, prof, ego, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table"
    or not finite(ego.s) then
    return true, nil, nil, huge
  end
  local plan = type(opts.plan) == "table" and opts.plan or nil
  local dims = dimsOf(ego)
  local sRet = finite(opts.sRet) and opts.sRet or (plan and plan.sRet) or path.length
  local planned, info = GD.egoTrack(path, prof, ego.s, ego.v, dims, M.MAX_T)
  local tRet = info.tOf(sRet + dims.rear)
  if tRet == huge then return false, "validate", nil end
  local t1 = tRet + (style.reserveTail or 2)
  local passed = {}
  for _, id in ipairs(plan and plan.ids or {}) do passed[id] = true end
  local skip = type(opts.skip) == "table" and opts.skip or {}
  local fAhead = plan and groupFront(plan, now) or huge
  local b0 = planned(0)
  local x0, y0, hl0 = b0.x, b0.y, b0.hl
  local reachOwn = info.sOf(t1) - ego.s + dims.front + dims.rear
  local lat0 = style.guardLat0
  local pMove, pStill = {lat0 = lat0}, {lat0 = lat0, latRate = 0}
  local pPassed = {lat0 = lat0, latRate = 0}
  local gap = style.sideGap or 0.5
  -- a two-way plan with the style's passSideGap: the passed cars' bodies as
  -- observed (no guardLat0), as the probe takes them, kept passSideGap apart
  -- at the start (0.4.3 Q2-c: sideGap 0.5 + guardLat0 0.2 refused a line
  -- 0.64 m from the lead at 16 m/s, ~1.2 s to the retry) and KEEP_SLACK less
  -- under way, a hysteresis: the line the evader builds at the probe's
  -- clearance plus a cell passes the start's check by a few cm and failed
  -- the next one (0.4.3 Q2: a start, then an abort "validate" 0.1 s later)
  -- A standing passed car (below TR.STILL_V, decided each call: a lead that
  -- stops mid-pass switches over) keeps sideGap + guardLat0 at the start and
  -- under way alike: the evader's standing-obstacle margins are not the
  -- moving pass's, and the hysteresis is the moving ones' only.
  local pBody, gapMove = pPassed, gap
  if plan and (plan.mode == "oncoming" or plan.mode == "near") and finite(plan.passSideGap) then
    pBody = {lat0 = 0, latRate = 0}
    gapMove = opts.keep and max(0, plan.passSideGap - M.KEEP_SLACK) or plan.passSideGap
  end
  local gapOn = style.oncomingGap or 0
  local buf = {}
  local bestT, bestId, bestLat = nil, nil, nil
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    local take = cls and cls ~= "off" and not skip[id] and not (passed[id] and opts.skipPassed)
    if take and cls == "behind" and not passed[id] then take = plan ~= nil and not onStart(plan, tr.d) end
    if take and LEADS[cls] and not passed[id] and plan and onStart(plan, tr.d) then
      local c = carOn(path, tr, now)
      if c and c.s - c.hl > fAhead then take = false end -- the following bound's
    end
    if take then
      local dx, dy = tr.x - x0, tr.y - y0
      -- (0.4.8 fix M2) at the start (no opts.keep) a car behind off the start lane (one coming up in the
      -- target lane) is swept a second time REAR_T s ahead of its prediction: the own car does not move out
      -- closer than that headway in front of it (a lane pass cut in ~11 m in front of a car at 32 m/s,
      -- 0.34 s, its box never touched); the plain sweep stays (the own car running into it once it is by);
      -- under way the plain sweep alone as before (no abort in front of it)
      local lead = (cls == "behind" and not passed[id] and not opts.keep) and M.REAR_T or 0
      local reach = reachOwn + (tr.speed or 0) * (t1 + lead) + M.PRUNE_M + hl0 + (tr.len or 0) / 2
      if dx * dx + dy * dy <= reach * reach then
        local age = (finite(now) and finite(tr.t)) and max(0, now - tr.t) or 0
        local still = (tr.speed or 0) < TR.STILL_V
        local po = passed[id] and (still and pPassed or pBody) or (still and pStill or pMove)
        -- (q124c) a near-side pass leaves the oncoming lane alone: its cars as observed, no grown margin
        local nearOnc = plan and plan.mode == "near" and cls == "oncoming"
        if nearOnc then po = pPassed end
        local function other(t) return TR.predict(T, tr, t + age, buf, po) end
        -- (a stopped car, reserve stopped, keeps oncomingGap as an oncoming one: 0.4.7 pass-047)
        local pad = passed[id] and (still and gap or gapMove) or nearOnc and 0
          or ((cls == "oncoming" or RS.stopped(tr)) and gapOn) or 0
        local tc = TR.sweep(planned, other, 0, passed[id] and tRet or t1, {pad = pad})
        if lead > 0 then
          -- (0.4.8 Codex fix 2) the whole headway, not only its end: the footprint stretched forward over the
          -- interval [its prediction, REAR_T ahead of it] (centred half way, half its length more each end); the
          -- shifted box alone jumped over the own car (rear car 32 m/s, own 31, centres 9.5 m: 16 m in 0.5 s,
          -- both sweeps clear at a 3-4 m bumper gap)
          local ext = (tr.speed or 0) * lead / 2
          local tcH = TR.sweep(planned, function(t)
            local b = TR.predict(T, tr, t + age + lead / 2, buf, po)
            b.hl = b.hl + ext
            return b
          end, 0, t1, {pad = pad})
          if tcH and (not tc or tcH < tc) then tc = tcH end
        end
        if not tc and passed[id] and t1 > tRet then
          -- the own rear back (sRet): a passed car behind the own one then
          -- follows it (a profile slowing towards the path's end), one ahead
          -- is run into
          tc = TR.sweep(planned, other, tRet, t1, {pad = pad})
          if tc then
            local a, b = planned(tc), other(tc)
            if (b.x - a.x) * cos(a.yaw or 0) + (b.y - a.y) * sin(a.yaw or 0) < 0 then tc = nil end
          end
        end
        if tc and (not bestT or tc < bestT) then
          -- (the grown lateral margin at the meeting, as TR.predict grows the box: the log's vlat)
          local l0 = finite(po.lat0) and po.lat0 or TR.UNC_LAT0
          local lr = finite(po.latRate) and po.latRate or TR.UNC_LAT_RATE
          bestT, bestId, bestLat = tc, id, l0 + lr * (tc + age) + pad
        end
      end
    end
  end
  if bestT then return false, "validate", bestId, nil, {t = bestT, lat = bestLat} end
  local margin, tMargin = huge, huge
  if plan and plan.mode == "oncoming" then
    local vRet = (info.sOf(tRet + 0.5) - info.sOf(tRet)) / 0.5
    margin, tMargin = oncomingMargin(T, path, ego, dims, sRet, tRet, now, vRet)
  end
  return true, nil, nil, margin, nil, tMargin
end

-- The way back -----------------------------------------------------------------------------------

-- The following bound's bumper gap behind a car at vL for the own car at v
-- (fearless/guard comfort's boundGap without its comfort slack, at least
-- minGap: leadStop's stopping point, the own braking at stopA).
local function boundStyle(style)
  return {minGap = style.minGap, leadDecelMax = style.leadDecelMax, obsDelay = style.obsDelay, headway = 0,
    followSlack = 0}
end

local function boundGap(v, vL, stopA, bs)
  local _, g = GD.comfort(nil, v, vL, stopA, bs)
  return g
end

-- The own speed and travel t s into a braking at a from v0 to vEnd.
local function brakeAt(v0, a, vEnd, t)
  if a <= 0 or v0 <= vEnd then return v0, v0 * t end
  local tE = (v0 - vEnd) / a
  if t <= tE then return v0 - a * t, v0 * t - a * t * t / 2 end
  return vEnd, (v0 * v0 - vEnd * vEnd) / (2 * a) + vEnd * (t - tE)
end

-- The least margin of the bumper gap to the lead (at vL, g ahead of the own
-- front now) over boundGap while the own car brakes at a from v0 to vL
-- (equal speeds after: constant). The margin is convex over the braking
-- (a <= stopA): checked at 0, at the match and at its stationary point
-- between (d/dt = vL - v + a delay + v a / stopA = 0).
local function leadMargin(g, v0, vL, a, stopA, bs, delay)
  local function m(t)
    local v, d = brakeAt(v0, a, vL, t)
    return g + vL * t - d - boundGap(v, vL, stopA, bs)
  end
  local worst = m(0)
  if a > 0 and v0 > vL then
    worst = min(worst, m((v0 - vL) / a))
    local k = 1 - a / max(stopA, GD.MIN_A)
    if k > 0 then
      local vS = (vL + a * delay) / k
      if vS > vL and vS < v0 then worst = min(worst, m((v0 - vS) / a)) end
    end
  end
  return worst
end

-- backTrack's sweep and return gap for a return starting at sRet (the own
-- front) tb s from now at vRet (its ramp's reach), the braking at a from v0
-- to vEnd on the profile.
local function backWay(T, path, ego, plan, style, now, opts, dims, minGap, v0, a, aNeed, tb, sRet, vRet, vEnd,
    stopA, bs)
  local dB = a > 0 and v0 > vEnd and (v0 * v0 - vEnd * vEnd) / (2 * a) or 0
  local ramp = CN.rampReach(vRet)
  local s1 = sRet + ramp
  -- the braking as a profile on path (v^2 linear in s: constant deceleration)
  local v = {}
  for i, p in ipairs(path.pts) do
    local ds = p.s - ego.s
    if ds <= 0 then
      v[i] = v0
    elseif ds < dB then
      v[i] = sqrt(max(vEnd * vEnd, v0 * v0 - 2 * a * ds))
    else
      v[i] = vEnd
    end
  end
  local prof = {v = v, endS = path.length}
  local eb = {s = ego.s, v = v0, dims = dims}
  local info = {a = a, aNeed = aNeed, tRet = tb, vRet = vRet, s1 = s1, caps = {{sRet - dims.front, s1, vRet}}}
  local ok, _, id, margin = M.validate(T, path, prof, eb, style, now,
    {plan = plan, sRet = s1, skipPassed = true, skip = opts.skip})
  if not ok then
    info.why, info.id = "validate", id
    -- (0.4.8 fix A F2) opts.hard on the return now: the sweep's conflict is kept in info (hard, vid), not a
    -- refusal (back behind the lead at once beats standing head-on in the oncoming lane; the guard still brakes);
    -- (0.4.8 fix D, M1, Codex) only for an identified car confined to the lane the own car leaves (M.offLane):
    -- one reaching over the divider into the return's lane, or no car named, still refuses
    local vt = id ~= nil and T.tracks[id] or nil
    if not (opts.hard and tb == 0 and sRet == ego.s + dims.front and vt and M.offLane(plan, path, vt, now)) then
      return false, nil, sRet, info
    end
    info.why, info.id, info.hard, info.vid = nil, nil, true, id
    margin = -huge
  end
  -- the return gap: no other car of the start lane in it from the match
  -- over the ramp, and none ahead of the own front then that the following
  -- bound cannot stop behind (a parked car or a stopped one in the start
  -- lane between the return and the lead: the sweep runs on the pass line,
  -- beside them; Codex 0.4.0 #2)
  local _, ti = GD.egoTrack(path, prof, ego.s, v0, dims, M.MAX_T)
  local rampT = ramp / max(vRet, 1)
  local passed = {}
  for _, pid in ipairs(plan.ids or {}) do passed[pid] = true end
  for tid, o in pairs(T.tracks) do
    if not passed[tid] and START_LANE[o.class] then
      local c = carOn(path, o, now)
      -- on the start lane by its body, not its centre: a parked car standing
      -- into the lane (Codex 0.4.0 re-review #2) is as close as (its
      -- half-width + the own) + sideGap to the lead's line
      if c and not (finite(c.d) and finite(plan.dLead)
          and abs(c.d - plan.dLead) < max(plan.laneHalf or M.LANE_MIN,
            c.hw + (finite(dims.halfWidth) and dims.halfWidth or 0.95) + (style.sideGap or 0))) then
        c = nil
      end
      if c then
        local cv = max(0, c.v)
        for k = 0, M.FOLLOW_N do
          local t = tb + rampT * k / M.FOLLOW_N
          local s = ti.sOf(t)
          local cs = c.s + cv * t
          if cs + c.hl > s - dims.rear - minGap and cs - c.hl < s + dims.front + minGap then
            info.why, info.id = "follower", tid
            return false, nil, sRet, info
          end
          local gap = (cs - c.hl) - (s + dims.front)
          if gap > 0 and gap < boundGap((brakeAt(v0, a, vEnd, t)), cv, stopA, bs) then
            info.why, info.id = "ahead", tid
            return false, nil, sRet, info
          end
        end
      end
    end
  end
  return true, margin, sRet, info
end

function M.backTrack(T, path, ego, plan, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table"
    or not finite(ego.s) or type(plan) ~= "table" or type(plan.cars) ~= "table" or not plan.cars[1] then
    return false, nil, nil, {why = "alongside"}
  end
  local dims = dimsOf(ego)
  local minGap = style.minGap or 4
  local stopA = finite(opts.stopA) and opts.stopA > 0 and opts.stopA or M.STOP_A
  local tr = T.tracks[plan.id]
  local lead = tr and carOn(path, tr, now) or nil
  if not lead then
    local c = plan.cars[1]
    local dt = (finite(now) and finite(plan.t)) and max(0, now - plan.t) or 0
    lead = {s = c.s + c.v * dt, v = c.v, hl = c.hl}
  end
  local vL = max(0, lead.v)
  local v0 = finite(ego.v) and max(0, ego.v) or 0
  local f0 = ego.s + dims.front
  local g0 = (lead.s - lead.hl - minGap) - f0
  if g0 <= 0 then return false, nil, nil, {why = "alongside", id = plan.id} end
  -- the following bound to the lead (it may brake at leadDecelMax any
  -- time) from the return on, in its lane (on the pass line beside its lane
  -- it is no threat): the return at the speed match leaves at least
  -- boundGap(vL, vL) -> the braking at least what leaves it (at most stopA)
  local bs = boundStyle(style)
  local g = g0 + minGap
  -- (0.4.8 fix A F3, d4 A3.3) standing (or crawling) behind a lead no slower: the way back at BACK_CRAWL, not
  -- at v0 (at v0 0 its track never reached the return: "validate" with no car, the car stood in the oncoming
  -- lane for good)
  local a, aNeed, tb, dB, vRet = 0, 0, 0, 0, v0 < vL and max(v0, min(M.BACK_CRAWL, vL)) or v0
  local soft = nil -- opts.soft: the bound's refusal, the way back without it
  if v0 > vL then
    aNeed = (v0 - vL) * (v0 - vL) / (2 * g0)
    if aNeed > stopA then return false, nil, nil, {why = "brake", id = plan.id, aNeed = aNeed} end
    local need = boundGap(vL, vL, stopA, bs)
    local room = g - need
    local aBound = room > 0 and (v0 - vL) * (v0 - vL) / (2 * room) or huge
    if aBound > stopA then
      soft = {why = "bound", id = plan.id, aNeed = aNeed, aBound = aBound, gap = g, need = need}
      if not opts.soft then return false, nil, nil, soft end
      aBound = 0
    end
    a = min(stopA, max(aNeed, aBound, M.BACK_A))
    tb, dB, vRet = (v0 - vL) / a, (v0 * v0 - vL * vL) / (2 * a), vL
  else
    local need = boundGap(v0, vL, stopA, bs)
    if g < need then
      soft = {why = "bound", id = plan.id, aNeed = 0, gap = g, need = need}
      if not opts.soft then return false, nil, nil, soft end
    end
  end
  local ok, margin, sRet, info = backWay(T, path, ego, plan, style, now, opts, dims, minGap, v0, a, aNeed, tb,
    f0 + dB, vRet, vRet, stopA, bs)
  -- far enough behind the lead: back into the start lane now (the
  -- following bound brakes there), no stretch out to the speed match; in
  -- its lane from now, so the bound holds from now over the braking (else
  -- at stopA, its margin then only grows; not even now -> no return now)
  -- With opts.soft a return now under the bound at the own speed now is
  -- the last resort as well (an oncoming car met just past the divider:
  -- back behind the lead at once beats staying on its lane, the following
  -- bound brakes in the lane; as before 0.4.0's review, at a)
  local needNow = boundGap(v0, vL, stopA, bs)
  local softNow = not soft and opts.soft and g < needNow
  local aNow = a
  if a > 0 and not soft and not softNow
    and leadMargin(g, v0, vL, a, stopA, bs, GD.REACT + (style.obsDelay or 0)) < 0 then
    aNow = stopA
  end
  -- (q132b) opts.preferNow (fearless_vown's model: the way back's own time out of the oncoming lane and the way on
  -- ahead of the lead both end too close to the oncoming car): the return now replaces an accepted way back. It
  -- is info.bound when it meets the following bound at the own speed now with the braking aNow in the lane; else
  -- it is a soft return (info.soft, margin -huge, the bound's need and gap kept) that the caller takes only when
  -- its model says the accepted way back is lost anyway.
  if opts.preferNow and ok and not soft and v0 > vL then
    local ok2, m2, s2, i2 = backWay(T, path, ego, plan, style, now, opts, dims, minGap, v0, aNow, aNeed, 0, f0, v0,
      vRet, stopA, bs)
    if ok2 and not i2.hard then
      i2.now, i2.pref, i2.caps = true, true, {}
      i2.bound = g >= needNow and leadMargin(g, v0, vL, aNow, stopA, bs, GD.REACT + (style.obsDelay or 0)) >= 0
      if not i2.bound then soft = {why = "bound", id = plan.id, aNeed = aNeed, gap = g, need = needNow} end
      ok, margin, sRet, info = ok2, m2, s2, i2
    end
  end
  -- (0.4.8 fix A F1, the customer's 23:15: d4 A3.1) any need up to stopA (the "brake" refusal above), not only
  -- up to BACK_NOW_A 2.5: a need of ~5 m/s^2 behind the lead out past the divider, an oncoming car met before
  -- the serial way's ramp ends, was refused and the car stopped in the oncoming lane
  if not ok and opts.now and (soft or softNow or g >= needNow) then
    local ok2, m2, s2, i2 = backWay(T, path, ego, plan, style, now, opts, dims, minGap, v0, aNow, aNeed, 0, f0, v0,
      vRet, stopA, bs)
    if ok2 then
      i2.now, i2.caps = true, {}
      ok, margin, sRet, info = ok2, m2, s2, i2
      if softNow then soft = {why = "bound", id = plan.id, aNeed = aNeed, gap = g, need = needNow} end
    end
  end
  if ok and info.hard then soft = soft or {why = "hard", id = plan.id, need = needNow, gap = g} end
  if soft then
    -- under the bound: only the last resort (the least margin: choose
    -- takes it when (a) does not count), its refusal kept in info
    info.soft, info.need, info.gap = true, soft.need, soft.gap
    if ok then margin = -huge else info.why, info.id = info.why or "bound", info.id or plan.id end
  end
  return ok, margin, sRet, info
end

-- The choice -------------------------------------------------------------------------------------

function M.choose(a, b, style, lock)
  if type(lock) == "table" and lock.choice then return lock.choice, lock, lock.margin end
  style = type(style) == "table" and style or {}
  a, b = type(a) == "table" and a or {}, type(b) == "table" and b or {}
  local pm = style.passMargin or 30
  local ma = finite(a.margin) and a.margin or (a.margin == huge and huge or -huge)
  local mb = finite(b.margin) and b.margin or (b.margin == huge and huge or -huge)
  if a.ok and ma >= pm then return "a", nil, ma end
  local okA, okB = a.ok == true and ma >= pm / 2, b.ok == true
  local choice, m = nil, nil
  if okA and okB then
    if mb > ma then choice, m = "b", mb else choice, m = "a", ma end
  elseif okA then
    choice, m = "a", ma
  elseif okB then
    choice, m = "b", mb
  else
    return "none", nil, nil
  end
  return choice, {choice = choice, margin = m}, m
end

-- The first conflict of boxAt over [0, t1] with a tracked car (guard's
-- selection, from behind not counted): its time and id.
local function firstConflict(T, boxAt, x0, y0, reachOwn, t1, now, po)
  local buf, bestT, bestId = {}, nil, nil
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    if cls and cls ~= "behind" and cls ~= "off" then
      local dx, dy = tr.x - x0, tr.y - y0
      local reach = reachOwn + (tr.speed or 0) * t1 + M.PRUNE_M + (tr.len or 0) / 2
      if dx * dx + dy * dy <= reach * reach then
        local age = (finite(now) and finite(tr.t)) and max(0, now - tr.t) or 0
        local function other(t) return TR.predict(T, tr, t + age, buf, po) end
        local tc = TR.sweep(boxAt, other, 0, t1)
        if tc then
          local a, b = boxAt(tc), other(tc)
          local yaw = a.yaw or 0
          if (b.x - a.x) * cos(yaw) + (b.y - a.y) * sin(yaw) < 0 then tc = nil end
        end
        if tc and (not bestT or tc < bestT) then bestT, bestId = tc, id end
      end
    end
  end
  return bestT, bestId
end

function M.noneWay(T, path, prof, ego, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table"
    or not finite(ego.s) then
    return "guard", nil
  end
  local dims = dimsOf(ego)
  local v = finite(ego.v) and max(0, ego.v) or 0
  local a = finite(opts.stopA) and opts.stopA > 0 and opts.stopA or M.STOP_A
  local H = style.guardHorizon or GD.HORIZON
  local stop = GD.curtain(path, ego.s, v, a, GD.REACT, dims)
  local b0 = stop(0)
  local x0, y0, hl0 = b0.x, b0.y, b0.hl
  local tStop = GD.REACT + v / a + H
  local reachStop = v * GD.REACT + v * v / (2 * a) + 2 * hl0
  local tcS, idS = firstConflict(T, stop, x0, y0, reachStop, tStop, now, {lat0 = style.guardLat0})
  if not tcS then return "stop", nil end
  if type(prof) == "table" then
    local planned, info = GD.egoTrack(path, prof, ego.s, v, dims, H)
    local tcA, idA = firstConflict(T, planned, x0, y0, info.reach + 2 * hl0, H, now,
      {lat0 = style.guardLat0 or 0.2, latRate = 0})
    if not tcA then return "a", idS end
    return "guard", idA
  end
  return "guard", idS
end

function M.endOn(T, path, prof, ego, plan, style, now, gap)
  style = type(style) == "table" and style or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table"
    or not finite(ego.s) or type(plan) ~= "table" or type(plan.cars) ~= "table" then
    return nil
  end
  local dims = dimsOf(ego)
  local vL = finite(plan.vL) and plan.vL or 0
  local cars = {}
  for k, pc in ipairs(plan.cars) do
    local tr = T.tracks[pc.id]
    local c = tr and carOn(path, tr, now) or nil
    if c then
      c.a = accelOf(tr)
    else
      local dt = (finite(now) and finite(plan.t)) and max(0, now - plan.t) or 0
      local a = finite(pc.a) and max(0, pc.a) or 0
      local cap = max(pc.v, vL)
      c = {s = pc.s + travel(pc.v, a, cap, dt), v = max(pc.v, min(cap, pc.v + a * dt)), a = a, hl = pc.hl}
    end
    cars[k] = c
  end
  if #cars == 0 then return nil end
  local _, info = GD.egoTrack(path, prof, ego.s, ego.v, dims, M.MAX_T)
  local passGap = finite(gap) and gap or style.passGap or 5
  local tPass = firstRoot(function(t)
    local f = -huge
    for _, c in ipairs(cars) do
      local v = max(0, c.v)
      f = max(f, c.s + travel(v, c.a, max(v, vL), t) + c.hl)
    end
    return f + passGap - (info.sOf(t) - dims.rear)
  end, M.MAX_T)
  if not tPass then return nil end
  return info.sOf(tPass) - dims.rear, tPass
end

function M.drift(plan, T, path, now)
  if type(plan) ~= "table" or type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" then
    return 0, nil
  end
  local dt = (finite(now) and finite(plan.t)) and max(0, now - plan.t) or 0
  local best, bestId = 0, nil
  for _, c in ipairs(plan.cars or {}) do
    local tr = T.tracks[c.id]
    local o = tr and carOn(path, tr, now) or nil
    if o then
      -- its plan accel a (0 when none) up to max(its v, the platoon's vL), then that speed
      local dev = o.s - (c.s + travel(c.v, c.a, max(c.v, finite(plan.vL) and plan.vL or c.v), dt))
      if dev > best then best, bestId = dev, c.id end
    end
  end
  return best, bestId
end

return M
