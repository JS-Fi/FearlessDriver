-- fearless/reserve: the oncoming lane's reservation and the sight along it
-- (docs/v0.4-traffic-plan.md 3.5, 5, 10.4, 10.9). Pure maths, no game
-- globals: fearless_vown asks it before committing a pass that leaves the own
-- lane (a parked car's evasion now, the overtake of 10.5 later), with
-- fearless/traffic's state, the pass's path (fearless/path, its samples'
-- dev, hw, lf, lb: the offset from the road's centre, the half-width and the
-- lanes) and its speed profile (fearless/speed), and a ray function.
--
--   interval(path, ego, opts) -> s0, s1, iv | nil
--        the first stretch of path (from opts.from = ego.s to opts.to = its
--        end; stretches less than JOIN m apart are one) where the own body
--        (dev +- ego.halfWidth) reaches across the lanes' divider (fearless/
--        lanes divider; without lane data the centre: cautious) by RES_PAD:
--        s0 where it enters, s1 where it leaves (interpolated between the
--        samples), iv = {s0, s1, path}. A one-way sample (lb == 0) never
--        counts; none -> nil (no reservation needed). opts.rhd: left-hand
--        traffic (the oncoming lanes on the right). opts.at: the first
--        stretch that ends at or after it instead (a pass's own one: the
--        full road's line may be over the divider before it as well), none
--        -> nil.
--   times(path, prof, ego, iv) -> tIn, tOut, planned, info
--        on the planned profile (fearless/guard egoTrack from ego.s at
--        ego.v, ego.dims = {front, rear, halfWidth}): tIn = the own front
--        reaches s0 (0 when already past), tOut = the rear passes s1 (huge
--        when the profile stops before).
--   check(T, path, prof, ego, iv, style, now, opts) -> ok, why, id
--        every tracked car but behind and off ones (and opts.skip = {[track
--        id] = true}) is swept (fearless/traffic sweep, its prediction from
--        its last observation: now - tr.t older) against the own box on the
--        profile over [tIn, tOut] - only while the body is over the interval,
--        past guardHorizon too - and against the box whose front stands at
--        s1 (the last one over the lane) until tOut + style.reserveTail (the
--        lane stays free that long after the own car left it). A conflict ->
--        false, "oncoming", its id. A profile that stops in the interval
--        (tOut huge) -> false, "oncoming", nil. Else true. A car standing
--        still keeps its width (style.guardLat0, no growth), as in the guard.
--        Over [tIn, tOut] an oncoming car is swept with style.oncomingGap
--        as the pad (at least opts.pad), as fearless/pass validate sweeps a
--        pass line: the body over the divider never meets one at less.
--        A car whose speed is unknown (fearless/traffic tr.velBad: its
--        last sample rejected, a respawn's teleport frame) facing us, or of
--        an unknown heading or class, within the reach at fearless/traffic
--        V_MAX -> false, "unknown", its id (a heading never measured,
--        tr.dirBad, is an unknown heading): an unknown speed is no speed
--        (Codex 5e/5f #1: read at vAssume, a slower true speed met the pass
--        in its zone); the next valid sample (10 Hz) decides. One facing
--        away stands (the following side's reading).
--   sightNeed(iv, ego, prof, style, opts) -> m
--        the sight the reservation needs along the path from the rear axle:
--        (s1 - ego.s) + style.vAssume max(0, tOut - tC) (an unseen oncoming
--        car drives towards us the whole time from the commitment until we
--        leave its lane) + style.passMargin, not capped (huge for tOut huge):
--        a need beyond style.trackRange cannot be seen (sightStep scans at
--        most trackRange), so the reservation stays unknown and is not
--        accepted (10.9). tC = 0, or with opts.commit the commitment: tIn
--        (the divider's crossing), earlier the first moment the front's stop
--        before opts.stopS at opts.stopA after opts.delay no longer fits -
--        only for a caller that checks again at every observation until
--        then and can still give the manoeuvre up (Codex 0.4.0 #5).
--   sightNeedSpawn(iv, ego, prof, style, opts) -> m
--        sightNeed with a respawned car in place of the unseen one (0.4.3
--        5f, "Kyllä, luota"): it appears at the sight's limit at the
--        commitment and drives towards us from style.spawnV0 at
--        style.spawnA up to style.vAssume (spawnTravel) until tOut; the
--        same (s1 - ego.s), padded by spawnPad(style) (0.4.5 PC 2: 10 m,
--        not passMargin's 30; the shadow drives measured overtakes), or by
--        opts.pad (fearless_vown parkCommit: a parked car's pass keeps
--        passMargin), at most passMargin. Never more than sightNeed.
--   spawnPad(style) -> m   style.spawnPad (default SPAWN_PAD), at most passMargin
--   spawnTravel(t, style) -> m   that car's travel over t s
--   needFits(need, style) -> bool
--        a sight need that can be met at all: finite and at most
--        style.trackRange (the sight scan's and the tracking's reach) - the
--        bound of fearless_vown passSightOk's "seen" / "trust" and of
--        fearless/pass plan (with boldFits beside it).
--   boldFits(needSpawn, hardMin, div, style, still) -> ok, nb
--        the bold sight's need nb = max(boldFloor(needSpawn, style, still),
--        hardMin, div) (what sightOk "bold" asks of the sight, margin 0)
--        within style.trackRange, with style.sightTrust: fearless/pass plan's
--        bound beside needFits (0.4.7 pass-047 3, the customer's "Rohkea
--        ohitus kaikkialle", d2 (a): a moving platoon of 4 has a classic
--        need ~700 m > trackRange 600; the bold one fits). false, nil
--        without a floor, hardMin or div.
--   sightOk(sight, need, needSpawn, style, opts) -> "seen" | "trust" | "bold" | nil
--        every overtake's and reservation's sight check (fearless_vown
--        passSightOk): "seen" when needFits(need) and sight >= need - tol;
--        else "trust" when style.sightTrust, needFits(need) (every real car
--        that can reach the pass is within the tracking's reach, so the
--        caller's check above checks it) and sight >= needSpawn - tol: only
--        a car the game respawns out of sight can be unknown then. "trust"
--        only on a valid, recent traffic picture: opts.picAge (s since the
--        last sample read and classified, fearless_vtraffic T.okT) finite and
--        at most PIC_AGE, and not opts.picBad (the last read failed; Codex
--        5e/5f #2: an empty failed sample is no picture). tol = opts.tol
--        (default SIGHT_TOL); nil sight or need -> nil. opts.margin (m, a
--        pass's start: SIGHT_HYST): need and needSpawn taken that much
--        larger (needFits too), so a start is accepted only with room for the
--        drift its committed rounds see (they test at margin 0; 0.4.5 PC 5:
--        a start at the need 599.94 of trackRange 600 gave up "sight" 0.65 s
--        later at 600.1). Else "bold" (0.4.5 PC 3, the customer's "yes,
--        bolder": trust the unseen stretch; 0.4.7 pass-047 "Rohkea ohitus
--        kaikkialle": also with oncoming cars tracked, which M.check and
--        fearless/pass validate judge)
--        when style.sightTrust, style.boldSightSlack finite, the picture as
--        "trust" (but also when the need does not fit trackRange, 0.4.7
--        pass-047 3: a long platoon's pass; the unseen car beyond the
--        tracking's reach is the bold sight's trust, as one respawned out
--        of sight, and the committed rounds' M.check sweeps each car once
--        tracked) and opts.bold = {free, min, div, still} with free == true
--        (oncFree: no crossing car or bad track over the reach), sight >= floor +
--        margin - tol (floor = boldFloor(needSpawn, style, still): still, an
--        overtake of a standing lead, takes boldSightSlackStill), sight >= min + margin -
--        tol (boldNeed's hard minimum) and sight > div + margin (past the
--        divider's crossing: the stretch where the pass can still be given
--        up is seen). A nil sight (unknown: a scan not done, a crest the scan
--        did not reach) is never bold; the crest check is in the sight.
--   boldWhy(sight, needSpawn, style, opts) -> why | nil, floor   sightOk's
--        bold branch as a reason for the log: nil when it holds, else "off",
--        "free", "pic", "floor", "hardMin" or "div" (0.4.8 fix I)
--   boldFloor(needSpawn, style, still) -> m | nil   needSpawn - style.boldSightSlack,
--        or style.boldSightShare (BOLD_SHARE) x needSpawn when less (0.4.8
--        N1: a long pass's need, 450-820 m behind a fast lead, asked 146-543 m
--        of the customer's clean passes at 82-232 m); still: an overtake of a
--        standing lead, fearless/pass plan.standing: needSpawn less at most
--        style.boldSightSlackStill, unscaled (0.4.6 B review: a standing
--        queue may stand for what is round the unseen bend)
--   boldNeed(iv, ego, prof, style, opts) -> hardMin, div, vMax, grade | nil
--        the bold sight's hard minimum from ego.s (as the sight), 0.4.8 N1:
--        the view time at the current speed vC = ego.v: dims.front + vC
--        (guard REACT + style.obsDelay) + style.minGap + vC x style.boldViewT
--        (BOLD_VIEW_T) x BOLD_A / a, a = min(opts.stopA, BOLD_A) (fearless_vown
--        stopCap, the guard's braking) + GRAVITY x the steepest downhill grade
--        of iv.path over that stretch from ego.s (< 0; a climb gives no
--        credit; 0.4.5 PC fix 2), huge when that leaves under BOLD_A_MIN; the
--        third result the profile's peak speed vMax (the log's), the fourth
--        that grade. (Before 0.4.8 N1 the stop from vMax: the customer's
--        clean passes saw 86-122 m where it asked 100-135 m; a car standing
--        at the seen edge is the guard's and the evader's, as a respawn.)
--        div = iv.s0 - ego.s (the divider's
--        crossing, the commitment). nil when the profile never leaves the
--        lane (tOut huge).
--   stopped(tr) -> bool
--        a car of class oncoming or crossing, its speed and heading known,
--        under fearless/traffic SLOW_V (2.5 m/s) for STOPPED_S (1 s): it
--        stands or creeps (0.4.7 pass-047, diag.md candidate 2: cars
--        standing beside the road at 0.0-2.0 m/s, d -2.4 .. -2.96, read as
--        oncoming). Not "coming our way" for the bold sight (oncFree) nor
--        for M.check's reason ("stopped"); M.check and fearless/pass
--        validate still sweep it as a box padded by oncomingGap (its growth
--        the usual one: none under STILL_V). The first sample at or over
--        SLOW_V ends it (tr.slowFor 0): a car moving off counts at once.
--   oncFree(T, need, skip, style) -> bool
--        no car tracked over the reach that the bold sight cannot leave to
--        the reservation: class crossing / unknown, or a speed or heading
--        not known (velBad / dirBad), not behind / off and not skip[id],
--        with ds (along the road from the ego) <= need (nil ds: not free).
--        A tracked oncoming car of a known speed and heading does not count
--        (0.4.7 pass-047, the customer's decision 29.11. "Rohkea ohitus
--        kaikkialle", diag.md candidate 6: M.check with reserveTail and
--        oncomingGap, and fearless/pass validate, judge it; the respawn
--        risk beyond the sight is the same with or without it), unless it
--        has no ds (no place along the road: a bad picture). A stopped car
--        (M.stopped) does not count either. A car beside or ahead counts; a crossing car off the
--        road beyond ONC_OFF_PAD counts at ds + max(its speed, style.vAssume)
--        x its time to reach that pad (its gap beyond it / its sideways
--        speed; 0.4.6 D1, Codex review B); a bad picture is not free
--        (sightOk's pic).
--   sightNew() -> S; sightStep(S, path, ego, need, rayFn, style, now, opts) -> dist | nil, partial
--        opts.minClear prioritizes that much of the scan within the ray budget.
--        Without a result in force, partial is the distance already scanned clear.
--        the sight along path from ego.s (ego = {s, front}; need at most
--        style.trackRange, the tracking's reach): rays from the
--        eye (SIGHT_EYE above the path at ego.s + front / 2) to the path's
--        samples every SIGHT_STEP m (fewer than SIGHT_SAMPLES over need) at
--        SIGHT_TARGET above the oncoming lane's centre (half way from the
--        divider to its edge; opts.rhd), style.sightRays rays a call
--        (more at speed or a low frame rate, up to SIGHT_RAYS_MAX times:
--        the grid done before the result in force goes, from the last
--        call's travel and time; 0.4.5 PC fix 1);
--        rayFn(ax, ay, az, bx, by, bz) -> blocked, hit (fearless_vown: the
--        static world only, castRayStatic; hit = the hit's distance from a,
--        optional, for the blocker's record). A sample is blocked as well, without a
--        ray, when the path's own surface hides it (a crest, plan 3.7, 10.5
--        decision 8): seen from the eye along the path (arc length from
--        ego.s + front / 2), a sample between the eye and the target (more
--        than CREST_MIN m from the eye) rises at least as steeply as the
--        target (its path z + SIGHT_TARGET); a flat or evenly sloped path
--        never hides one (the rays alone, as before). The first blocked
--        sample is refined by SIGHT_BISECT more targets between it and the
--        last clear one (the same ray budget a call): dist = the farthest
--        target seen clear (never more than a ray proved clear), or the
--        scan's need when all are clear, less the car's travel since the
--        scan began. The result keeps the nearest blocked target's record
--        (sightBlock): its distance and why ("crest": the path's surface,
--        "ray": a static hit), the blocker's place along the path, its
--        offset from the path and its height (for the logs only). A result is kept SIGHT_AGE s or
--        SIGHT_MOVE m (then nil: unknown = no sight); a new scan starts at
--        half of either (or for a larger need), so a car that calls every
--        frame sees no gap. nil until the first scan is done.
--        A scan that finds a blocked sample makes its last clear sample the
--        result in force at once (refined by its bisection; it stays if the
--        scan is dropped before that). The travel is along the path (3D);
--        a result or scan of the other rhd is unknown. A result or a
--        scan holds for another path only while its targets (over the
--        stretch it saw, a scan's whole need) lie on that path's within
--        SIGHT_GEOM m at SIGHT_GEOM_N places (0.4.2 review: a new route's
--        geometry is scanned again, not seen through the old one's result).
--   sightBlock(S) -> {d, why, at, lat, h} | nil
--        the blocker of the result in force (nil: none, or all clear), in
--        the scan's frame (from ego.s where it began, i.e. sight + travel):
--        d = the nearest blocked target's distance; why = "crest" | "ray";
--        at = the blocker's distance along the path (the crest's steepest
--        sample, or the ray hit's foot); lat = the hit's offset from the
--        path (right-positive; "ray" with a hit distance only); h = the hit's
--        height above the path's z at its foot, or for "crest" the line of
--        sight's height above that sample's surface (< 0: under it).
-- The acceptance of a pass (fearless/evader ctx.accept): interval nil, or
-- check ok and sightStep >= sightNeed.
local M = {}

local GD = require("fearless/guard")
local TR = require("fearless/traffic")
local P = require("fearless/path")
local LANES = require("fearless/lanes")

M.RES_PAD = 0.2       -- m: the body this far short of the divider still reserves the lane
M.JOIN = 5            -- m: stretches over the divider less than this apart are one interval
M.MAX_T = 60          -- s: the profile's integration horizon for tOut
M.HW_DEFAULT = 3.5    -- m: a sample without a half-width
M.PRUNE_M = 10        -- m beyond both cars' travel: out of reach
M.SIGHT_EYE = 1.2     -- m: the eye above the path
M.SIGHT_TARGET = 1.3  -- m: the target above the oncoming lane (a car's roof: a driver sees one over a
                      -- roadside bank or a shallow crest; customer decision 28.11.)
M.SIGHT_STEP = 5      -- m: the least spacing of the sight samples ...
M.SIGHT_SAMPLES = 48  -- ... at most this many over the need
M.SIGHT_BISECT = 3    -- more targets between the first blocked sample and the last clear one
M.SIGHT_AGE = 0.5     -- s: a sight result this old is unknown (10.9)
M.SIGHT_GEOM = 1      -- m: a target this far off the new path's own: the geometry changed
M.SIGHT_GEOM_N = 12   -- the places compared
M.SIGHT_MOVE = 5      -- m: ... or the car this far from where it was measured (0.4.5 PC 1 kept 15 m; Codex: a
                      -- result kept 7 m on (108.6 m) let a bold start into a new crest's shadow a fresh scan cut
                      -- at 46.9 m. The scan is done in time instead: SIGHT_RAYS_MAX)
M.SIGHT_RAYS_MAX = 3  -- the rays a call at most this many times style.sightRays: sightStep casts more at speed and
                      -- at a low frame rate, so that a scan's grid is done within SIGHT_MOVE / 2 of travel and
                      -- SIGHT_AGE / 2 (a new scan starts at half of either: the result in force holds until it is
                      -- done; a 600 m scan at 40 m/s and 41 fps: 16 rays, 3 frames, 2.9 m)
-- m: sightOk's default tolerance. 0: sightStep's result is already the
-- farthest target a ray proved clear (the bisected edge, at most step / 2^
-- SIGHT_BISECT short of the first blocked one), and less the car's travel;
-- any tolerance accepts a need past what was proved (the old 5 m, from the
-- grid's rounding d - step / 2, let sight 100 pass a need of 104; Codex P3
-- review #2).
M.SIGHT_TOL = 0
M.SIGHT_HYST = 10     -- m: sightOk's opts.margin for a pass's start (fearless_vown passSightStart, fearless/watch):
                      -- the need's drift between rounds (PC 5: +0.16 m in 0.65 s) and the sight's fall over a kept
                      -- result while the passed car's return point moves on (vL 16 m/s x ~0.4 s)
-- oncFree's off-road crossing cars (0.4.6 D1, Earth 10:23:44: two cars on side roads 41-102 m beside the
-- road, class "crossing", held the bold sight): one whose body is farther than ONC_OFF_PAD beyond the road's
-- edge joins it no sooner than its gap beyond that over its sideways speed; it counts as an oncoming car that
-- much farther away (farOff; M.check still predicts it against the pass's interval, as every tracked car)
M.ONC_OFF_PAD = 10    -- m
-- stopped's time under SLOW_V: 10 samples at vtraffic's 10 Hz, so neither one slow sample nor a car braking through
-- 2.5 m/s at a junction stands; from rest at 3 m/s^2 a car is over SLOW_V within ~1 s, ~1.3 m on (and counts again)
M.STOPPED_S = 1       -- s
M.CREST_MIN = 1       -- m: path samples nearer the eye play no part in the crest check
M.COMMIT_DT = 0.1     -- s: sightNeed's scan for the point of no return
M.TRACK_RANGE = 400   -- m: style.trackRange's default (needFits)
M.PIC_AGE = 0.5       -- s: sightOk's "trust" wants a traffic sample this recent (vtraffic samples at
                      -- 10 Hz: five missed or failed samples refuse it; the tracks age out at LOST_S 1 s)
M.SPAWN_V0 = 13       -- m/s: sightNeedSpawn's start for a style without spawnV0 ...
M.SPAWN_PAD = 10      -- m: sightNeedSpawn's pad for a style without spawnPad (0.4.5 PC 2, the shadow drives: the
                      -- respawned car's meeting point beyond the pass; sightNeed keeps passMargin)
M.BOLD_A = 0.8 * 0.95 * 9.81 -- m/s^2: boldNeed's braking at most: the guard's stop, fearless_vown stopCap's
                      -- emergency share 0.8 x mu_game 0.95 x g on a mu 1 surface (the shadow verdict's, which
                      -- knows no stopCap); live, a weaker stopCap (brakes' heat, a low-grip surface) lowers it
M.GRAVITY = 9.81      -- m/s^2 (boldNeed's pull downhill)
M.BOLD_A_MIN = 0.5    -- m/s^2: boldNeed's braking left downhill at least, else no stop (huge: never bold)
M.BOLD_VIEW_T = 1.6   -- s: boldNeed's view time for a style without boldViewT (style.lua)
M.BOLD_SHARE = 0.1    -- boldFloor's share of needSpawn for a style without boldSightShare (style.lua)
M.SPAWN_A = 3         -- m/s^2: ... and spawnA: the cautious envelope of the measured respawns (style.lua;
                      -- fearless itself sets the bold spawnV0 0.5)

local min, max, sqrt, ceil, floor, huge, abs = math.min, math.max, math.sqrt, math.ceil, math.floor, math.huge, math.abs

local function finite(x) return type(x) == "number" and x == x and x > -huge and x < huge end

local function hwOf(p) return finite(p.hw) and p.hw > 0 and p.hw or M.HW_DEFAULT end

-- The divider on sample p (right-positive from the road's centre), or nil
-- for a one-way sample (no oncoming lanes).
local function dividerOf(p, rhd)
  local lf, lb, hw = p.lf, p.lb, hwOf(p)
  if type(lb) == "number" and lb <= 0 then return nil end
  local div = LANES.divider(lf, lb, hw, rhd)
  if div then return div end
  if type(lf) == "number" and lf <= 0 then return rhd and -hw or hw end -- no own lane: all oncoming
  return 0 -- no lane data: the centre
end

-- How far the body on sample p stays on its own side of the divider (< 0:
-- across it by RES_PAD), nil on a one-way sample.
local function margin(p, half, rhd)
  local div = dividerOf(p, rhd)
  if not div then return nil end
  local dev = finite(p.dev) and p.dev or 0
  if rhd then return div - (dev + half + M.RES_PAD) end
  return (dev - half - M.RES_PAD) - div
end

function M.interval(path, ego, opts)
  opts = type(opts) == "table" and opts or {}
  if type(path) ~= "table" or type(path.pts) ~= "table" or type(ego) ~= "table" then return nil end
  local half = finite(ego.halfWidth) and ego.halfWidth
    or (type(ego.dims) == "table" and finite(ego.dims.halfWidth) and ego.dims.halfWidth) or 0.95
  local rhd = opts.rhd == true
  local from = finite(opts.from) and opts.from or (finite(ego.s) and ego.s or 0)
  local to = finite(opts.to) and opts.to or path.length
  local at = finite(opts.at) and opts.at or nil
  local s0, s1, prev = nil, nil, nil -- prev = {s, m, inside} of the sample before
  for _, p in ipairs(path.pts) do
    if p.s > to + 1e-9 then break end
    if p.s >= from - 1e-9 then
      local m = margin(p, half, rhd)
      local inside = m ~= nil and m < 0
      if inside then
        if not (prev and prev.inside) then
          -- it enters here: where the margin crosses 0 (the car's place when already across)
          local sIn = from
          if prev and prev.m and p.s > prev.s then sIn = prev.s + (p.s - prev.s) * prev.m / (prev.m - m) end
          if s0 and sIn - s1 > M.JOIN then
            if not (at and s1 < at) then break end
            s0 = nil -- a stretch before opts.at: the next one
          end
          s0 = s0 or sIn
        end
        s1 = p.s
      elseif prev and prev.inside and m and p.s > prev.s then
        s1 = prev.s + (p.s - prev.s) * prev.m / (prev.m - m) -- it leaves here
      end
      prev = {s = p.s, m = m, inside = inside}
    end
  end
  if not s0 or (at and s1 < at) then return nil end
  return s0, s1, {s0 = s0, s1 = s1, path = path}
end

local function dimsOf(ego)
  local d = type(ego.dims) == "table" and ego.dims or {}
  return {front = finite(d.front) and d.front or 3.6, rear = finite(d.rear) and d.rear or 1,
    halfWidth = finite(d.halfWidth) and d.halfWidth or 0.95}
end

function M.times(path, prof, ego, iv)
  local dims = dimsOf(ego)
  local planned, info = GD.egoTrack(path, prof, ego.s, ego.v, dims, M.MAX_T)
  return info.tOf(iv.s0 - dims.front), info.tOf(iv.s1 + dims.rear), planned, info, dims
end

function M.check(T, path, prof, ego, iv, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(iv) ~= "table" or not (finite(iv.s0) and finite(iv.s1)) then return true end
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table" then
    return true
  end
  local tIn, tOut, planned, info, dims = M.times(path, prof, ego, iv)
  if tIn == huge then return true end -- the car never reaches the interval
  if tOut == huge then return false, "oncoming", nil end
  local t1 = tOut + (style.reserveTail or 2)
  local tLast = min(info.tOf(iv.s1 - dims.front), tOut)
  local frozen = {}
  do
    local b = planned(tLast)
    frozen.x, frozen.y, frozen.z, frozen.yaw, frozen.hl, frozen.hw = b.x, b.y, b.z, b.yaw, b.hl, b.hw
  end
  local function still() return frozen end
  local b0 = planned(0)
  local x0, y0, hl0 = b0.x, b0.y, b0.hl
  local reachOwn = iv.s1 - ego.s + dims.front + dims.rear
  local pOpts, pStill = {lat0 = style.guardLat0}, {lat0 = style.guardLat0, latRate = 0}
  local sOpts = {pad = opts.pad or 0}
  -- an oncoming car beside the body over the divider keeps the pass line's
  -- side gap (a parked car's pass is validated here only: no pass line
  -- check before it, and a bare no-overlap let a swerve begun while one
  -- was still alongside meet it at 0.65 m, integration test at 68 fps)
  local onOpts = {pad = max(sOpts.pad, style.oncomingGap or 0)}
  local buf = {}
  local bestT, bestId = nil, nil
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    -- a rejected velocity (fearless/traffic tr.velBad, a respawn's teleport
    -- frame): its speed is unknown. A car facing us (or of an unknown
    -- heading or class) that could reach the pass at any speed up to V_MAX
    -- refuses it until a valid sample (a 200 m/s first sample read as 0, then
    -- at vAssume, let a pass commit that a slower true speed met in its
    -- zone, Codex 5e/5f #1); one facing away stands
    if tr.velBad and cls ~= "behind" and cls ~= "off" and not (type(opts.skip) == "table" and opts.skip[id]) then
      -- (a heading never measured, tr.dirBad: a default, and so its class,
      -- is no heading; re-review 3 of 5e/5f #1)
      if cls == nil or tr.dirBad or not finite(tr.cosPsi) or tr.cosPsi < 0 then
        local dx, dy = (tr.x or x0) - x0, (tr.y or y0) - y0
        local reach = reachOwn + TR.V_MAX * t1 + M.PRUNE_M + hl0 + (tr.len or 0) / 2
        if dx * dx + dy * dy <= reach * reach then return false, "unknown", id end
      end
      tr = setmetatable({speed = 0, myaw = tr.byaw}, {__index = tr})
    end
    if cls and cls ~= "behind" and cls ~= "off" and not (type(opts.skip) == "table" and opts.skip[id]) then
      local dx, dy = tr.x - x0, tr.y - y0
      local reach = reachOwn + (tr.speed or 0) * t1 + M.PRUNE_M + hl0 + (tr.len or 0) / 2
      if dx * dx + dy * dy <= reach * reach then
        local age = (finite(now) and finite(tr.t)) and max(0, now - tr.t) or 0
        local po = (tr.speed or 0) < TR.STILL_V and pStill or pOpts
        local function other(t) return TR.predict(T, tr, t + age, buf, po) end
        -- (a stopped car, M.stopped, keeps oncomingGap too: 0.4.7 pass-047)
        local tc = tOut > tIn and TR.sweep(planned, other, tIn, tOut, (cls == "oncoming" or M.stopped(tr)) and onOpts
          or sOpts) or nil
        if not tc and t1 > tLast then tc = TR.sweep(still, other, tLast, t1, sOpts) end
        if tc and (not bestT or tc < bestT) then bestT, bestId = tc, id end
      end
    end
  end
  if bestT then return false, M.stopped(T.tracks[bestId]) and "stopped" or "oncoming", bestId end
  return true
end

-- The time on the profile from which the manoeuvre can no longer be given
-- up (sightNeed's opts): the divider's crossing (tIn), or earlier the first
-- moment the stop before opts.stopS (the front's line) no longer fits (at
-- opts.stopA after opts.delay: fearless_vown reserveStep's point of no
-- return), scanned every COMMIT_DT s (the sample before: the earlier time).
local function commitTime(info, ego, dims, tIn, opts)
  if tIn == huge or tIn <= 0 then return tIn == huge and 0 or tIn end
  local stopS, a = opts.stopS, opts.stopA
  if not (finite(stopS) and finite(a) and a > 0) then return tIn end
  local delay = finite(opts.delay) and max(opts.delay, 0) or 0
  local h = 0.01
  local sOf = info.sOf
  local function late(t)
    local s = sOf(t)
    local v = max(0, (sOf(t + h) - s) / h)
    local room = stopS - (s + dims.front) - v * delay
    return v * v > 2 * a * max(room, 0)
  end
  if late(0) then return 0 end
  local t = 0
  while t < tIn do
    local tn = min(tIn, t + M.COMMIT_DT)
    if late(tn) then return t end
    t = tn
  end
  return tIn
end

function M.needFits(need, style)
  style = type(style) == "table" and style or {}
  return finite(need) and need <= (style.trackRange or M.TRACK_RANGE)
end

function M.boldFits(needSpawn, hardMin, div, style, still, sightScale)
  style = type(style) == "table" and style or {}
  local floor0 = M.boldFloor(needSpawn, style, still)
  if not (style.sightTrust == true and floor0 and finite(hardMin) and finite(div)) then return false, nil end
  local k = sightScale or 1
  local nb = max(floor0 * k, hardMin * k, div)
  return nb <= (style.trackRange or M.TRACK_RANGE), nb
end

-- The need's parts: the stretch to s1 and the unseen car's time (nil: never
-- out of the lane, the need is huge); third, the timing: {tIn, tOut, tC (the
-- commitment, 0 without opts.commit), info (guard egoTrack's)}.
local function needParts(iv, ego, prof, opts)
  opts = type(opts) == "table" and opts or {}
  if type(iv) ~= "table" or not (finite(iv.s1) and type(iv.path) == "table") then return nil end
  local tIn, tOut, _, info, dims = M.times(iv.path, prof, ego, iv)
  if tOut == huge then return nil end
  -- the unseen oncoming car's time counts from the commitment (opts.commit):
  -- until then the caller checks the reservation and the sight again at
  -- every observation and gives the manoeuvre up on a failure (fearless_vown
  -- passStep before the divider, reserveStep before its point of no
  -- return), so a car beyond the sight now is seen by then or the
  -- manoeuvre ends (senior decision 3, 24.11.)
  local tC = opts.commit and commitTime(info, ego, dims, tIn, opts) or 0
  return max(0, iv.s1 - ego.s), max(0, tOut - tC), {tIn = tIn, tOut = tOut, tC = tC, info = info}
end

M.NEED_INFO_N = 40    -- needInfo's samples of the profile's speed over [tIn, tOut]

-- The need's parts for the log (0.4.7 pass-047 2; sightNeed's and
-- sightNeedSpawn's inputs, the same opts): {tIn (s: the own front at iv.s0),
-- tOut (s: the own rear past iv.s1), tC (s: the commitment, sightNeed's
-- unseen car counts tOut - tC), s1 (m: iv.s1 beyond ego.s, the need's
-- stretch), vE (m/s: the profile's speed at tOut), vMin (m/s: its least over
-- [tIn, tOut], NEED_INFO_N + 1 samples)} or nil (no interval, never out of
-- the lane). need = s1 + vAssume (tOut - tC) + passMargin.
function M.needInfo(iv, ego, prof, opts)
  local d, _, p = needParts(iv, ego, prof, opts)
  if not d then return nil end
  local vOf = p.info and p.info.vOf
  local vE, vMin = nil, nil
  if type(vOf) == "function" then
    vE = vOf(p.tOut)
    local t0, t1 = min(p.tIn, p.tOut), p.tOut
    for k = 0, M.NEED_INFO_N do
      local v = vOf(t0 + (t1 - t0) * k / M.NEED_INFO_N)
      if finite(v) and (not vMin or v < vMin) then vMin = v end
    end
  end
  return {tIn = p.tIn, tOut = p.tOut, tC = p.tC, s1 = d, vE = finite(vE) and vE or nil, vMin = vMin}
end

-- needInfo's table for a log record: its numbers to 0.01, nil without one.
function M.needLog(np)
  if type(np) ~= "table" then return nil end
  local out = {}
  for _, key in ipairs({"tIn", "tOut", "tC", "s1", "vE", "vMin"}) do
    local x = np[key]
    if finite(x) then out[key] = floor(x * 100 + 0.5) / 100 end
  end
  return out
end

function M.sightNeed(iv, ego, prof, style, opts)
  style = type(style) == "table" and style or {}
  -- no cap at trackRange: a capped need would accept a reservation whose
  -- oncoming car can still be beyond the tracking's reach (Codex 0.4.0 #5)
  local d, t = needParts(iv, ego, prof, opts)
  if not d then return huge end
  return d + (style.vAssume or 25) * t + (style.passMargin or 30)
end

function M.spawnTravel(t, style)
  style = type(style) == "table" and style or {}
  local vMax = style.vAssume or 25
  local v0 = min(finite(style.spawnV0) and max(style.spawnV0, 0) or M.SPAWN_V0, vMax)
  local a = finite(style.spawnA) and style.spawnA > 0 and style.spawnA or M.SPAWN_A
  t = max(t or 0, 0)
  local tA = (vMax - v0) / a
  if t <= tA then return v0 * t + a * t * t / 2 end
  return v0 * tA + a * tA * tA / 2 + vMax * (t - tA)
end

-- 0.4.3 5f: the tracking (GE, every car within trackRange, through walls)
-- knows every real oncoming car; the one it cannot know is a car the game
-- respawns hidden ahead (BeamNG traffic, case C/D: 135-200 m ahead) after
-- the last check, so it starts at the sight's limit, not at vAssume
function M.spawnPad(style)
  style = type(style) == "table" and style or {}
  local pad = finite(style.spawnPad) and max(style.spawnPad, 0) or M.SPAWN_PAD
  -- (never above sightNeed's pad: sightNeedSpawn <= sightNeed)
  return min(pad, style.passMargin or 30)
end

function M.sightNeedSpawn(iv, ego, prof, style, opts)
  style = type(style) == "table" and style or {}
  local d, t = needParts(iv, ego, prof, opts)
  if not d then return huge end
  local pad = type(opts) == "table" and finite(opts.pad) and min(max(opts.pad, 0), style.passMargin or 30)
    or M.spawnPad(style)
  return d + min(M.spawnTravel(t, style), (style.vAssume or 25) * t) + pad
end

function M.boldFloor(needSpawn, style, still)
  style = type(style) == "table" and style or {}
  if not (finite(needSpawn) and finite(style.boldSightSlack)) then return nil end
  local slack = style.boldSightSlack
  if still == true and finite(style.boldSightSlackStill) then
    return needSpawn - max(min(slack, style.boldSightSlackStill), 0)
  end
  -- (0.4.8 N1: a long pass's need, a platoon or a small speed advantage, scaled: share x needSpawn when less)
  local share = finite(style.boldSightShare) and max(style.boldSightShare, 0) or M.BOLD_SHARE
  return min(needSpawn - max(slack, 0), share * needSpawn)
end

-- (0.4.5 PC 3; 0.4.8 N1) the hard minimum: the sight is measured from ego.s,
-- the own front is dims.front ahead of it. The bold sight asks the stretch
-- the car covers in its view time (style.boldViewT, the customer's clean
-- passes: 86 m at 35 m/s with the start's margin) at its current speed,
-- after its reaction (REACT + obsDelay) and minGap; not the stop from
-- the pass's peak (0.4.5-0.4.8 fix I: 100-135 m at 33-41 m/s held 5 of his
-- clean passes, 86-122 m of sight). Every round before the divider asks it
-- again at the speed then, so a car at the seen edge is met at least the
-- view time later; the guard / evader take one there (crashes the customer
-- accepts, 30.11.: "Kolariin paatyneet ohitukset voi jattaa pois laskuista").
-- The view time is the level road's at BOLD_A: a weaker stopCap or a descent
-- lengthens it by BOLD_A / their braking (a low-grip road, hot brakes).
function M.boldNeed(iv, ego, prof, style, opts)
  style = type(style) == "table" and style or {}
  opts = type(opts) == "table" and opts or {}
  if type(iv) ~= "table" or not (finite(iv.s0) and finite(iv.s1) and type(iv.path) == "table")
    or type(ego) ~= "table" or not finite(ego.s) then
    return nil
  end
  local _, tOut, _, info, dims = M.times(iv.path, prof, ego, iv)
  if tOut == huge then return nil end
  -- (the current speed; the profile's peak vMax for the log only)
  local vC = finite(ego.v) and max(ego.v, 0) or 0
  local sOf, h = info.sOf, 0.01
  local vMax, t = vC, 0
  while true do
    vMax = max(vMax, (sOf(t + h) - sOf(t)) / h)
    if t >= tOut then break end
    t = min(tOut, t + M.COMMIT_DT)
  end
  local a0 = finite(opts.stopA) and opts.stopA > 0 and min(opts.stopA, M.BOLD_A) or M.BOLD_A
  local delay = GD.REACT + (style.obsDelay or 0)
  local view = finite(style.boldViewT) and max(style.boldViewT, 0) or M.BOLD_VIEW_T
  local reach = dims.front + vC * delay + (style.minGap or 4)
  -- (0.4.5 PC fix 2) the steepest descent over the stretch ego.s .. ego.s + hardMin (a climb gives no
  -- credit); the stretch grows with the pull, so again until it holds (it only grows: a few rounds)
  local pts = iv.path.pts or {}
  local lo, hardMin = 0, reach + vC * view * M.BOLD_A / a0
  for _ = 1, 8 do
    local lo2, sEnd = lo, ego.s + hardMin
    for i = 1, #pts do
      local p, q = pts[i], pts[i + 1]
      if p.s > sEnd then break end
      if (not q or q.s >= ego.s) and finite(p.grade) and p.grade < lo2 then lo2 = p.grade end
    end
    if lo2 >= lo then return hardMin, iv.s0 - ego.s, vMax, lo end
    lo = lo2
    local a = a0 + M.GRAVITY * lo
    -- (a descent the brakes cannot hold the car on: no stop at all, never bold)
    if a <= M.BOLD_A_MIN then break end
    hardMin = reach + vC * view * M.BOLD_A / a
  end
  -- (or a descent still steepening after 8 rounds: no bold on it)
  return huge, iv.s0 - ego.s, vMax, lo
end

-- A crossing car off the road (fearless/traffic tr.onRoad false), its speed
-- and heading known, that cannot be an oncoming car within need: it reaches
-- the road (ONC_OFF_PAD from its edge) no sooner than tJoin = (gap -
-- ONC_OFF_PAD) / its sideways speed (any direction; none: never), so it
-- counts as an oncoming car at ds + vO x tJoin, vO = max(its speed, vA) (the
-- speed sightNeed assumes for an unseen oncoming car), beyond need (0.4.6
-- D1; Codex review B of 0.4.6: the fixed ONC_JOIN_T exempted a car 60 m off
-- heading at the road at 15 m/s, on it in ~3 s, an oncoming car met mid-pass
-- if it turns our way). (Codex re-check of 0.4.6, B2') while it reaches the
-- road it also comes vAlong x tJoin nearer along it (vAlong = its speed's
-- component along the road against the own direction, >= 0: one moving our
-- way along the road ahead; one moving away gets no credit, 0), so it counts
-- at ds - vAlong x tJoin + vO x tJoin (a car 45 m off at 25 m/s approaching
-- diagonally passed the bold gate and M.check: it turned into the oncoming
-- lane and touched mid-pass at 5.84 s).
local function farOff(tr, need, vA)
  local pr = tr.pr
  if tr.class ~= "crossing" or tr.onRoad ~= false or tr.velBad or tr.dirBad or type(pr) ~= "table"
    or not (finite(pr.d) and finite(pr.hw) and finite(tr.ds) and finite(tr.speed) and finite(tr.dpsi)) then
    return false
  end
  local vLat = abs(tr.speed * math.sin(tr.dpsi))
  local gap = abs(pr.d) - pr.hw - (finite(tr.wid) and tr.wid or 0) / 2 - M.ONC_OFF_PAD
  if gap <= 0 then return false end
  if vLat < 1e-6 then return true end
  local tJoin = gap / vLat
  local vAlong = max(0, -tr.speed * math.cos(tr.dpsi))
  return tr.ds + (max(tr.speed, vA) - vAlong) * tJoin > need
end

function M.stopped(tr)
  if type(tr) ~= "table" or tr.velBad or tr.dirBad or not (tr.class == "oncoming" or tr.class == "crossing") then
    return false
  end
  return finite(tr.speed) and tr.speed < TR.SLOW_V and finite(tr.slowFor) and tr.slowFor >= M.STOPPED_S
end

function M.oncFree(T, need, skip, style)
  if type(T) ~= "table" or type(T.tracks) ~= "table" or not finite(need) then return false end
  local vA = type(style) == "table" and finite(style.vAssume) and style.vAssume or 25
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    local near = cls ~= "behind" and cls ~= "off" and not (type(skip) == "table" and skip[id])
      and not farOff(tr, need, vA)
    -- (0.4.7 pass-047: a tracked oncoming car is M.check's and validate's, not the bold sight's)
    local facing = cls == "crossing" or cls == nil or tr.velBad or tr.dirBad
    if near and cls == "oncoming" and not finite(tr.ds) then return false end
    if near and facing and not M.stopped(tr) and not (finite(tr.ds) and tr.ds > need) then return false end
  end
  return true
end

function M.sightOk(sight, need, needSpawn, style, opts)
  style = type(style) == "table" and style or {}
  opts = type(opts) == "table" and opts or {}
  local m = finite(opts.margin) and max(opts.margin, 0) or 0
  if not (finite(sight) and finite(need)) then return nil end
  local tol = finite(opts.tol) and opts.tol or M.SIGHT_TOL
  local k = opts.sightScale or 1
  local fits = M.needFits(need * k + m, style)
  if fits and sight >= need * k + m - tol then return "seen" end
  local pic = finite(opts.picAge) and opts.picAge <= M.PIC_AGE and not opts.picBad
  if fits and style.sightTrust == true and pic and finite(needSpawn) and sight >= needSpawn * k + m - tol then
    return "trust"
  end
  -- (the bold sight also past needFits: 0.4.7 pass-047 3, below)
  if M.boldWhy(sight, needSpawn, style, opts) == nil then return "bold" end
  return nil
end

-- The bold sight's verdict (sightOk's "bold" branch, same opts): nil when it
-- holds, else the first condition that fails, for the log (0.4.8 fix I):
-- "off" (not considered: no style.sightTrust, no slack, no needSpawn or no
-- opts.bold with min and div), "free" (a crossing car or bad track over the
-- reach), "pic" (stale or bad picture), "floor" (sight under boldFloor +
-- margin), "hardMin" (under the hard minimum + margin), "div" (not past the
-- divider's crossing + margin); second return the floor.
function M.boldWhy(sight, needSpawn, style, opts)
  style = type(style) == "table" and style or {}
  opts = type(opts) == "table" and opts or {}
  local b = opts.bold
  local floor0 = M.boldFloor(needSpawn, style, type(b) == "table" and b.still == true)
  local k = opts.sightScale or 1
  if floor0 then floor0 = floor0 * k end
  if not (style.sightTrust == true and floor0 and type(b) == "table" and finite(b.min) and finite(b.div)
    and finite(sight)) then
    return "off", floor0
  end
  local m = finite(opts.margin) and max(opts.margin, 0) or 0
  local tol = finite(opts.tol) and opts.tol or M.SIGHT_TOL
  if b.free ~= true then return "free", floor0 end
  if not (finite(opts.picAge) and opts.picAge <= M.PIC_AGE and not opts.picBad) then return "pic", floor0 end
  if sight < floor0 + m - tol then return "floor", floor0 end
  if sight < b.min * k + m - tol then return "hardMin", floor0 end
  if not (sight > b.div + m) then return "div", floor0 end
  return nil, floor0
end

-- Sight ------------------------------------------------------------------------------------------

-- The sample before s (its lanes), and the path's offset from the route at s.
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

-- The sight target at s: SIGHT_TARGET above the oncoming lane's centre.
local function targetAt(path, s, rhd)
  local p = P.pointAt(path, s)
  local a, dev = sampleAt(path, s)
  local hw = finite(p.hw) and p.hw > 0 and p.hw or M.HW_DEFAULT
  local div = dividerOf({lf = a.lf, lb = a.lb, hw = hw}, rhd) or 0
  local edge = rhd and hw or -hw
  local off = (div + edge) / 2 - dev -- from the path's point
  return p.x + off * p.ty, p.y - off * p.tx, (p.z or 0) + M.SIGHT_TARGET
end

-- Does the path's surface hide the target at s (height bz) from the eye?
-- The steepest rise of the samples between the eye and s, seen from the
-- eye along the path (a state k, slope, kc of the samples before an
-- earlier target, carried on: the targets come in order), at or above the
-- target's: the line of sight runs below the surface (a crest). On a flat
-- or evenly sloped path never (the target stands above it). Returns
-- hidden and the state past s (kc = the steepest sample's index).
local function crest(sc, k, slope, kc, s, bz)
  local de = s - sc.se
  local pts = sc.path.pts
  while k <= #pts and pts[k].s < s do
    local p = pts[k]
    local dp = p.s - sc.se
    if dp > M.CREST_MIN then
      local r = ((finite(p.z) and p.z or 0) - sc.ez) / dp
      if r > slope then slope, kc = r, k end
    end
    k = k + 1
  end
  return de > M.CREST_MIN and (bz - sc.ez) / de <= slope, k, slope, kc
end

-- The target d from the scan's start, from the crest state k, slope, kc:
-- its blocker (nil: seen clear) and the crest state past it. A crest's
-- record holds its steepest sample (at) and the line of sight's height
-- above that sample's surface (h); a ray's the hit point (hx, hy, hz) when
-- rayFn gives the hit's distance (sightFinish places it on the path).
local function probe(sc, d, k, slope, kc, rayFn)
  local s = sc.s + d
  local bx, by, bz = targetAt(sc.path, s, sc.rhd)
  local hidden
  hidden, k, slope, kc = crest(sc, k, slope, kc, s, bz)
  if hidden then
    local blk = {d = d, why = "crest"}
    local p = kc and sc.path.pts[kc]
    if p then
      local dp = p.s - sc.se
      blk.at = p.s - sc.s
      blk.h = sc.ez + (bz - sc.ez) * dp / (s - sc.se) - (finite(p.z) and p.z or 0)
    end
    return blk, k, slope, kc
  end
  local blocked, hit = rayFn(sc.ex, sc.ey, sc.ez, bx, by, bz)
  if not blocked then return nil, k, slope, kc end
  local blk = {d = d, why = "ray"}
  local dx, dy, dz = bx - sc.ex, by - sc.ey, bz - sc.ez
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  if finite(hit) and len > 1e-6 then
    local f = min(len, max(0, hit)) / len
    blk.hx, blk.hy, blk.hz, blk.f = sc.ex + dx * f, sc.ey + dy * f, sc.ez + dz * f, f
  end
  return blk, k, slope, kc
end

-- The blocker's record kept with a result: a ray's hit placed on the path.
local function sightFinish(sc, blk)
  if not blk then return nil end
  local r = {d = blk.d, why = blk.why, at = blk.at, h = blk.h}
  if blk.hx then
    -- (the hint near the target: a later road part passing by is not the foot)
    local q = P.project(sc.path, blk.hx, blk.hy, P.pointAt(sc.path, sc.s + blk.d * (blk.f or 1)).i, blk.hz)
    local p = P.pointAt(sc.path, q.s)
    r.at, r.lat, r.h = q.s - sc.s, q.lat, blk.hz - (finite(p.z) and p.z or 0)
  end
  return r
end

function M.sightNew() return {} end

-- The car's travel since result or scan S began (here: the path's point at
-- ego.s): along the path where S is of the same path (its arc length is 3D,
-- as the result's distances are), else the 3D chord; at least the chord
-- (Codex P3 review #5: the XY chord on a hill left 96 m for a true 95.5).
local function moved(S, here, path, s)
  local dx, dy, dz = here.x - S.x, here.y - S.y, (here.z or 0) - (S.z or 0)
  local d = sqrt(dx * dx + dy * dy + dz * dz)
  if S.path == path and finite(S.s) and finite(s) then d = max(d, abs(s - S.s)) end
  return d
end

-- Whether result or scan r (its path, s, rhd), over len m of what it saw
-- from r.s, holds for path: the same path, or each of SIGHT_GEOM_N targets
-- on r.path within SIGHT_GEOM of path's own target at its foot there (a
-- target past path's end lies off it). The path it held for is kept.
local function sameRoad(r, path, len)
  if r.path == path or r.okPath == path then return true end
  if type(r.path) ~= "table" then return false end
  local n = M.SIGHT_GEOM_N
  for j = 1, n do
    local ax, ay, az = targetAt(r.path, r.s + len * j / n, r.rhd)
    local q = P.project(path, ax, ay, nil, az - M.SIGHT_TARGET)
    local bx, by, bz = targetAt(path, q.s, r.rhd)
    local dx, dy, dz = ax - bx, ay - by, az - bz
    if not (dx * dx + dy * dy + dz * dz <= M.SIGHT_GEOM * M.SIGHT_GEOM) then return false end
  end
  r.okPath = path
  return true
end

function M.sightStep(S, path, ego, need, rayFn, style, now, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  if type(S) ~= "table" or type(path) ~= "table" or type(ego) ~= "table" or not finite(ego.s)
    or type(rayFn) ~= "function" or not finite(now) then
    return nil
  end
  -- the rays reach at most the tracking's range (a need beyond it is unknown
  -- to the acceptance anyway: the scan's result stays below it)
  local range = style.trackRange or 400
  need = min(range, need == huge and range or finite(need) and max(0, need) or 0)
  -- ... and the path's end (its points clamp to it: a target past the end
  -- would be the end's, the stretch beyond it unseen, never seen clear)
  local pts = path.pts
  local sEnd = finite(path.length) and path.length or type(pts) == "table" and #pts > 0 and pts[#pts].s
  need = min(need, finite(sEnd) and max(0, sEnd - ego.s) or 0)
  local rhd = opts.rhd == true
  local here = P.pointAt(path, ego.s)
  -- (the last call's travel and time: the rays a call below)
  local lx, hz = S.last, here.z or 0
  local dt, dm = lx and now - lx.t or 0, 0
  if lx then
    local dx, dy, dz = here.x - lx.x, here.y - lx.y, hz - lx.z
    dm = sqrt(dx * dx + dy * dy + dz * dz)
  end
  S.last = {t = now, x = here.x, y = here.y, z = hz}
  -- the result in force (its age and the car's travel since its scan began)
  local res = S.res
  -- (a result for the other side's lane is unknown: its targets were
  -- the other lane's, Codex P3 review #5)
  if res and (now - res.t > M.SIGHT_AGE or moved(res, here, path, ego.s) > M.SIGHT_MOVE
    or res.rhd ~= rhd or not sameRoad(res, path, res.dist)) then
    res, S.res = nil, nil
  end
  local sc = S.scan
  -- (a scan begun longer ago would end in a result already stale; one of
  -- another road casts the rest of its rays at that road's targets)
  -- A scan dropped while it bisects leaves its provisional result (sc.lo,
  -- published when it found its first blocked sample) in S.res, under the
  -- result's own checks above: a scan whose bisection could not finish in
  -- time still gives its conservative edge (Codex P3 review #3: at 24 m/s a
  -- 600 m scan blocked at its 48th sample never returned).
  if sc and (now - sc.t > M.SIGHT_AGE or moved(sc, here, path, ego.s) > M.SIGHT_MOVE
    or sc.rhd ~= rhd or not sameRoad(sc, path, sc.need)) then
    sc = nil
  end
  local fresh = res and not res.prov and now - res.t <= M.SIGHT_AGE / 2
    and moved(res, here, path, ego.s) <= M.SIGHT_MOVE / 2
    and (res.dist < res.need or res.need >= need - 1e-6)
  if not sc and not fresh then
    local step = max(M.SIGHT_STEP, need / M.SIGHT_SAMPLES)
    local front = finite(ego.front) and ego.front or 3.6
    local eye = P.pointAt(path, ego.s + front / 2)
    sc = {t = now, x = here.x, y = here.y, z = here.z or 0, s = ego.s, need = need, step = step, n = ceil(need / step - 1e-9),
      i = 0, path = path, rhd = rhd, ex = eye.x, ey = eye.y, ez = (eye.z or 0) + M.SIGHT_EYE,
      se = ego.s + front / 2, k = 1, slope = -huge}
  end
  S.scan = sc
  if sc then
    local base = max(1, floor(style.sightRays or 8))
    -- (0.4.5 PC fix 1) the grid done within the frames left before the
    -- result in force goes: ceil(SIGHT_MOVE / 2 / the last call's travel),
    -- ceil(SIGHT_AGE / 2 / its time); a call after a gap (pause) or the
    -- first keeps base. Why: the scan starts (call 0) with the result in
    -- force at most SIGHT_MOVE / 2 + dm moved; it is kept through call F - 2
    -- (at most SIGHT_MOVE / 2 + (F - 1) dm <= SIGHT_MOVE moved) and the grid's
    -- last ray falls on call F - 1, which sets the new one (a blocked sample
    -- sets its provisional edge at once). The same for the age.
    local frames = huge
    if dt > 0 and dt <= M.SIGHT_AGE then
      frames = ceil(M.SIGHT_AGE / 2 / dt - 1e-9)
      if dm > 1e-6 then frames = min(frames, ceil(M.SIGHT_MOVE / 2 / dm - 1e-9)) end
    end
    local prefix = finite(opts.minClear) and ceil(min(sc.need, opts.minClear) / sc.step) - sc.i or 0
    local rays = min(base * M.SIGHT_RAYS_MAX, max(base, prefix, ceil(sc.n / max(frames, 1) - 1e-9)))
    -- the samples until the first blocked one (sc.hi), then the halves
    -- between the last clear (sc.lo, its crest state kLo ..) and the
    -- nearest blocked target (sc.blk)
    while rays > 0 and (sc.hi and sc.bis > 0 or not sc.hi and sc.i < sc.n) do
      rays = rays - 1
      if sc.hi then
        local mid = (sc.lo + sc.hi) / 2
        local blk, k, slope, kc = probe(sc, mid, sc.kLo, sc.slopeLo, sc.kcLo, rayFn)
        -- (lo moves only to a target probed clear below every blocked one
        -- probed, hi = the nearest blocked: lo < hi, so the result never
        -- passes a blocked target this scan saw; a window hidden between
        -- two probes stays unseen, as between two grid samples, Codex P3
        -- review #4)
        if blk then
          sc.hi, sc.blk = mid, blk
        else
          sc.lo, sc.kLo, sc.slopeLo, sc.kcLo = mid, k, slope, kc
          if S.res and S.res.prov then S.res.dist = max(0, sc.lo) end
        end
        sc.bis = sc.bis - 1
      else
        sc.i = sc.i + 1
        -- (the last target is the need itself: ceil's tolerance may end the
        -- grid a hair short of it, Codex P3 review #6)
        local d = sc.i >= sc.n and sc.need or min(sc.i * sc.step, sc.need)
        local blk, k, slope, kc = probe(sc, d, sc.k, sc.slope, sc.kc, rayFn)
        if blk then
          sc.lo, sc.hi, sc.blk, sc.bis = (sc.i - 1) * sc.step, d, blk, M.SIGHT_BISECT
          sc.kLo, sc.slopeLo, sc.kcLo = sc.k, sc.slope, sc.kc
          -- the result in force is at once at most what this scan proved (the
          -- last clear sample), refined as the bisection goes: an older
          -- result is never returned past a blocked target (Codex P3 review #1)
          S.res = {t = sc.t, x = sc.x, y = sc.y, z = sc.z, need = sc.need, dist = max(0, sc.lo), path = sc.path,
            s = sc.s, rhd = sc.rhd, okPath = sc.okPath, prov = true, scan = sc}
          res = S.res
        else
          sc.k, sc.slope, sc.kc = k, slope, kc
        end
      end
    end
    if sc.hi and sc.bis <= 0 or not sc.hi and sc.i >= sc.n then
      S.res = {t = sc.t, x = sc.x, y = sc.y, z = sc.z, need = sc.need, dist = sc.hi and max(0, sc.lo) or sc.need,
        path = sc.path, s = sc.s, rhd = sc.rhd, okPath = sc.okPath, blk = sightFinish(sc, sc.hi and sc.blk)}
      S.scan = nil
      res = S.res
    end
  end
  if not res then
    -- The completed result still drives pass decisions. The lane gate can
    -- already use the uninterrupted prefix of the current scan.
    local clear = sc and min(sc.need, sc.i * sc.step) - moved(sc, here, path, ego.s)
    return nil, clear and max(0, clear) or nil
  end
  return max(0, res.dist - moved(res, here, path, ego.s))
end

function M.sightBlock(S)
  return type(S) == "table" and S.res and S.res.blk or nil
end

function M.sightRayBefore(S, sight, div)
  local res = S and S.res
  if not res then return false end
  local scan = res.scan
  local block = scan and sightFinish(scan, scan.blk) or res.blk
  return block and block.why == "ray"
    and (not finite(block.at) or block.at - (res.dist - sight) <= div)
end

return M
