-- fearless/learn: the grip-learning observations, pure (no game API;
-- docs/v0.3.5-grip-plan.md 3.2-3.4, 3.9, 4 and 8 task 2). The car-side
-- adapter (fearless_vlearn) gathers one frame's facts into `obs`; L.step
-- answers what this frame shows (state.now = {ax, ay, sign}: this frame's
-- accelerations and grip-loss sign, nil without one; fearless_vprofile's
-- sample, docs/v0.3.7-profiling-plan.md 3.3):
--   * whether the sample is eligible for positive learning (state.cur.lrn:
--     "ok" or the reason it is not, counted in state.skip in seconds);
--   * a steady period that just ended ({kind = "steady", ...}: the
--     acceleration the car held in one direction, its speed bin and surface);
--   * grip loss ({kind = "loss", ...}: a slide, countersteer, understeer, a
--     line error or the brake limiter held for LOSS_S, also on samples that
--     are not eligible);
--   * the early end of a limit search ({kind = "probe_abort", ...}, 8 task 4):
--     while the lateral bin searches (obs.probing), a rear slip angle over
--     ABORT_BETA_DEG or a line error over ABORT_LINE (over ABORT_SAT_LINE
--     while the lateral acceleration saturates under the demand) that keeps
--     growing for ABORT_GROW_S, before the loss thresholds are reached (as a
--     loss, it drops the bend's steady periods: an aborted bend raises
--     nothing).
-- Observations only: nothing here changes a limit (fearless/grip learns from
-- them). A steady carries `probe`: the own AI's bend allowed the search
-- (obs.probeOk) for >= AT_LIMIT_SHARE of the period.
--
-- obs (every field optional unless noted; units SI, angles in rad):
--   u        forward speed (m/s, required)     r      yaw rate (rad/s, any sign)
--   pitch    nose-up angle                       roll   bank angle
--   steer    steering input (-1..1)              beta   slip angle (rear axle or body)
--   slide    countersteer weight (0..1)          latErr lateral error to the path (m)
--   latLimited  the curve limit binds the plan here
--   rNeed    the yaw rate the steering asks for (same sign convention as r)
--   abs      ABS or the brake lock limiter acts   tcs   traction-control coefficient (1 = no cut)
--   absSys   the car's own ABS acts while the own AI brakes. On loose ground a clean
--            ABS episode carries sys = true, which fearless/grip reads as at-limit evidence.
--   gear     gear index                          shifting  a gear change is under way
--   damage   beamstate damage                    contact   L.contact(...) of the wheels
--   demand   {lat, brake, accel} asked (m/s^2)  limit  {lat, brake, accel} the limit A
--   probeOk  the own AI's bend may search (vown)  probing  the lateral bin here searches (grip)
--   src      "own", "game_ai" or "profile"      mu     the game's friction estimate
--                                               (getStaticFrictionCoef; a steady carries its
--                                               period's mean, a loss its onset's, as `mu`)
--   jumpAge  s since the driving path jumped sideways (JUMP_HOLD_S)
--   vPlan    the plan's speed at the car (m/s)  lim    the plan's limiter there (vown limAt)
--   stop     the run's stop reason once it stops (vown; SLIDE_LOST_STOPS)
--   pathLat  the lateral acceleration the driving line itself asks just ahead
--            (vown: max |k| of the path from the car to max(10, 0.5 v) m ahead,
--            times v^2; without the steering's correction, 0.4.3 A1a)
--   lineK    the driving line's signed curvature at the car (1/m, the yaw
--            rate's sign convention; vown VEH.lineK, 0.4.7): the loose
--            bridge's same bend and the slide credit's bend id (without it:
--            the yaw rate's r / u)
-- The own AI's lateral losses (every why, and the slide episodes) carry their
-- onset's aPath (pathLat) and power (true: the plan accelerated hard,
-- demand.accel >= POWER_SHARE * limit.accel, or traction control cut): a
-- slide where the line asked little lateral grip is the throttle's or the
-- steering's, not the tyres' lateral limit (fearless/grip "path_low").
-- The own AI's rear slide is a slide episode (0.4.2 9c, SLIDE_* below): its
-- observations are {kind = "slide", ctl = "ok" | "cost" | "lost", ...} for the
-- log and, when cost or lost, a loss {why = "slide_cost" | "slide_lost"; lost
-- = true for the latter: fearless/grip's safety cut}.
local L = {}

local abs, max, min, sqrt, floor, sin = math.abs, math.max, math.min, math.sqrt, math.floor, math.sin
local rad = math.rad

-- Constants (docs/v0.3.5-grip-plan.md) -------------------------------------------------

L.SPEED_BINS = {15, 30, 50, 80}  -- m/s bin edges: 0-15, 15-30, 30-50, 50-80, 80+ (3.3)
L.STEADY_LAT_S = 1               -- a lateral steady period lasts at least this long (3.4)
L.STEADY_LON_S = 0.5             -- a braking or accelerating one (3.4)
L.LOSS_S = 0.2                   -- grip loss holds this long before it counts (3.4)
L.GAP_S = 0.1                    -- a steady period rides over a lone break this short whose
                                 -- reason is only GAP_REASONS (its samples stay out of the stats)
L.REARM_S = 0.5                  -- after a loss, grip is back once no loss sign shows this long
L.ABS_MIN_SHARE = 0.8            -- an ABS braking loss counts from this share of the plan's braking
                                 -- up (aPlan; fearless/grip skips a lighter one as abs_low, 0.4.3 M)
L.LOSS_REPEAT_S = 0.5            -- a lateral loss that goes on is told again this often (a car
                                 -- running wide in a bend: one loss cuts est by at most 20 %)
L.PENDING_S = 0.5                -- a finished steady period waits this long: a loss or a crash
                                 -- starting within it drops the period (no steady at a slide)
L.DEMAND_RATIO = 0.9             -- at the limit: demand >= 0.9 * A (3.4)
L.AT_LIMIT_SHARE = 0.8           -- a period is at the limit when the demand was there for >= 80 %
                                 -- of its duration and that part alone lasts the period minimum
                                 -- (3.4: a bend's entry, where the demand still builds, does not
                                 -- spoil the period)
L.SHARE_MIN = 0.8                -- positive learning: >= 80 % of the load on one known surface (3.2)
L.SLOPE_MAX_DEG = 5              -- steeper (pitch or bank) is not a flat-road sample (3.4)
L.MIN_SPEED = 3                  -- m/s (3.4)
L.COMBINED_RATIO = 0.3           -- lateral only when |a_x| < 0.3 |a|, longitudinal when |a_y| < 0.3 |a| (3.4)
L.A_MIN = 1.0                    -- m/s^2: under this in both axes the car cruises (nothing to learn)
L.STEADY_BETA_DEG = 4            -- a steady period has a rear slip angle under this (3.4)
L.SLIDE_BETA_DEG = {asphalt = 6, loose = 10} -- grip lost above this (3.4); unknown: asphalt's
L.SLIDE_ON = 0.05                -- countersteer counts as on from this weight (plan.slide)
L.LINE_STEADY = 0.5              -- m: a steady period stays within this of the line (3.4)
L.LINE_LOSS = 1                  -- m: grip lost when off the line by this in a bend at the limit (3.4)
L.YAW_DEV = 0.25                 -- understeer: the yaw rate under (1 - 0.25) of the need (3.4) ...
L.YAW_NEED_MIN = 0.05            -- rad/s ... of a need at least this ...
L.STEER_GROW = 0.02              -- ... while |steering| grew this much over STEADY_WINDOW_S
L.YAW_FOLLOW = 0.02              -- rad/s: and |yaw rate| grew less than this (it did not follow)
L.STEADY_WINDOW_S = 0.3          -- smooth motion over this window (3.4) ...
L.YAW_STEADY_ABS = 0.04          -- rad/s: yaw-rate range within 0.04 + 0.15 |r| ...
L.YAW_STEADY_REL = 0.15
L.STEER_STEADY_ABS = 0.04        -- ... and the steering's within 0.04 + 0.15 |s|
L.STEER_STEADY_REL = 0.15
L.AX_WINDOW_S = 0.2              -- a_x from the speed change over this (3.4)
L.HISTORY_S = 0.4                -- samples kept for the two windows above
L.SHIFT_HOLD_S = 0.3             -- a gear change rejects the samples this long (3.4, 3.9)
L.CRASH_DAMAGE = 50              -- damage rise in one step: a hit (a bump's deformation is ~0-10) ...
L.CRASH_HOLD_S = 2               -- ... rejects the samples this long
L.LOAD_MIN_SHARE = 0.1           -- a wheel carrying less than 0.1 of the mean load is in the air
L.CONTACT_MIN_SHARE = 0.05       -- a surface under this share of the load is not in contact (minSurf)
L.TCS_ON = 0.9                   -- traction control cuts below this coefficient (vown TCS_HOLD)
L.POWER_SHARE = 0.5              -- a loss's onset is a power one from this share of the accel limit asked
-- The search's early abort (3.4): a rear slip angle over ABORT_BETA_DEG or a
-- line error over ABORT_LINE (both under the loss thresholds) that stayed over
-- it for ABORT_GROW_S and grew over that window by at least ABORT_BETA_GROW_DEG
-- / ABORT_LINE_GROW. The window's rise is a derivative filtered over 0.1 s: a
-- lone noisy frame over the threshold, a value that only jumped over it or a
-- value that holds or falls never aborts. The third sign (why "sat", 8 task
-- 4c) is the line error over ABORT_SAT_LINE, grown as the line sign, while
-- the lateral acceleration of the yaw rate (u * r) stays ABORT_SAT under the
-- demand through the window: the tyres saturated. At 0.5 m alone the abort
-- came too late for the recovery to hold an R 70 m bend at ~25 m/s (the line
-- error grew to 1.5-1.9 m at mu x1.0-1.2); a line error of 0.2-0.5 m without
-- the deficit is the steady error of a bend at the limit and does not abort.
L.ABORT_BETA_DEG = 3
L.ABORT_LINE = 0.5               -- m (L.LINE_STEADY)
L.ABORT_GROW_S = 0.1
L.ABORT_BETA_GROW_DEG = 0.1      -- over ABORT_GROW_S: 1 deg/s
L.ABORT_LINE_GROW = 0.02         -- m over ABORT_GROW_S: 0.2 m/s
L.ABORT_SAT = 0.03               -- |a_y| under (1 - 0.03) * the lateral demand
L.ABORT_SAT_LINE = 0.2           -- m (0.25: x1.0's bin 2 still slid to 1.1 m)
L.GRAVITY = 9.81
-- s: after the driving path near the car jumped sideways (obs.jumpAge, the
-- time since; 0.4.2 9a) no lateral grip loss is told and no lateral sample
-- is learned. The jump is a step of the line error the steering answers:
-- the car's swing that follows is the path's, not the road's grip (log
-- 184508: lateral losses 0.2-1.5 s after each jump, est 0.48 -> 0.31).
-- 2 s covers that swing; a slide still going on after it is told then.
-- Braking and accelerating are not held. Counted as skip "path_jump".
L.JUMP_HOLD_S = 2

-- Slide episodes of the own AI (0.4.2 9c, docs/v0.4.2-slide-plan.md 3.1-3.3).
-- A rear slide (the lateral "beta" sign or countersteer) of the own AI is no
-- loss by itself: it opens an episode that is classified. "lost" (at once,
-- when a danger sign shows: a safety cut of est), "cost" (at its end: it
-- slowed the car or came near the danger: a loss as before) or "ok" (nothing
-- to the grip: a controlled slide is no evidence of the limit; the client,
-- 24.11.: "a slide that keeps the car under control is fearless"). The game
-- AI and the profiling moves keep the loss signs (they lack the plan and the
-- countersteer). The thresholds are safety triggers, tuned from game logs.
L.SLIDE_LOST_BETA_DEG = 20       -- lost: the rear slip angle over this (vown LOST_BETA 25 stops the run)
L.SLIDE_GROW_DEG_S = 30          -- lost: the slip angle grew faster than this over SLIDE_GROW_S ...
L.SLIDE_GROW_S = 0.1
L.SLIDE_GROW_MIN_DEG = 8         -- ... while over this (a slide that runs away, not a settling one)
L.SLIDE_LOST_LINE = 1.5          -- m: lost: |line error| over this (towards the road's edge)
L.SLIDE_MAX_S = {asphalt = 2, loose = 3} -- s: lost: an episode longer than this (unknown: asphalt's)
-- On a loose surface (0.4.7, the client 29.11.: a rear-wheel-drive car takes
-- a gravel road with the tyres spinning and a little sideslip, the rally
-- style) the duration alone is no danger: over SLIDE_MAX_S.loose an episode is
-- lost by its duration only with a peak slip angle of SLIDE_NEAR_BETA_DEG or a
-- line error over SLIDE_LOOSE_LINE, or once it outlasts SLIDE_LOOSE_MAX_S. A
-- held power slide otherwise ends ok or cost by its speed deficit (game log
-- 29.11.: 5 of 6 gravel slides lost by "dur" alone at 8-11 deg, line 0.7-1.9 m).
-- Only the lateral classification changes: once such an episode outlasts
-- SLIDE_MAX_S.loose it drops the pending and open steady periods from its
-- onset as the duration loss did (a braking or accelerating observation
-- next to the slide must not count where it did not before). An episode
-- that slides on another known surface class on the way, or whose wheels put
-- SLIDE_OTHER_SHARE of the load on another class (or no known one) for
-- SLIDE_OTHER_S in all, takes the asphalt rule, and a slide credit needs all
-- of the episode on the loose class (the re-review 29.11.: asphalt under 25 %
-- of the load, gravel the main material, and a 3.96 s slide was credited).
-- 20 % is the complement of SHARE_MIN: with that much elsewhere no sample is
-- learned from either; 0.2 s is LOSS_S, a sign's hold (a wheel brushing a
-- patch or the edge for a frame or two is not the episode's ground).
L.SLIDE_LOOSE_LINE = 1.0         -- m
L.SLIDE_LOOSE_MAX_S = 6          -- s
L.SLIDE_OTHER_SHARE = 0.2
L.SLIDE_OTHER_S = 0.2            -- s
-- The slide credit's candidate (0.4.7, fearless/grip decides): an own "ok"
-- episode on a loose surface is told as kind "slide_credit" with its gate
-- values (lim_share = the share of the episode the plan was at the curve
-- limit, cs_max = the peak countersteer weight, tcs_min = the lowest traction
-- control coefficient, bend = the bend's number in the run; rounded for the
-- log, the gates read the raw values in gate = {...}, mu too; hazard: a hit,
-- any stop of the run (SLIDE_LOST_STOPS, ge_stop, ...: obs.stop) or the run's
-- end (L.finish, whatever its reason) during it, the tail included: only an
-- episode that ends while the run drives on is credited; mixed: not all of it
-- on the loose class). The bend follows the road, not the limiter (the review
-- 29.11.: the plan off its curve limit for 1.2 s in one even bend gave two
-- credits) nor the yaw rate (the re-review: the yaw rate falling for 1.2 s in
-- one bend gave two): from the driving line's curvature at the car (obs.lineK;
-- without it the driven path's r / u), a new bend only once it
-- was under CREDIT_BEND_K (straight) or of the other sign for
-- CREDIT_BEND_GAP_S (10-25 m at 10-25 m/s: longer than an S-bend's swing
-- through straight, shorter than a straight between two bends).
L.CREDIT_BEND_GAP_S = 1          -- s
L.CREDIT_BEND_K = 0.004          -- 1/m (a 250 m radius)
L.SLIDE_COST = 0.05              -- cost: the mean speed deficit to the plan over the episode and ...
L.SLIDE_TAIL_S = 1               -- ... this tail after its last sign over this share (it slowed the car)
L.SLIDE_NEAR_BETA_DEG = 15       -- cost: a peak slip angle of at least this (near the danger)
L.SLIDE_VPLAN_MIN = 3            -- m/s: a plan speed under this leaves the deficit unknown (no cost)
local SLIDE_EVIDENCE_S = 0.25    -- s of lateral acceleration up to the slide onset
-- a plan limited by traffic or an obstacle: its deficit tells nothing of the slide
L.SLIDE_LIM_UNKNOWN = {vehicle = true, obstacle = true, cross = true}
-- the run's end reasons that make an open episode lost (L.finish, obs.stop)
L.SLIDE_LOST_STOPS = {lost_control = true, off_road = true, crash = true}
-- Loose surfaces (own AI, 3.3): a 5-6 deg rear slip in a gravel bend is a
-- steady state, not a slide. A steady period allows up to this ...
L.STEADY_BETA_LOOSE_DEG = 6
-- ... when from STEADY_BETA_DEG up the slip angle's range over STEADY_WINDOW_S
-- stays under this (a steady sideslip: a_y = u * r holds). Countersteer is a
-- slide sign there only from STEADY_BETA_LOOSE_DEG or with a slip that moves
-- by this (a recovery's tail stays a slide).
L.STEADY_SLIP_RANGE_DEG = 1
L.ABORT_BETA_LOOSE_DEG = 8       -- the search's abort angle on loose (over the steady limit)

-- Surface classes from the game's material names (reference/beamng/lua/common/
-- particles.json; input.lua's understeerAssistedSurfaces are the hard ones).
-- Not listed (RUBBER = tyre on tyre, CLOTH, fire/smoke, SPIKE_STRIP, ...):
-- unknown, never learnt from.
local CLASS = {
  ASPHALT = "asphalt", ASPHALT_WET = "asphalt", COBBLESTONE = "asphalt", ROCK = "asphalt",
  RUMBLE_STRIP = "asphalt", METAL = "asphalt", WOOD = "asphalt", PLASTIC = "asphalt", GLASS = "asphalt",
  DIRT = "loose", DIRT_DUSTY = "loose", SAND = "loose", SANDY_ROAD = "loose", GRAVEL = "loose",
  GRASS = "loose", MUD = "loose", SNOW = "loose", ICE = "loose", SLIPPERY = "loose",
  FOLIAGE = "loose", FOLIAGE_THIN = "loose", WATER = "loose",
}
-- The lower, the less grip a class is trusted with (3.2: the safety limit
-- takes the lowest surface in contact; unknown takes the default).
local CLASS_RANK = {loose = 1, unknown = 2, asphalt = 3}
local UNKNOWN = "?" -- contact key of a wheel without a material
L.UNKNOWN = UNKNOWN
-- The breaks a steady period survives up to GAP_S: one frame's yaw-rate or
-- steering jitter, or a_x briefly over the combined ratio. A slide, a hit,
-- a shift, the surface, the slope or a wheel in the air ends it at once.
local GAP_REASONS = {unsteady = true, combined = true}
-- The own AI's lateral period on a loose surface (0.4.7): a rear-wheel-drive
-- car takes a gravel bend on the throttle (a_x over the combined ratio,
-- traction control cutting; game log 29.11.: 181 eligible fragments, the
-- longest 0.86 s, in 278 s of gravel), so these breaks bridge like a gap up
-- to LOOSE_BRIDGE_S in total per period. A traction-control sample bridges
-- only when it is otherwise eligible. The bridged samples add nothing to the
-- period (its accelerations, duration, time at the limit): it still needs
-- STEADY_LAT_S of clean samples, AT_LIMIT_SHARE of them at the limit, and its
-- ok stays the lower quartile of the clean samples.
-- A bridged sample must carry the same bend's lateral load: the line's own
-- lateral demand at the car (lineK * u^2, signed: pathLat is |k| ahead, which
-- joined two bend pieces over a straight in one direction only, the re-review
-- 29.11.) of the period's sign from LOOSE_BRIDGE_A_MIN up; only without
-- lineK the car's lateral acceleration (u * r: the car's earlier yaw carried
-- the bridge over a straight line and over a line bending the other way, the
-- narrow re-check 29.11.); a straight or a sign change ends the period
-- (the review 29.11.: 0.8 s of straight joined two bends). Both
-- reasons share the one LOOSE_BRIDGE_S budget; past it (or without the load)
-- such a sample is what it was without the bridge: a combined one a lone
-- break up to GAP_S, else it ends the period. A period that is a
-- steady only through the bridge (no stretch between its bridged samples
-- that would have been one alone, with the lone gaps it had before) is told
-- bridged: it confirms the bin's limit (c) but never sets ok or est (grip).
-- Otherwise it is the best of those stretches alone (its lower quartile,
-- mean speed and so its bin, friction and time at the limit), what the
-- periods without the bridge gave; a bridged period never searches.
local LOOSE_BRIDGE = {tcs = true, combined = true}
L.LOOSE_BRIDGE_S = 1
L.LOOSE_BRIDGE_A_MIN = 1.0 -- m/s^2 (A_MIN: under it the car cruises)

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function round(x, d)
  local m = 10 ^ (d or 2)
  return floor(x * m + 0.5) / m
end

-- Speed bin 1..5 of v (m/s).
function L.bin(v)
  local i = 1
  for _, edge in ipairs(L.SPEED_BINS) do
    if num(v) and v >= edge then i = i + 1 end
  end
  return i
end

-- "asphalt" (hard), "loose" or nil (unknown) for a game material name.
function L.surfaceClass(name)
  return type(name) == "string" and CLASS[name] or nil
end

-- The rear slip angle (rad) above which grip is lost on a class.
function L.slideBeta(class)
  return rad(L.SLIDE_BETA_DEG[class] or L.SLIDE_BETA_DEG.asphalt)
end

-- The wheels' contact: wheels = list of {mat = material name or nil, load = N}.
-- surf: the surface carrying the most load (nil when unknown), share: its
-- share of the load, mixed: share < SHARE_MIN, known: surf has a class,
-- loads: N per surface name, minSurf/minClass: the lowest class in contact
-- (the safety limit's surface, 3.2), allLoaded: no wheel in the air.
function L.contact(wheels)
  local loads, total, n, minLoad = {}, 0, 0, math.huge
  for _, w in ipairs(type(wheels) == "table" and wheels or {}) do
    local load = num(w.load) and max(w.load, 0) or 0
    local name = type(w.mat) == "string" and w.mat or UNKNOWN
    loads[name] = (loads[name] or 0) + load
    total, n, minLoad = total + load, n + 1, min(minLoad, load)
  end
  local out = {loads = loads, total = total, share = 0, mixed = true, known = false, allLoaded = false,
    minClass = "unknown"}
  if n == 0 or total <= 0 then return out end
  local best, bestLoad
  for name, load in pairs(loads) do
    if not bestLoad or load > bestLoad or (load == bestLoad and name < best) then best, bestLoad = name, load end
  end
  out.surf = best ~= UNKNOWN and best or nil
  out.share = bestLoad / total
  out.mixed = out.share < L.SHARE_MIN
  out.known = L.surfaceClass(out.surf) ~= nil
  out.allLoaded = minLoad > L.LOAD_MIN_SHARE * total / n
  local minRank, minLoadOf
  for name, load in pairs(loads) do
    if load >= L.CONTACT_MIN_SHARE * total then
      local cls = name ~= UNKNOWN and L.surfaceClass(name) or "unknown"
      local rank = CLASS_RANK[cls]
      if not minRank or rank < minRank or (rank == minRank and load > minLoadOf) then
        minRank, minLoadOf, out.minClass = rank, load, cls
        out.minSurf = name ~= UNKNOWN and name or nil
      end
    end
  end
  return out
end

-- State -----------------------------------------------------------------------------------

function L.new()
  return {t = 0, hist = {}, skip = {}, cur = {lrn = "slow"}, pending = {},
    loss = {armed = true, clear = 0}, crashT = nil, shiftT = nil, abort = {hist = {}, done = false}}
end

local function onlyPositive(x) return num(x) and x > 0 and x or 0 end

-- The lower quartile (sorted copy).
local function quantile(list, q)
  local s = {}
  for i, x in ipairs(list) do s[i] = x end
  table.sort(s)
  local n = #s
  if n == 0 then return nil end
  local pos = 1 + (n - 1) * q
  local i = floor(pos)
  local f = pos - i
  return s[i] + (s[min(i + 1, n)] - s[i]) * f
end

local function minDur(dir) return dir == "lat" and L.STEADY_LAT_S or L.STEADY_LON_S end

-- A finished steady period: kept PENDING_S before it is told (a slide right
-- after it drops it).
-- The end of a bridged period's stretch (0.4.7): one that would have been a
-- period alone keeps its lower quartile and median, and its own speed,
-- duration, time at the limit and friction (the best one: the review 29.11.,
-- a stretch at 14.8 m/s took the bin of the period's 15.3 m/s mean).
local function stretchEnd(p)
  if (p.segDur or 0) >= minDur(p.dir) - 1e-9 then
    local seg = {}
    for i = p.segStart or 1, #p.a do seg[#seg + 1] = p.a[i] end
    local q = quantile(seg, 0.25)
    if q and (not p.best or q > p.best.a) then
      p.best = {a = q, med = quantile(seg, 0.5), v = p.segV / p.segDur, dur = p.segDur, lim = p.segLim,
        mu = p.segMuDur > 0 and p.segMu / p.segMuDur or nil}
    end
  end
  p.segStart, p.segDur, p.segV, p.segLim, p.segMu, p.segMuDur = #p.a + 1, 0, 0, 0, 0, 0
end

local function closePeriod(s)
  local p = s.period
  s.period = nil
  if not p or p.dur < minDur(p.dir) - 1e-9 then return end
  local function atLimitOf(lim, dur) return lim >= L.AT_LIMIT_SHARE * dur - 1e-9 and lim >= minDur(p.dir) - 1e-9 end
  local atLimit = atLimitOf(p.limDur, p.dur)
  local probe = atLimitOf(p.probeDur or 0, p.dur)
  -- The lower quartile: `ok` is a ratchet (max over periods, 3.4), so the
  -- median's upper noise would add up; a quartile the car held 75 % of the
  -- period is what it can sustain.
  local a, aMed, bridged = quantile(p.a, 0.25), quantile(p.a, 0.5), nil
  local v, dur, mu = p.vSum / p.dur, p.dur, p.muDur > 0 and p.muSum / p.muDur or nil
  if (p.bridge or 0) > 0 then
    stretchEnd(p)
    probe = false
    local b = p.best
    if b then
      -- the observation is that stretch's alone (its bin, friction and limit share)
      a, aMed, v, dur, mu, atLimit = b.a, b.med, b.v, b.dur, b.mu, atLimitOf(b.lim, b.dur)
    else
      bridged = true
    end
  end
  s.pending[#s.pending + 1] = {endT = p.endT, obs = {kind = "steady", dir = p.dir, bin = L.bin(v),
    surf = p.surf, a = round(a), a_med = round(aMed), t1 = round(p.endT, 3),
    v = round(v, 1), dur = round(dur), atLimit = atLimit, probe = probe, src = p.src,
    mu = mu and round(mu, 3) or nil, bridged = bridged,
    bridge = bridged ~= nil and round(p.bridge) or nil}}
end

-- Pending periods ending at or after t0 are dropped (a loss or a hit began there).
local function dropPending(s, t0)
  local keep = {}
  for _, p in ipairs(s.pending) do
    if p.endT < t0 - L.PENDING_S then keep[#keep + 1] = p end
  end
  s.pending = keep
end

local function releasePending(s, out, force)
  local keep = {}
  for _, p in ipairs(s.pending) do
    if force or (s.t - p.endT >= L.PENDING_S - 1e-9 and not s.loss.cand and not s.slide) then
      out[#out + 1] = p.obs
    else
      keep[#keep + 1] = p
    end
  end
  s.pending = keep
end

-- The sample history: a_x over AX_WINDOW_S, the ranges over STEADY_WINDOW_S
-- (e.b: |rear slip angle|, its range bRange) and the slip angle's rise rate
-- over SLIDE_GROW_S (bRate, rad/s; nil until the window fills).
local function history(s, e)
  local h = s.hist
  h[#h + 1] = e
  while #h > 2 and h[2].t <= e.t - L.HISTORY_S do table.remove(h, 1) end
  local ref, sameSurface = nil, e.surf ~= nil
  for i = #h - 1, 1, -1 do
    sameSurface = sameSurface and h[i].surf == e.surf
    if h[i].t <= e.t - L.AX_WINDOW_S + 1e-9 then ref = h[i] break end
  end
  local ax
  if ref and e.t > ref.t then ax = (e.u - ref.u) / (e.t - ref.t) end
  local bRate
  for i = #h - 1, 1, -1 do
    if h[i].t <= e.t - L.SLIDE_GROW_S + 1e-9 then
      bRate = (e.b - h[i].b) / (e.t - h[i].t)
      break
    end
  end
  local rMin, rMax, sMin, sMax, bMin, bMax, old = e.r, e.r, e.s, e.s, e.b, e.b, nil
  for i = #h, 1, -1 do
    local x = h[i]
    if x.t < e.t - L.STEADY_WINDOW_S - 1e-9 then break end
    old = x
    rMin, rMax = min(rMin, x.r), max(rMax, x.r)
    bMin, bMax = min(bMin, x.b), max(bMax, x.b)
    if e.s and x.s then sMin, sMax = min(sMin, x.s), max(sMax, x.s) end
  end
  local span = old and e.t - old.t or 0
  return ax, {span = span, rRange = rMax - rMin, sRange = e.s and sMax - sMin or nil, old = old,
    bRange = bMax - bMin, bRate = bRate, axSameSurface = ref ~= nil and sameSurface}
end

local function slideEvidence(h, onset)
  local cutoff = h[#h].t - SLIDE_EVIDENCE_S
  if h[1].t > cutoff + 1e-9 then return nil end
  local a = {}
  for i = #h, 1, -1 do
    local x = h[i]
    if x.t < cutoff - 1e-9 then break end
    a[#a + 1] = abs(x.u * x.r)
  end
  if #a < 3 then return nil end
  return min(onset, quantile(a, 0.5))
end

-- A steady sideslip on a loose surface (3.3): the slip angle's range over a
-- full STEADY_WINDOW_S under STEADY_SLIP_RANGE_DEG.
local function steadySlip(w)
  return w.span >= L.STEADY_WINDOW_S - 0.06 and w.bRange < rad(L.STEADY_SLIP_RANGE_DEG)
end

-- The countersteer counts (sign and gate): from SLIDE_ON; for the own AI on a
-- loose surface (looseOwn) only with a slip angle from STEADY_BETA_LOOSE_DEG
-- or one that is not a steady sideslip.
local function counterOn(obs, looseOwn, w)
  if not (num(obs.slide) and obs.slide >= L.SLIDE_ON) then return false end
  if not looseOwn then return true end
  local beta = num(obs.beta) and abs(obs.beta) or 0
  return beta >= rad(L.STEADY_BETA_LOOSE_DEG) or not steadySlip(w)
end

local function smooth(w, r, s)
  if w.span < L.STEADY_WINDOW_S - 0.06 then return false end -- not enough history yet
  if w.rRange > L.YAW_STEADY_ABS + L.YAW_STEADY_REL * abs(r) then return false end
  if s and w.sRange and w.sRange > L.STEER_STEADY_ABS + L.STEER_STEADY_REL * abs(s) then return false end
  return true
end

-- Understeer: the steering grows, the yaw rate does not follow and stays
-- YAW_DEV under what the steering asks for (an oversteer shows in beta).
local function understeer(obs, r, s, w)
  local need = obs.rNeed
  if not num(need) or abs(need) < L.YAW_NEED_MIN or not w.old or not s or not w.old.s then return false end
  if abs(r) >= (1 - L.YAW_DEV) * abs(need) then return false end
  return abs(s) - abs(w.old.s) > L.STEER_GROW and abs(r) - abs(w.old.r) < L.YAW_FOLLOW
end

-- The own AI's demand ratio in dir (nil: unknown); for no direction the largest.
local function demandRatio(obs, dir)
  local d, lim = obs.demand, obs.limit
  if type(d) ~= "table" or type(lim) ~= "table" then return nil end
  local function one(k)
    if not num(d[k]) or not num(lim[k]) or lim[k] <= 0 then return nil end
    return d[k] / lim[k]
  end
  if dir then return one(dir) end
  local best
  for _, k in ipairs({"lat", "brake", "accel"}) do
    local x = one(k)
    if x and (not best or x > best) then best = x end
  end
  return best
end

-- The grip-loss sign of this sample, if any: why and direction.
local function lossSign(obs, c, u, r, s, ax, ay, w, looseOwn, watchAbs)
  local beta = num(obs.beta) and abs(obs.beta) or 0
  local braking = ax and ax < 0 and abs(ax) >= abs(ay)
  if beta > L.slideBeta(c and L.surfaceClass(c.surf)) then
    if ax and abs(ax) > abs(ay) then return "beta", ax < 0 and "brake" or "accel" end
    return "beta", "lat"
  end
  if counterOn(obs, looseOwn, w) then return "countersteer", "lat" end
  local absBraking = obs.abs and ax and ax < 0
  if absBraking and not watchAbs then return "abs", "brake" end
  local yaw = (not braking or watchAbs) and understeer(obs, r, s, w)
  -- off the line in a bend taken at the limit: the curve limit binds the plan,
  -- or the lateral demand is at it (after a rebuild the forward pass from the
  -- car's speed binds the rest of the bend, at the same lateral limit)
  local line = num(obs.latErr) and abs(obs.latErr) > L.LINE_LOSS
    and (obs.latLimited or (demandRatio(obs, "lat") or 0) >= L.DEMAND_RATIO)
  if absBraking then return "abs", "brake", yaw or line end
  if yaw and not braking then return "yaw", "lat" end
  if line then return "line", "lat" end
  return nil, nil, yaw
end

local function accelOf(dir, ax, ay)
  if dir == "lat" then return abs(ay) end
  return ax and abs(ax) or nil
end

-- The lateral acceleration the own AI asks for (m/s^2, nil: unknown): the
-- larger of the plan's lateral demand and the steering's yaw rate times the
-- speed. A line loss carries it (aNeed): its realised a0 can be low because
-- the tyres saturated, so fearless/grip skips one only when this is low too.
local function latNeed(obs, u)
  local a = type(obs.demand) == "table" and num(obs.demand.lat) and abs(obs.demand.lat) or nil
  if num(obs.rNeed) and num(u) then
    local b = abs(obs.rNeed * u)
    if not a or b > a then a = b end
  end
  return a
end

-- The own AI's lateral loss onset (0.4.3 A1a): the line's own lateral demand
-- (aPath, nil: unknown) and whether the plan accelerated hard or traction
-- control cut there (power).
local function onsetOf(obs)
  local d, lim = obs.demand, obs.limit
  local power = num(obs.tcs) and obs.tcs < L.TCS_ON
  if not power and type(d) == "table" and type(lim) == "table" and num(d.accel) and num(lim.accel)
    and d.accel > 0 and lim.accel > 0 then
    power = d.accel >= L.POWER_SHARE * lim.accel
  end
  return num(obs.pathLat) and abs(obs.pathLat) or nil, power == true
end

-- The plan's braking limit of this sample (m/s^2, nil: unknown): an ABS
-- loss carries it (aPlan), fearless/grip skips one at a light braking.
local function planBrake(obs)
  local lim = obs.limit
  return type(lim) == "table" and num(lim.brake) and lim.brake > 0 and lim.brake or nil
end

-- Whether an ABS braking loss's deceleration a0 is under ABS_MIN_SHARE of
-- the plan's braking aPlan (fearless/grip's abs_low: no grip evidence).
-- Without aPlan it counts (the safe side).
function L.absLow(a0, aPlan)
  return num(aPlan) and aPlan > 0 and not (num(a0) and a0 >= L.ABS_MIN_SHARE * aPlan - 1e-9) or false
end

-- Loss tracking: a sign held LOSS_S is one loss; the next one only after no
-- sign for REARM_S (grip back). An ABS loss told at a light braking
-- (L.absLow, skipped by fearless/grip) does not use up its period: the first
-- later sample of the same disarmed period that decelerates from
-- ABS_MIN_SHARE of the plan's braking up is told once more (0.4.3 5b).
local function lossStep(s, out, why, dir, ctx, dt, held)
  local ls = s.loss
  -- Delay a confirmed ABS observation until rearm so a later loss sign
  -- can send it through the ordinary braking loss path.
  if ctx.conflict and (ctx.absActive or ls.absPending or (ls.cand and ls.cand.sys)) then
    ls.absTainted = true
    if ls.cand then ls.cand.sys = nil end
    if ls.absPending then
      ls.absPending.sys = nil
      out[#out + 1], ls.absPending, ls.toldT = ls.absPending, nil, s.t
    end
  end
  if held then
    -- a lateral sign under a path jump's hold: no loss, and no grip back either
    ls.cand, ls.clear = nil, 0
    return
  end
  if not why then
    ls.cand = nil
    if ctx.absActive and (ls.absPending or ls.absTainted) then
      ls.clear = 0
    elseif not ls.armed or ls.absTainted then
      ls.clear = ls.clear + dt
      if ls.clear >= L.REARM_S - 1e-9 then
        if ls.absPending then out[#out + 1] = ls.absPending end
        ls.armed, ls.clear, ls.absLow, ls.absPending, ls.absTainted = true, 0, nil, nil, nil
      end
    end
    return
  end
  ls.clear = 0
  -- one loss keeps its first sign, its onset's speed, surface and acceleration
  if not ls.cand then
    ls.cand = {t0 = s.t - dt, dur = 0, why = why, dir = dir, a0 = ctx.a, bin = L.bin(ctx.u), v = ctx.u,
      surf = ctx.surf, mu = ctx.mu, aNeed = ctx.aNeed, aPath = ctx.aPath, power = ctx.power, aPlan = ctx.aPlan,
      sys = ctx.sys and not ls.absTainted}
  end
  local cand = ls.cand
  cand.dur = cand.dur + dt
  -- a lateral loss still going on LOSS_REPEAT_S after the last one told is
  -- told again, from this sample (the car slides at what it holds now)
  local again = not ls.armed and dir == "lat" and cand.dur >= L.LOSS_S - 1e-9 and ls.toldT
    and s.t - ls.toldT >= L.LOSS_REPEAT_S - 1e-9
  -- the light ABS loss's period braking harder now (once)
  again = again or (not ls.armed and ls.absLow == true and dir == "brake" and why == "abs"
    and cand.dur >= L.LOSS_S - 1e-9 and num(ctx.a) and num(ctx.aPlan)
    and not L.absLow(round(ctx.a), round(ctx.aPlan)))
  if again then
    cand = {t0 = s.t - dt, dur = cand.dur, why = why, dir = dir, a0 = ctx.a, bin = L.bin(ctx.u), v = ctx.u,
      surf = ctx.surf, mu = ctx.mu, aNeed = ctx.aNeed, aPath = ctx.aPath, power = ctx.power, aPlan = ctx.aPlan,
      sys = ctx.sys and not ls.absTainted}
    ls.cand = cand
  end
  if (ls.armed or again) and cand.dur >= L.LOSS_S - 1e-9 then
    ls.armed, ls.toldT = false, s.t
    dropPending(s, cand.t0)
    s.period = nil
    local o = {kind = "loss", dir = cand.dir, bin = cand.bin, surf = cand.surf,
      a0 = cand.a0 and round(cand.a0) or nil, v = round(cand.v, 1), why = cand.why, src = ctx.src,
      mu = cand.mu and round(cand.mu, 3) or nil,
      aNeed = cand.why == "line" and cand.aNeed and round(cand.aNeed) or nil,
      aPath = cand.aPath and round(cand.aPath) or nil, power = cand.power or nil,
      aPlan = cand.aPlan and round(cand.aPlan) or nil, sys = cand.sys or nil, t0 = round(cand.t0, 3)}
    ls.absLow = o.dir == "brake" and o.why == "abs" and L.absLow(o.a0, o.aPlan) or nil
    if o.sys and not ls.absLow then ls.absPending = o else out[#out + 1] = o end
  end
end

-- Slide episodes (own AI, 0.4.2 9c, docs/v0.4.2-slide-plan.md 3.1-3.2) ------------------
-- s.slide = the episode: phase "cand" (the sign has not held LOSS_S yet),
-- "open", "lost" (told lost at once, or a danger under the hold: waits for
-- REARM_S without a sign, then its log record) or "tail" (ended REARM_S after its last sign; the speed
-- deficit is gathered until SLIDE_TAIL_S after it, then it is classified).
-- One episode is one observation (no repeat). Pending steady periods wait
-- while it exists and are dropped from its onset when it is cost or lost.
-- An episode opened under a path jump's hold (hidden) tells the grip nothing,
-- not even lost: a slide the path caused is no evidence of the grip.

local function slideLoss(e, why, lost)
  return {kind = "loss", dir = "lat", bin = e.bin, surf = e.surf, a0 = e.a0 and round(e.a0) or nil,
    v = round(e.v, 1), why = why, src = e.src, mu = e.mu and round(e.mu, 3) or nil, lost = lost or nil,
    aPath = e.aPath and round(e.aPath) or nil, power = e.power or nil, t0 = round(e.t0, 3)}
end

-- The episode's log record (grip ignores the kind; vlearn sends it as learn_obs "slide").
local function slideLog(e, ctl)
  local vl = e.vlT > 0 and not e.vlUnknown and e.vlSum / e.vlT or nil
  return {kind = "slide", ctl = ctl, dir = "lat", bin = e.bin, surf = e.surf, src = e.src,
    dur = round(e.lastT - e.t0), beta_max = round(math.deg(e.betaMax), 1),
    grow_max = round(math.deg(e.growMax), 0), line_max = round(e.lineMax), v_loss = vl and round(vl, 3) or nil,
    a0 = e.a0 and round(e.a0) or nil, v = round(e.v, 1), cause = e.cause, held = e.hidden or nil,
    air = e.air or nil, aPath = e.aPath and round(e.aPath) or nil, power = e.power or nil}
end

-- The duration's danger. A class change on the way, or SLIDE_OTHER_SHARE of
-- the load on another class for SLIDE_OTHER_S anywhere in the episode (its
-- recovery and tail too: the load the slide credit's mixed reads; the narrow
-- re-check 29.11.: a 2.47 s gravel slide with 25 % on asphalt in its recovery
-- stayed ok), takes the asphalt rule (0.4.7).
local function durDanger(e)
  local dur = e.lastT - e.t0
  local cls = (e.clsChange or (e.otherT or 0) >= L.SLIDE_OTHER_S - 1e-9) and "asphalt" or e.cls
  if dur > (L.SLIDE_MAX_S[cls] or L.SLIDE_MAX_S.asphalt) + 1e-9 then
    -- loose: the duration with a near-danger peak or line error, or the long cap (0.4.7)
    if cls ~= "loose" or dur > L.SLIDE_LOOSE_MAX_S + 1e-9 or e.betaMax >= rad(L.SLIDE_NEAR_BETA_DEG) - 1e-9
      or e.lineMax > L.SLIDE_LOOSE_LINE + 1e-9 then return "dur" end
  end
  return nil
end

-- A danger sign: lost at once (also before LOSS_S).
local function slideDanger(e, x)
  if x.crash then return "crash" end
  if L.SLIDE_LOST_STOPS[x.stop] then return x.stop end
  if x.beta > rad(L.SLIDE_LOST_BETA_DEG) then return "beta" end
  if x.bRate and x.bRate > rad(L.SLIDE_GROW_DEG_S) and x.beta > rad(L.SLIDE_GROW_MIN_DEG) then return "grow" end
  if x.line > L.SLIDE_LOST_LINE then return "line" end
  return durDanger(e)
end

local function slideLost(s, out, e, cause)
  e.phase, e.cause = "lost", cause
  if e.hidden then return end
  e.told = true
  dropPending(s, e.t0)
  s.period = nil
  out[#out + 1] = slideLoss(e, "slide_lost", true)
end

-- The episode's end: cost or ok from its speed deficit and peak (3.1, 3.2).
local function slideEnd(s, out, e)
  s.slide = nil
  -- the tail's load on another class: the duration rule once more (0.4.7)
  if e.phase ~= "lost" and durDanger(e) then slideLost(s, out, e, "dur") end
  if e.phase == "lost" then
    out[#out + 1] = slideLog(e, "lost") -- at its end: the peaks of the whole slide
    return
  end
  local vl = e.vlT > 0 and not e.vlUnknown and e.vlSum / e.vlT or nil
  local ctl = ((vl and vl > L.SLIDE_COST) or e.betaMax >= rad(L.SLIDE_NEAR_BETA_DEG) - 1e-9) and "cost" or "ok"
  if ctl == "cost" and not e.hidden then
    dropPending(s, e.t0)
    out[#out + 1] = slideLoss(e, "slide_cost")
  end
  out[#out + 1] = slideLog(e, ctl)
  -- an ok loose episode: the slide credit's candidate (0.4.7, fearless/grip's gates)
  if ctl == "ok" and not e.hidden and e.cls == "loose" and e.src == "own" then
    local share = e.trT > 0 and e.limT / e.trT or 0
    out[#out + 1] = {kind = "slide_credit", ctl = ctl, dir = "lat", bin = e.bin, surf = e.surf, src = e.src,
      mu = e.mu and round(e.mu, 3) or nil, v = round(e.v, 1), dur = round(e.lastT - e.t0),
      beta_max = round(math.deg(e.betaMax), 1), line_max = round(e.lineMax), v_loss = vl and round(vl, 3) or nil,
      lim_share = round(share), cs_max = round(e.csMax),
      tcs_min = e.tcsMin and round(e.tcsMin) or nil, aPath = e.aPath and round(e.aPath) or nil,
      power = e.power or nil, air = e.air or nil, bend = e.bend, hazard = e.hazard or nil,
      mixed = e.mixed or nil, a0 = e.a0 and round(e.a0) or nil, t0 = round(e.t0, 3),
      aEvidence = e.aEvidence and round(e.aEvidence) or nil,
      gate = {beta_max = math.deg(e.betaMax), line_max = e.lineMax, v_loss = vl, lim_share = share,
        cs_max = e.csMax, tcs_min = e.tcsMin, aPath = e.aPath, mu = e.mu, aEvidence = e.aEvidence}}
  end
end

-- This frame's facts into the episode: the peaks and the speed deficit;
-- in every phase (the tail too) whether all of it is on its surface class
-- (mixed: the main surface or SLIDE_OTHER_SHARE of the wheel load elsewhere
-- for SLIDE_OTHER_S) and a hazard (a hit or any stop reason; 0.4.7).
local function slideTrack(e, x, dt)
  if x.cls ~= e.cls then e.mixed = true end
  if x.crash or (type(x.stop) == "string" and x.stop ~= "") then e.hazard = true end
  if type(x.loads) == "table" and num(x.total) and x.total > 0 then
    local other = 0
    for name, load in pairs(x.loads) do
      if (name ~= UNKNOWN and L.surfaceClass(name) or nil) ~= e.cls then other = other + load end
    end
    x.otherHeavy = other >= L.SLIDE_OTHER_SHARE * x.total - 1e-9
    if x.otherHeavy then e.otherT = (e.otherT or 0) + dt end
    if (e.otherT or 0) >= L.SLIDE_OTHER_S - 1e-9 then e.mixed = true end
  end
  if e.phase ~= "tail" then
    e.betaMax, e.lineMax = max(e.betaMax, x.beta), max(e.lineMax, x.line)
    if x.bRate then e.growMax = max(e.growMax, x.bRate) end
    if x.air then e.air = true end
    -- the slide credit's gate values (0.4.7)
    e.trT = e.trT + dt
    if x.atLim then e.limT = e.limT + dt end
    if num(x.cs) then e.csMax = max(e.csMax, x.cs) end
    if num(x.tcs) then e.tcsMin = min(e.tcsMin or x.tcs, x.tcs) end
    e.bend = x.bend
  end
  if num(x.vPlan) and x.vPlan >= L.SLIDE_VPLAN_MIN and not L.SLIDE_LIM_UNKNOWN[x.lim] and x.lim ~= true then
    e.vlSum, e.vlT = e.vlSum + max(0, x.vPlan - x.u) / x.vPlan * dt, e.vlT + dt
  else
    e.vlUnknown = true
  end
end

-- One frame of the episode. sign: this frame's slide sign ("beta" | "countersteer"
-- | nil); x = {beta (|rad|, 0 when no loss can show), bRate, line (|m|), u, a,
-- surf, cls, mu, src, held, crash, air, stop, vPlan, lim, aPath, power, atLim
-- (the plan at the curve limit), cs (the countersteer weight), tcs, bend,
-- loads / total (the wheels' load per surface name, L.contact)}.
local function slideStep(s, out, sign, x, dt)
  local e = s.slide
  if e and e.phase == "tail" then
    slideTrack(e, x, dt)
    -- a new sign ends the tail early (the next episode starts)
    if sign or s.t - e.lastT >= L.SLIDE_TAIL_S - 1e-9 then
      slideEnd(s, out, e)
      e = nil
    else
      return
    end
  end
  if not e then
    if not sign then return end
    e = {phase = "cand", t0 = s.t - dt, lastT = s.t, clear = 0, a0 = x.a, bin = L.bin(x.u), v = x.u, surf = x.surf,
      aEvidence = x.cls == "loose" and slideEvidence(s.hist, x.a) or nil,
      cls = x.cls, mu = x.mu, src = x.src, hidden = x.held == true, betaMax = 0, growMax = 0, lineMax = 0,
      vlSum = 0, vlT = 0, aPath = x.aPath, power = x.power, trT = 0, limT = 0, csMax = 0}
    s.slide = e
  end
  slideTrack(e, x, dt)
  -- the slide itself on another known class, or on mixed ground (SLIDE_OTHER_SHARE
  -- of the load elsewhere for SLIDE_OTHER_S of its signs): the asphalt duration rule (0.4.7)
  if sign and x.cls ~= nil and x.cls ~= e.cls then e.clsChange = true end
  if sign and x.otherHeavy then
    e.otherSignT = (e.otherSignT or 0) + dt
    if e.otherSignT >= L.SLIDE_OTHER_S - 1e-9 then e.clsChange = true end
  end
  if sign then e.lastT, e.clear = s.t, 0 else e.clear = e.clear + dt end
  if e.phase ~= "lost" then
    local cause = slideDanger(e, x)
    if cause then slideLost(s, out, e, cause)
    elseif not e.durDrop and not e.hidden and e.cls == "loose"
      and e.lastT - e.t0 > L.SLIDE_MAX_S.loose + 1e-9 then
      -- a held loose slide past the old duration limit: not lost, but the
      -- periods next to it are dropped as the duration loss dropped them (0.4.7)
      e.durDrop = true
      dropPending(s, e.t0)
      s.period = nil
    end
  end
  if e.phase == "cand" then
    if not sign then s.slide = nil -- it did not hold LOSS_S: no episode
    elseif s.t - e.t0 >= L.LOSS_S - 1e-9 then e.phase = "open" end
  elseif e.clear >= L.REARM_S - 1e-9 then
    if e.phase == "lost" then slideEnd(s, out, e) else e.phase = "tail" end
  end
end

-- The search's early abort: while obs.probing, a lateral sign (the slip angle
-- or the line error in a bend at the limit) over its threshold through the
-- last ABORT_GROW_S that grew by its minimum over it. Told at most once per
-- search: armed again once the bin no longer searches. Like a loss it drops
-- the open steady period and the pending ones that ended within PENDING_S of
-- the signs' onset. Under a path jump's hold (held) no sign is gathered and
-- the window is emptied: all three signs are lateral, and the line error the
-- jump stepped (and the swing that follows it) is the path's, not the grip's;
-- an abort from it took the open search back to pre at every fps (0.4.2
-- review 4). The search stays armed: a sign that grows after the hold aborts.
local function abortStep(s, out, obs, c, u, ax, ay, canLose, src, held)
  local ab = s.abort
  if not obs.probing then
    ab.hist, ab.done = {}, false
    return
  end
  if held then
    ab.hist = {}
    return
  end
  local h = ab.hist
  local lateral = not (ax and abs(ax) > abs(ay))
  local atLim = obs.latLimited or (demandRatio(obs, "lat") or 0) >= L.DEMAND_RATIO
  -- an own slide episode (open or a candidate) is classified itself: its slip
  -- angle aborts nothing (3.1); the line and saturation signs still do
  local inSlide = s.slide ~= nil and s.slide.phase ~= "tail"
  h[#h + 1] = {t = s.t, b = canLose and lateral and not inSlide and num(obs.beta) and abs(obs.beta) or 0,
    l = canLose and atLim and num(obs.latErr) and abs(obs.latErr) or 0}
  local dLat = type(obs.demand) == "table" and obs.demand.lat
  h[#h].s = num(dLat) and num(ay) and abs(ay) < (1 - L.ABORT_SAT) * dLat and h[#h].l or 0
  while #h > 2 and h[2].t <= s.t - L.ABORT_GROW_S + 1e-9 do table.remove(h, 1) end
  if ab.done or not c or not c.surf or h[1].t > s.t - L.ABORT_GROW_S + 1e-9 then return end
  local function grows(k, thr, rise)
    for _, e in ipairs(h) do
      if e[k] <= thr then return false end
    end
    return h[#h][k] - h[1][k] >= rise - 1e-9
  end
  local why
  local betaThr = L.surfaceClass(c.surf) == "loose" and L.ABORT_BETA_LOOSE_DEG or L.ABORT_BETA_DEG
  if grows("b", rad(betaThr), rad(L.ABORT_BETA_GROW_DEG)) then why = "beta"
  elseif grows("l", L.ABORT_LINE, L.ABORT_LINE_GROW) then why = "line"
  elseif grows("s", L.ABORT_SAT_LINE, L.ABORT_LINE_GROW) then why = "sat" end
  if why then
    ab.done = true
    -- as a loss: the bend that went too far must not raise ok (the open
    -- period and the pending ones from the signs' onset are dropped)
    dropPending(s, h[1].t)
    s.period = nil
    out[#out + 1] = {kind = "probe_abort", dir = "lat", bin = L.bin(u), surf = c.surf, why = why, v = round(u, 1),
      beta = round(math.deg(h[#h].b), 1), latErr = round(h[#h].l), src = src}
  end
end

-- Why the sample is not eligible (nil: it is).
local function gate(s, obs, c, u, r, sIn, w, lossWhy, looseOwn, noTcs)
  if u < L.MIN_SPEED then return "slow" end
  if s.crashT and s.t - s.crashT < L.CRASH_HOLD_S then return "crash" end
  if c and not c.allLoaded then return "airborne" end
  local slope = max(num(obs.pitch) and abs(obs.pitch) or 0, num(obs.roll) and abs(obs.roll) or 0)
  if slope >= rad(L.SLOPE_MAX_DEG) then return "slope" end
  if obs.shifting or (s.shiftT and s.t - s.shiftT < L.SHIFT_HOLD_S) then return "shift" end
  if not c or not c.known then return "unknown_surf" end
  if c.mixed then return "mixed" end
  if not noTcs and num(obs.tcs) and obs.tcs < L.TCS_ON then return "tcs" end
  if lossWhy == "abs" or obs.abs then return "abs" end
  local beta = num(obs.beta) and abs(obs.beta) or 0
  if lossWhy or beta >= rad(looseOwn and L.STEADY_BETA_LOOSE_DEG or L.STEADY_BETA_DEG)
    or counterOn(obs, looseOwn, w) then return "slide" end
  -- the own AI on loose: 4-6 deg only as a steady sideslip (3.3)
  if looseOwn and beta >= rad(L.STEADY_BETA_DEG) and not steadySlip(w) then return "slide" end
  if not smooth(w, r, sIn) then return "unsteady" end
  if num(obs.latErr) and abs(obs.latErr) >= L.LINE_STEADY then return "line" end
  return nil
end

-- One frame. Returns the observations it completed (usually none); state.cur
-- holds the sample's eligibility for the log.
function L.step(s, obs, dt)
  local out = {}
  if type(obs) ~= "table" or not num(dt) or dt <= 0 then return out end
  s.t = s.t + dt
  local u = num(obs.u) and obs.u or 0
  local r = num(obs.r) and obs.r or 0
  local sIn = num(obs.steer) and obs.steer or nil
  local c = type(obs.contact) == "table" and obs.contact or nil
  -- "profile" passes through (docs/v0.3.7-profiling-plan.md 3.5); own-only paths stay own-only
  local src = (obs.src == "own" or obs.src == "profile") and obs.src or "game_ai"
  local betaAbs = num(obs.beta) and abs(obs.beta) or 0
  local ax, w = history(s, {t = s.t, u = u, r = r, s = sIn, b = betaAbs, surf = c and c.surf})
  -- the tyres' share: the speed change plus gravity's pull along the slope
  if ax and num(obs.pitch) then ax = ax + L.GRAVITY * sin(obs.pitch) end
  local ay = u * r
  local crashed = false
  if num(obs.damage) then
    if s.damage and obs.damage - s.damage > L.CRASH_DAMAGE then
      s.crashT, crashed = s.t, true
      dropPending(s, s.t)
      if s.period then s.period = nil end
    end
    s.damage = obs.damage
  end
  if num(obs.gear) or type(obs.gear) == "string" then
    if s.gear ~= nil and obs.gear ~= s.gear then s.shiftT = s.t end
    s.gear = obs.gear
  end
  -- grip loss: also on samples not eligible for learning, not in the air or a hit
  local lossWhy, lossDir, absConflict
  local canLose = u >= L.MIN_SPEED and not (s.crashT and s.t - s.crashT < L.CRASH_HOLD_S)
    and not (c and not c.allLoaded)
  local cls = c and L.surfaceClass(c.surf) or nil
  local looseOwn = src == "own" and cls == "loose"
  local absActive = src == "own" and obs.absSys == true
  local watchAbs = (looseOwn and absActive) or s.loss.absPending or (s.loss.cand and s.loss.cand.sys)
  if canLose then lossWhy, lossDir, absConflict = lossSign(obs, c, u, r, sIn, ax, ay, w, looseOwn, watchAbs) end
  local conflict = absConflict or (lossWhy ~= nil and lossWhy ~= "abs")
  s.now = {ax = ax, ay = ay, sign = lossWhy}
  -- the own AI's rear slide opens a slide episode instead of a loss (3.1)
  local slideWhy = src == "own" and lossDir == "lat" and (lossWhy == "beta" or lossWhy == "countersteer")
    and lossWhy or nil
  local slideA = slideWhy and abs(ay) or nil
  -- the path jump's hold (JUMP_HOLD_S): its lateral sign is the path's
  local held = num(obs.jumpAge) and obs.jumpAge >= 0 and obs.jumpAge < L.JUMP_HOLD_S
  local signHid = held and lossDir == "lat"
  local gateWhy = not signHid and lossWhy or nil
  if signHid or slideWhy then lossWhy, lossDir = nil, nil end
  local jumpHid = signHid
  local why = gate(s, obs, c, u, r, sIn, w, gateWhy, looseOwn)
  local dir, a
  if not why then
    if not ax then why = "unsteady"
    else
      local aAbs = sqrt(ax * ax + ay * ay)
      if aAbs < L.A_MIN then why = "cruise"
      elseif abs(ax) < L.COMBINED_RATIO * aAbs then dir, a = "lat", abs(ay)
      elseif abs(ay) < L.COMBINED_RATIO * aAbs then dir, a = ax < 0 and "brake" or "accel", abs(ax)
      else why = "combined" end
    end
  end
  if held and dir == "lat" then dir, a, jumpHid = nil, nil, true end
  if jumpHid and not dir then why = "path_jump" end
  local lrn, atLim = why or "ok", false
  if src == "own" then
    local ratio = demandRatio(obs, dir)
    if why == "cruise" and ratio and ratio < L.DEMAND_RATIO then lrn = "no_demand" end
    if dir then
      atLim = ratio ~= nil and ratio >= L.DEMAND_RATIO
      if ratio and not atLim then lrn = "no_demand" end
    end
  end
  if lrn ~= "ok" then s.skip[lrn] = (s.skip[lrn] or 0) + dt end
  s.cur = {lrn = lrn, dir = dir, surf = c and c.surf or nil, share = c and c.share or nil}
  -- the steady period
  local p = s.period
  if dir and p and (p.dir ~= dir or p.surf ~= c.surf or p.src ~= src
    or ((p.bridge or 0) > 0 and dir == "lat" and ay * p.sign < 0)) then -- a bridged period: a sign change ends it
    closePeriod(s)
    p = nil
  elseif not dir and p then
    -- the loose own lateral bridge (0.4.7): tcs (otherwise eligible) or combined,
    -- the same bend's lateral load, one budget
    local bridging = looseOwn and LOOSE_BRIDGE[why] and p.dir == "lat" and p.src == src and c and p.surf == c.surf
    local bridge = bridging and (p.bridge or 0) + dt <= L.LOOSE_BRIDGE_S + 1e-9
      and (num(obs.lineK) and obs.lineK * u * u or ay) * p.sign >= L.LOOSE_BRIDGE_A_MIN
      and (why ~= "tcs" or gate(s, obs, c, u, r, sIn, w, gateWhy, looseOwn, true) == nil)
    if bridge then
      p.bridge = (p.bridge or 0) + dt -- the period goes on; the sample adds nothing to it
      -- a stretch ends where the period without the bridge would have ended
      if GAP_REASONS[why] and p.gap + dt <= L.GAP_S + 1e-9 then p.gap = p.gap + dt else stretchEnd(p) end
    elseif GAP_REASONS[why] and p.gap + dt <= L.GAP_S + 1e-9 then
      -- a lone break (also a sample the bridge rejected, past its budget or
      -- without the bend's load: what it was without the bridge, the narrow
      -- re-check 29.11.): the period goes on (dur and endT stay at its last sample)
      p.gap = p.gap + dt
    else
      closePeriod(s)
      p = nil
    end
  end
  if dir then
    if not p then
      p = {dir = dir, surf = c.surf, src = src, dur = 0, vSum = 0, a = {}, limDur = 0, probeDur = 0, gap = 0,
        muSum = 0, muDur = 0, sign = ay >= 0 and 1 or -1, segDur = 0, segV = 0, segLim = 0, segMu = 0, segMuDur = 0}
      s.period = p
    end
    p.a[#p.a + 1] = a
    p.gap = 0
    p.dur, p.vSum, p.endT, p.segDur, p.segV = p.dur + dt, p.vSum + u * dt, s.t, p.segDur + dt, p.segV + u * dt
    if atLim then p.limDur, p.segLim = p.limDur + dt, p.segLim + dt end
    if src == "own" and obs.probeOk == true then p.probeDur = p.probeDur + dt end
    if num(obs.mu) and obs.mu > 0 then
      p.muSum, p.muDur, p.segMu, p.segMuDur = p.muSum + obs.mu * dt, p.muDur + dt, p.segMu + obs.mu * dt, p.segMuDur + dt
    end
  end
  -- the own AI's lateral onset: what the line asked and whether it was a power one
  local aPath, power
  if src == "own" then aPath, power = onsetOf(obs) end
  -- The slide still gets its own tracking. During ABS, a lateral slide sign
  -- also vetoes the braking evidence without interrupting the braking loss.
  if slideWhy and absActive and not signHid and ax and ax < 0
    and s.loss.cand and (s.loss.cand.sys or s.loss.absTainted) and s.loss.cand.why == "abs" then
    lossWhy, lossDir = "abs", "brake"
  end
  local latOwn = src == "own" and lossDir == "lat"
  lossStep(s, out, lossWhy, lossDir, {a = lossDir and accelOf(lossDir, ax, ay), u = u,
    surf = c and c.surf or nil, src = src, mu = num(obs.mu) and obs.mu > 0 and obs.mu or nil,
    aNeed = lossWhy == "line" and latNeed(obs, u) or nil, aPath = latOwn and aPath or nil,
    power = latOwn and power or nil, aPlan = lossWhy == "abs" and planBrake(obs) or nil,
    absActive = absActive and (looseOwn or watchAbs), conflict = conflict,
    sys = lossWhy == "abs" and looseOwn and absActive and w.axSameSurface}, dt,
    signHid and not slideWhy)
  if src == "own" then
    -- the bends of the run (the slide credit's one per bend, 0.4.7): the
    -- driving line's curvature at the car (lineK; without it the driven
    -- path's r / u); a new one after CREDIT_BEND_GAP_S of straight or of the
    -- other sign
    local latAtLim = obs.latLimited == true or (demandRatio(obs, "lat") or 0) >= L.DEMAND_RATIO
    local k = num(obs.lineK) and obs.lineK or (u >= L.MIN_SPEED and r / u or 0)
    local bend = s.bend
    if abs(k) >= L.CREDIT_BEND_K then
      local sg = k > 0 and 1 or -1
      if not bend or bend.off >= L.CREDIT_BEND_GAP_S - 1e-9 then
        s.bendId, s.bend = (s.bendId or 0) + 1, {sign = sg, off = 0}
      elseif sg == bend.sign then
        bend.off = 0
      else
        bend.off = bend.off + dt
      end
    elseif bend then
      bend.off = bend.off + dt
    end
    slideStep(s, out, slideWhy, {beta = canLose and betaAbs or 0, bRate = canLose and w.bRate or nil,
      line = num(obs.latErr) and abs(obs.latErr) or 0, u = u, a = slideA, surf = c and c.surf or nil, cls = cls,
      mu = num(obs.mu) and obs.mu > 0 and obs.mu or nil, src = src, held = held, crash = crashed,
      air = c ~= nil and not c.allLoaded, stop = obs.stop, vPlan = obs.vPlan, lim = obs.lim, aPath = aPath,
      power = power, atLim = latAtLim, cs = obs.slide, tcs = obs.tcs, bend = s.bendId,
      loads = c and c.loads or nil, total = c and c.total or nil}, dt)
  end
  abortStep(s, out, obs, c, u, ax, ay, canLose, src, held)
  releasePending(s, out, false)
  return out
end

-- The end of the run: the open period and the pending ones are told. why:
-- the run's end reason; an open slide episode (or its candidate) is lost when
-- the run ended by losing the car (SLIDE_LOST_STOPS), else classified with
-- what it has (a candidate drops the pending periods, as a loss candidate),
-- both before the pending periods are released. An episode open at the end
-- (its tail too), whatever the reason, gives no slide credit (hazard, 0.4.7).
function L.finish(s, why)
  local out = {}
  closePeriod(s)
  local e = s.slide
  if e then
    e.hazard = true -- the run ended during it: no slide credit, the tail too (0.4.7)
    if (e.phase == "cand" or e.phase == "open") and L.SLIDE_LOST_STOPS[why] then slideLost(s, out, e, why) end
    if e.phase == "cand" then
      s.slide = nil
      dropPending(s, e.t0)
    else
      slideEnd(s, out, e)
    end
  end
  if s.loss.cand and s.loss.cand.dur > 0 then dropPending(s, s.loss.cand.t0) end
  if s.loss.absPending then
    out[#out + 1], s.loss.absPending = s.loss.absPending, nil
  end
  releasePending(s, out, true)
  return out
end

-- The skip seconds since the last call ({reason = s}, 0.1 s) and a reset;
-- nil when nothing was skipped.
function L.takeSkip(s)
  local out, any = {}, false
  for k, v in pairs(s.skip) do
    out[k], any = round(v, 1), true
  end
  s.skip = {}
  return any and out or nil
end

return L
