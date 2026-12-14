-- fearless/guard: the own driver's braking contract with the other cars
-- (docs/v0.4-traffic-plan.md 3.4, 3.6, 10.2, 10.3, 10.11, 10.12). Pure maths,
-- no game globals: fearless_vown calls it with fearless/traffic's state, its
-- driving path (fearless/path) and speed profile (fearless/speed).
--
-- The own body's box: dims = {front, rear, halfWidth} from the rear axle
-- (fearless_vown bodyDims), s = the rear axle's arc length on the path (the
-- profile's reference point); the box's centre is (front - rear) / 2 ahead
-- of the rear axle on the path, its heading the path's.
--
--   egoTrack(path, prof, s0, v0, dims, horizon, a, delay) -> boxAt(t), info
--        the body on the planned profile: s(t) integrated from the profile's
--        v(s) (constant acceleration between samples), from s0 at v0; the
--        car stays where the profile reaches 0. a (optional, m/s^2): the
--        physical bound (0.4.0 10.7, review finding 6): the speed never falls
--        below v0 for delay s and then braking at a (the curtain's), also
--        past the profile's end: a profile stopping sooner than the car can
--        is followed only as far as the car can. info = {reach = s(horizon) - s0,
--        tOf(s) = the time the rear axle reaches s (0 at or before s0, huge
--        where the car stands before it; beyond the horizon at its last speed),
--        sOf(t) = the rear axle's s at t (beyond the horizon at its last speed)}.
--        info.vOf(t): the track's speed at t. prof.lead = {s, v, a} (0.4.5 PD,
--        fearless_vown VEH.wishProf, fearless/pass plan's gap): a moving car's
--        stopping point (leadStop's) at s now, moving at v (the profile has
--        no stop of its own for it): the track follows it, stepped by
--        LEAD_DT, at most the free track's speed at s and the speed that
--        still stops at s + v t braking at a (default 7); speeding up at
--        most at a after a slow-down. With lead.r (its rear's s now) and
--        lead.style: also at most the follow target (M.comfort with stopA
--        lead.ca, the drive's comfortV), slowing to it at most at a; with
--        lead.slot (a gap return, 0.4.7 pass-047 5) M.slotV's instead.
--        (0.4.5 PD review) As the fixed stop: from v0, held for delay, then
--        at least the bound a (never slowing harder than lead.a either);
--        lead.aL (m/s^2, its observed braking, from LEAD_BRAKE_A) moves its
--        stop as it slows at that rate, to its stop then (lead.D: the
--        leadStop's leadDecelMax in lead.s, default 10); a lead slower than
--        LEAD_SLOW_K v0 is its fixed stop at lead.s (no follow target),
--        except one with lead.slot.
--   curtain(path, s0, v0, a, delay, dims) -> boxAt(t)
--        the braking curtain: v0 for delay s, then braking at a to a stop.
--   check(T, ego, style, opts) -> {action, tc, id, best, n}
--        the vehicle guard (10.3). ego = {path, prof, s, v, dims, stopA}.
--        Every tracked car but behind and off ones (parked ones too, 10.11)
--        within a coarse reach is swept (fearless/traffic sweep, 0 to
--        style.guardHorizon) against the planned profile (egoTrack bounded by
--        stopA after REACT + style.obsDelay); its prediction's
--        sideways uncertainty starts at style.guardLat0 and does not grow
--        for a car standing still (a parked car beside the line); an oncoming
--        car holding its lane (fearless/meet holdsLane, style.meetLatV; with
--        style.meetLat0 set) starts at style.meetLat0 and grows at
--        style.meetLatRate + its sideways speed towards us (0.4.3 L1: the
--        game's traffic meets at ~1 m between the bodies). (q129) The same
--        envelope for a car the own one is passing (opts.passing: id ->
--        true) while its sideways speed either way is under style.meetLatV:
--        the growing box (guardLat0 + UNC_LAT_RATE t, 0.58 m at 2.5 s) braked
--        a pass validated at 0.58 m beside it; a drift is the pass's abort. A conflict that
--        comes from behind (the other car behind the own one along its
--        heading at tc) is no reason to brake. Else the delayed curtain
--        (REACT + style.obsDelay + 1 / hz, at stopA) is swept: conflict free
--        -> "none" (the next round or the following bound still has time),
--        else "brake" now; best = true when even the curtain starting now
--        (REACT) does not avoid it (an oncoming car in our lane: the impact
--        speed falls, no guarantee). Standing still (v < STILL_V) a conflict
--        is "wait": no emergency braking, the car holds (TRAFFIC_WAIT).
--        action "none" with tc: a conflict the curtain still avoids.
--        A fresh oncoming track not yet settled (SETTLE_FIXES, 0.4.4 P2) with
--        its conflict beyond SETTLE_TC is held: res.settle = its id (the
--        nearest such), res.settleTc its tc; no action for it - only while
--        braking begun at any round to the hold's end (SETTLE_MARGIN), at
--        any level from stopA to SETTLE_A_K x stopA, still stops in time.
--        opts.skip (optional): {[track id] = true} cars left out of the
--        check (vown's release of a narrow meeting's standing counterpart,
--        0.4.10 39c: the other cars' conflicts decide as before).
--   leadStop(T, path, ego, style, skip, hold) -> stopS, id, vL, gap, holdGap, D, f
--        the following bound (10.2): the nearest lead, stopped or parked car
--        (10.4 will pass parked ones) ahead whose body is within the driving
--        path's corridor ((its width + ours) / 2 + style.sideGap off the
--        path; a car at an angle: any of its body's corners within our half
--        width + style.sideGap, P1j): its rear end (an angled car's nearest
--        corner along the path) projected onto the driving path (not the road
--        centre the classification uses, 10.7), stopS = its rear + vL^2 /
--        (2 style.leadDecelMax) - style.minGap for the own front, as the rear
--        axle's s, less v (REACT + style.obsDelay) (the profile does not
--        model the delay). gap: the bumper gap along the path now.
--        ego = {s, v, dims, hint, leadA, followT}; leadA (optional, q116):
--        leadDecel's for a moving lead, D the one its stop was counted with, f
--        its hardness. followT (optional, s, q117): behind a lead not braking
--        hard (f 0) the stop keeps WALL_K of followGap instead of minGap + v
--        (REACT + obsDelay), blended to that at f 1. skip (optional, 10.4): {[track id] = true}
--        of parked cars whose pass is committed (fearless/evader's list): a
--        parked car on it is no lead (as the radar skips a committed footprint);
--        a skipped car of another class still counts; one marked "pass"
--        instead of true (10.5: an overtake's passed cars) is no lead in any class.
--        hold (optional, 0.4.4 P7): {[track id] = true} of followed cars kept
--        as leads whatever their sideways offset off the path (vown's hold:
--        a line that merely drifted never drops a followed car; only a plan
--        owning the move past it - skip - or a full lane's clearance, held,
--        releases it). holdGap: {[id] = the lateral clearance of the path at
--        the car (|its offset| less both half widths)} for the held ids still
--        leads by all other tests (ahead, on the path's level, not skipped),
--        or nil without hold.
--   leadDecel(tr, leadA, style) -> D, f: the braking (m/s^2) the following
--        grants the lead tr (q116, q117): up to LEAD_SOFT_K leadA of its own
--        braking leadA, what the own car can do on this surface (at most
--        style.leadDecelMax; f 0); from LEAD_HARD_K leadA, unknown or standing, or without
--        leadA: style.leadDecelMax (f 1). Between the two 1 / D is blended, so a lead
--        easing off does not move its stopping point metres at once.
--   followGap(v, followT) -> m: the wanted bumper gap behind a moving lead
--        (q117): v followT, followT within FOLLOW_T_MIN .. FOLLOW_T_MAX, at
--        least FOLLOW_MIN. Everything that sizes the following gap uses it.
--   comfort(gap, v, vL, stopA, style, gMin, D, followT, f, held) -> target or nil, gStar
--        the comfort gap (3.6): g* = max(minGap, v headway, boundGap +
--        style.followSlack v, gMin), boundGap = minGap + v (REACT + obsDelay) +
--        v^2 / (2 stopA) - vL^2 / (2 leadDecelMax): leadStop's bound as a
--        bumper gap (the profile brakes for it with stopA); while gap < 2 g*
--        the target speed vL + COMFORT_K (gap - g*) (>= 0), else nil (held, q164: while 2.5 g*). gMin
--        (optional): a larger gap wanted (vown's pass-ready gap); it only raises g*.
--        D (optional): leadStop's for this lead, default leadDecelMax.
--        followT, f (optional, q117; f leadStop's, default 1): g* =
--        followGap + v^2 / (2 stopA) - vL^2 / (2 D), at least followGap,
--        blended to the one above at f 1; the target then closes on the gap
--        at the lead's speed, gE: vL + min(COMFORT_K x, sqrt(2 aC x)), x = gap - gE, aC =
--        CLOSE_A, at most CLOSE_K stopA (the stop of its own keeps the room to brake in).
local M = {}

local TR = require("fearless/traffic")
local P = require("fearless/path")
local MT = require("fearless/meet")

M.REACT = 0.25          -- s of reaction before braking (fearless/cons REACT, evader REACT)
M.UPDATE_HZ = 10        -- the observation's rate (fearless_vtraffic UPDATE_HZ): one round of delay
M.STILL_V = 0.3         -- m/s: below this the own car stands (no emergency braking, a wait)
M.PRUNE_M = 10          -- m beyond both cars' travel within the horizon: out of reach
M.HORIZON = 4           -- s: the default horizon (style.guardHorizon)
M.LEAD_DT = 0.1         -- s: egoTrack's step while it follows a moving car's stop (prof.lead)
-- (0.4.5 PD review) m/s^2: prof.lead's observed braking (lead.aL) from which its stop moves as it slows
M.LEAD_BRAKE_A = 0.5
-- (q116, q117, leadDecel) shares of the own braking: a lead braking less than the first is followed as close as
-- ever (its hardest braking is no nearer for it), from the second on it is braking hard
M.LEAD_SOFT_K, M.LEAD_HARD_K = 0.35, 0.7
-- m/s: a lead slowing from the first speed to the second becomes a standing one gradually (q117)
M.LEAD_CRAWL_V1, M.LEAD_CRAWL_V0 = 8, 3
-- (q117, followGap) s, s, m: the wanted time gap's absolute range and the least gap; WALL_K: the share of the gap
-- the lead's stopping point keeps (the rest is the comfort target's room before that stop binds: the stop stands
-- still between two observations, ~0.1 s of travel)
M.FOLLOW_T_MIN, M.FOLLOW_T_MAX, M.FOLLOW_MIN, M.WALL_K = 0.3, 2.0, 5, 0.5 -- (q103: 1.2 -> 2.0, the calm side's 1.8 s; no style asks over 1.2)
-- m/s^2: the braking the reach of a new track's unknown speed is judged with (leadStop, 0.4.8 fix B F4)
M.UNK_A = 6
-- (q133a) s: a respawned or jumped track (fearless/traffic tr.spawn) farther than TR.SPAWN_MIN is no lead this long
-- after its first fix unless its velocity is settled (spawn.known): its first samples carry the old velocity and
-- heading (q126), so an oncoming car read as a lead at 15 or 0 m/s for one or two samples set a full brake from
-- 60-73 m/s (the owner's drives 11.12.: 79 of 251 new leads were gone within 1 s, 24 of them with a full brake).
-- The guard's swept check (M.check) is not delayed by this.
M.LEAD_CONFIRM_S = 0.3
-- (0.4.5 PD review) a prof.lead slower than this share of the own speed is its fixed stop now (ea147eb's)
M.LEAD_SLOW_K = 0.5
M.COMFORT_K = 0.3       -- 1/s: the comfort target's gain on the gap error (plan 3.6)
M.COMFORT_HOLD_DV = 1   -- (q164) m/s over the speed the held target must reach before it ends
M.COMFORT_HOLD_K = 2.5  -- (q164) the nil gate of the comfort target in g* while it is on (held; 2 g* when it is off)
M.COMFORT_HOLD_V = 3    -- (q164d) m/s: under this own speed the target is not held (a standing or creeping car)
M.CLOSE_A, M.CLOSE_K = 2.5, 0.4 -- m/s^2, share of stopA: the braking the approach to a moving lead is planned with (q117)
M.LEAD_DZ = 3           -- m: a car farther above or below the path is on another level
-- (0.4.4 P7) m: the lateral clearance (the offset less both half widths)
-- between the planned line and a held lead that counts as another lane
-- (vown's hold releases past it, held): two 1.9 m cars in neighbouring
-- 3.3 m lanes. Above a drift's reach: a car up to 0.65 m kerbside of a 3.5 m
-- lane's centre (still "stopped", not "parked") and the line at the CENTRE
-- floor's far side, 0.75 m over the road centre, are 1.28 m apart.
M.LEAD_FREE_GAP = 1.4
M.MIN_A = 0.1           -- m/s^2: the least curtain braking (a molten brake still stops in theory)
-- (0.4.4 P2) a fresh oncoming track (fearless/traffic tr.fresh: respawned, or
-- a new id first seen near) whose d has not yet agreed over SETTLE_FIXES fixes
-- in a row (tr.dFix) is no reason to brake or wait while its conflict is more
-- than SETTLE_TC away: its first fixes' lateral place jumps (the 28.11. play
-- test: d -0.37 then ~1.6); nearer, the conflict brakes as any (safety first)
-- (Codex review of P2) the hold never delays a brake that its delay would
-- make too late: a conflict is held only while the guard's own stopping
-- check, braking begun after the hold's remaining time (the track's fresh
-- time left, fearless/traffic FRESH_S, plus one update) and SETTLE_MARGIN,
-- still finds no contact; standing still, never (the wait is kept)
M.SETTLE_FIXES = 3
M.SETTLE_TC = 2         -- s
-- (q142) holdsLane's reach over the lanes' divider for a settled, moving, dimension-known oncoming track
-- (a 2.28 m car in its lane lies 0.16 m over the centre of a 6.4 m road), its sideways speed under
-- LANE_TOL_V towards the own side, its speed at least LANE_TOL_MIN_V.
M.LANE_TOL = 0.3        -- m
M.LANE_TOL_V = 0.1      -- m/s: its sideways speed towards the own side now (a growing drift: the full envelope at once)
M.LANE_TOL_MIN_V = 2    -- m/s
-- (a faster car's late brake is not recovered by the pass planner: vown_lane A, a car braking from 25 m/s)
M.LANE_TOL_MAX_V = 16   -- m/s
M.LANE_TOL_ACC = -1     -- m/s^2: a car braking harder than this may be stopping in the lane: the full envelope
M.LANE_TOL_GAP = 0.35   -- m: the predicted bodies' gap (no uncertainty) the tolerance needs, else the full envelope
M.LANE_CALM_S = 3       -- s: its sideways speed under LANE_TOL_V that long (traffic tr.calmT, CALM_V)
M.SETTLE_MARGIN = 0.2   -- s: added to the hold's remaining time in that check
-- (Codex re-review of P1c) that check's curtain is swept until the own car has
-- stopped (the hold's wait + v / stopA) plus SETTLE_STOP_PAD, not just the
-- guard's horizon: a contact just past the horizon is no free curtain. A stop
-- beyond SETTLE_HMAX (a weak brake), an invalid hz, s, v or stopA, or a track
-- not observed within fearless/traffic SEEN_S is never held.
M.SETTLE_STOP_PAD = 0.5 -- s
M.SETTLE_HMAX = 15      -- s
-- (Codex second re-review, P1g) the hold may end at any round (the track
-- settles, leaves, is lost): braking at EVERY round from now to the hold's
-- end must clear, not just at its end - on a curving line the contact is not
-- monotone in the brake time. Each check brakes one round later than its
-- start and at SETTLE_A_K x stopA (stopCap knows neither a downhill ahead
-- nor grip dropping); its horizon covers that stop.
M.SETTLE_A_K = 0.8
M.SETTLE_STEP = 0.1     -- s: the checks' spacing at most (one round at 10 Hz)
-- (Codex third review, P1j) not only SETTLE_A_K x stopA: every brake level
-- the car may use, full stopA down to SETTLE_A_K x stopA, at every round. On
-- a curve the weaker brake's line may already be past the conflict point
-- while the full brake stops in it (15.17 m/s at 6.45 m/s^2: braking at
-- 0.25 s clears, one round of hold touches). The levels between are spaced
-- so that their stops lie at most SETTLE_LEVEL_DS apart, the two ends always
-- among them. (Codex review B, P1k item 2) no fixed level cap: six levels left
-- 4.5 m between the stops at 30 m/s and 5 m/s^2. The count follows from
-- SETTLE_LEVEL_DS; the cost is bounded instead: a hold that would need more
-- than SETTLE_SWEEPS curtain sweeps (its rounds x levels) is not made - the
-- guard decides as for a settled track (the safe side: no deferred brake).
M.SETTLE_LEVEL_DS = 2   -- m
M.SETTLE_SWEEPS = 120

-- The settle hold's brake level count (levels 0..n, the stops of consecutive
-- levels at most SETTLE_LEVEL_DS apart), or nil when the hold's rounds x
-- levels exceed SETTLE_SWEEPS.
function M.settleLevels(v, stopA, aChk, rounds)
  local spread = v * v / (2 * aChk) - v * v / (2 * stopA)
  local n = math.max(1, math.ceil(spread / M.SETTLE_LEVEL_DS - 1e-9))
  if (rounds or 1) * (n + 1) > M.SETTLE_SWEEPS then return nil end
  return n
end
-- (Codex second re-review, P1g) a STOPPED track (speed below STOPPED_V: its
-- prediction is certain) is checked until the own car's full stop (the
-- curtain's delay + v / stopA), not only the guard's
-- horizon: braking from 104 m at 30 m/s and 5 m/s^2 clears a car standing at
-- an angle on the line, the 4 s curtain first brakes at 92 m. Moving tracks
-- keep the horizon (the meeting planner and lane mode handle them earlier;
-- a full-stop horizon for every track turned ordinary meetings into brakes).
-- (Codex third review, P1j) no STOP_HMAX: a 10 s cap read a check left
-- unfinished as clear (30 m/s at 2 m/s^2 needs 15.45 s: a car standing 240 m
-- ahead was "none" until 212 m). The full stop is capped by distance only:
-- where the delayed curtain reaches the driving path's end (nothing is
-- known past it; a stopped car farther than the stop is out of reach).
M.STOPPED_V = 0.5       -- m/s
-- The sweeps' closing-speed bound (traffic sweep opts.vRel, 0.4.0 10.6): both
-- speeds times this (a car's offset point on a bending centre moves faster
-- than the car), plus the predicted box's growth, plus VREL_ADD m/s.
M.VREL_K = 1.5
M.VREL_ADD = 1

local abs, sqrt, atan2, cos, sin, min, max, floor = math.abs, math.sqrt, math.atan2, math.cos, math.sin,
  math.min, math.max, math.floor

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- The path's segment holding arc length s (path.pts[i].s <= s <= pts[i + 1].s).
local function segAt(path, s)
  local pts, lo, hi = path.pts, 1, path.n - 1
  local step = path.step
  if finite(step) and step > 0 then
    local g = max(1, min(hi, floor(s / step) + 1))
    if pts[g].s <= s and pts[g + 1].s >= s then return g end
  end
  while lo < hi do
    local mid = floor((lo + hi + 1) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid - 1 end
  end
  return lo
end

-- The path's point at s (beyond the ends: along the end segment): x, y, z, yaw.
local function placeAt(path, s, entryD)
  local pts = path.pts
  local sc = max(pts[1].s, min(path.length, s))
  local i = segAt(path, sc)
  local a, b = pts[i], pts[i + 1]
  local dx, dy = b.x - a.x, b.y - a.y
  local l = sqrt(dx * dx + dy * dy)
  local tx, ty = 1, 0
  if l > 1e-9 then tx, ty = dx / l, dy / l elseif a.tx then tx, ty = a.tx, a.ty end
  local span = b.s - a.s
  local t = span > 1e-9 and (sc - a.s) / span or 0
  local x, y = a.x + dx * t, a.y + dy * t
  local dd = 0
  if entryD then
    local da, db = a.dev or 0, b.dev or 0
    dd = entryD - (da + (db - da) * t)
    x, y = x + dd * ty / 2, y - dd * tx / 2
  end
  local za, zb = finite(a.z) and a.z or 0, finite(b.z) and b.z or 0
  local e = s - sc
  return x + tx * e, y + ty * e, za + (zb - za) * t, atan2(ty, tx), abs(dd) / 2
end

local function bodyOf(dims)
  local front = dims and finite(dims.front) and dims.front or 3.6
  local rear = dims and finite(dims.rear) and dims.rear or 0.9
  local hw = dims and finite(dims.halfWidth) and dims.halfWidth or 0.95
  return (front - rear) / 2, (front + rear) / 2, hw
end

-- A box function over a rear-axle arc length function sOf(t).
local function boxer(path, dims, sOf, entryD)
  local off, hl, hw = bodyOf(dims)
  local out = {hl = hl, hw = hw}
  return function(t)
    local x, y, z, yaw, extra = placeAt(path, sOf(t) + off, entryD)
    out.x, out.y, out.z, out.yaw = x, y, z, yaw
    out.hw = hw + extra
    return out
  end
end

function M.egoTrack(path, prof, s0, v0, dims, horizon, a, delay)
  horizon = finite(horizon) and horizon or M.HORIZON
  local pts, n = path.pts, path.n
  v0 = finite(v0) and max(v0, 0) or 0
  local endS = prof and finite(prof.endS) and prof.endS or path.length
  local S, Tm, V = {s0}, {0}, {v0}
  local s, t, v = s0, 0, v0
  -- the physical bound (a given): v0 for delay s, then braking at a; the
  -- track never falls below it (the profile may stop sooner than the car can)
  local lim = finite(a) and a > 0
  local sK, sStop = math.huge, math.huge
  if lim then
    sK = s0 + v0 * (finite(delay) and max(delay, 0) or 0)
    sStop = sK + v0 * v0 / (2 * a)
  end
  local function vLow(sq)
    if sq <= sK then return v0 end
    local w = v0 * v0 - 2 * a * (sq - sK)
    return w > 0 and sqrt(w) or 0
  end
  if s0 < endS or (lim and v0 > 0) then
    local i = segAt(path, max(pts[1].s, min(path.length, s0))) + 1
    local vp = s0 < endS and v0 or 0 -- the profile's speed at s (0 past its end)
    while t < horizon do
      local sn, vpn, point
      if s < endS and i <= n and pts[i].s < endS then
        sn, vpn, point = pts[i].s, prof and finite(prof.v[i]) and max(prof.v[i], 0) or v, true
      elseif s < endS then
        sn, vpn, point = endS, 0, false
      elseif lim and v > 1e-6 then -- past the profile's end: the bound alone
        sn, vpn, point = i <= n and pts[i].s or math.huge, 0, i <= n
      else
        break
      end
      if lim then -- the bound's knees (the delay's end, its stop) are samples of their own
        local kn = (sK > s + 1e-9 and sK) or (sStop > s + 1e-9 and sStop) or nil
        if kn and kn < sn - 1e-9 then
          local f = sn < math.huge and (kn - s) / (sn - s) or 0
          sn, vpn, point = kn, sqrt(max(0, vp * vp + (vpn * vpn - vp * vp) * f)), false
        end
        if sn == math.huge then break end
      end
      local vn = lim and max(vpn, vLow(sn)) or vpn
      local ds = sn - s
      if ds > 1e-9 then
        if v + vn < 1e-6 then break end -- stands where the profile is 0
        t = t + 2 * ds / (v + vn)
        s, v = sn, vn
        S[#S + 1], Tm[#Tm + 1], V[#V + 1] = s, t, v
      elseif sn > s then
        -- a step too short to time (s0 a rounding error before endS, the car standing at the profile's
        -- end): s still reaches sn, else the loop never leaves this sample (0.4.2 9b)
        s = sn
      end
      vp = vpn
      if not lim and sn >= endS then break end
      if point then i = i + 1 end
    end
  end
  local last, k = #S, 1
  local function sOf(tq)
    if tq >= Tm[last] then return S[last] + V[last] * (tq - Tm[last]) end
    if tq < Tm[k] then k = 1 end
    while k < last and Tm[k + 1] <= tq do k = k + 1 end
    local dt = Tm[k + 1] - Tm[k]
    local tau = tq - Tm[k]
    local a = dt > 1e-9 and (V[k + 1] - V[k]) / dt or 0
    return S[k] + V[k] * tau + 0.5 * a * tau * tau
  end
  -- the inverse: within a sample step v^2 is linear in s (constant acceleration)
  local function tOf(sq)
    if sq <= S[1] then return 0 end
    if sq >= S[last] then
      if V[last] <= 1e-6 then return math.huge end
      return Tm[last] + (sq - S[last]) / V[last]
    end
    local j = 1
    while j < last - 1 and S[j + 1] < sq do j = j + 1 end
    local ds = S[j + 1] - S[j]
    local f = ds > 1e-9 and (sq - S[j]) / ds or 1
    local vq = sqrt(max(0, V[j] * V[j] + (V[j + 1] * V[j + 1] - V[j] * V[j]) * f))
    if V[j] + vq <= 1e-9 then return Tm[j + 1] end
    return Tm[j] + 2 * (sq - S[j]) / (V[j] + vq)
  end
  local vMax = 0
  for j = 1, last do vMax = max(vMax, V[j]) end
  -- (0.4.5 PD) a moving car's stopping point (prof.lead): the track follows
  -- it, at most the free track's speed at s and at most the speed that still
  -- stops at the moving point braking at lead.a, stepped by LEAD_DT. As the
  -- fixed stop's (review, Critical): from the own speed now, held for the
  -- delay and braking no harder than a (the physical bound), never harder
  -- than lead.a; a braking lead (lead.aL) moves its point as it slows, to its
  -- stop at that rate; one much slower than the own car (LEAD_SLOW_K) is
  -- its fixed stop now (the stop at lead.s, no follow target)
  local ld = prof and prof.lead
  if type(ld) == "table" and finite(ld.s) and finite(ld.v) and ld.v >= 0 and last > 1 then
    local la = finite(ld.a) and ld.a > 0 and ld.a or 7
    local D = finite(ld.D) and ld.D > 0 and ld.D or 10
    local aL = finite(ld.aL) and ld.aL >= M.LEAD_BRAKE_A and ld.aL or 0
    -- (0.4.7 pass-047 5, 2: not a gap return's front car, lead.slot: the own
    -- car out at full throttle may be twice as fast as it, and the slot is
    -- the plan's model of braking into the gap behind it)
    local fixed = ld.v < M.LEAD_SLOW_K * v0 and type(ld.slot) ~= "table"
    local fr = not fixed and finite(ld.r) and type(ld.style) == "table"
      and (dims and finite(dims.front) and dims.front or 3.6) or nil
    -- the lead's travel and speed at t (constant speed, or braking at aL to its stop)
    local function leadAt(tq)
      if fixed then return 0, 0 end
      if aL > 0 then
        local tS = ld.v / aL
        if tq >= tS then return ld.v * ld.v / (2 * aL), 0 end
        return ld.v * tq - 0.5 * aL * tq * tq, ld.v - aL * tq
      end
      return ld.v * tq, ld.v
    end
    -- its stopping point at t (lead.s at t 0: its stop braking at D then)
    local function pointAt(tq)
      if fixed then return ld.s, 0 end
      local dx, vt = leadAt(tq)
      return ld.s + dx + (vt * vt - ld.v * ld.v) / (2 * D), vt
    end
    -- (the track's s only grows: the free track's segment index carried on)
    local jF = 1
    local function vFree(sq)
      if sq >= S[last] then return V[last] end
      local j = jF
      while j > 1 and S[j] > sq do j = j - 1 end
      while j < last - 1 and S[j + 1] < sq do j = j + 1 end
      jF = j
      local ds = S[j + 1] - S[j]
      local f = ds > 1e-9 and max(0, (sq - S[j]) / ds) or 1
      return sqrt(max(0, V[j] * V[j] + (V[j + 1] * V[j + 1] - V[j] * V[j]) * f))
    end
    local function vCap(sq, tq)
      local pq, vt = pointAt(tq)
      return min(vFree(sq), sqrt(vt * vt + 2 * la * max(0, pq - sq)))
    end
    local S2, T2, V2 = {s0}, {0}, {v0}
    local sq, tq, vq = s0, 0, v0
    local sEnd = S[last] + (V[last] > 1e-6 and V[last] * horizon or 0)
    while tq < horizon and sq < sEnd do
      local sPred = sq + vq * M.LEAD_DT
      local vn = min(vCap(sPred, tq + M.LEAD_DT), vq + la * M.LEAD_DT)
      -- (the follow target as the drive's, M.comfort: lead.r its rear now)
      if fr then
        local dx, vt = leadAt(tq + M.LEAD_DT)
        local gq = ld.r + dx - (sPred + fr)
        -- (the slot's gap less the prediction's growth along, TR.UNC_LON: the
        -- reservation's and validate's sweeps grow the car's box so)
        local cv = type(ld.slot) == "table" and M.slotV(gq - TR.UNC_LON * vt * (tq + M.LEAD_DT), vq, vt, ld.slot, aL)
          or M.comfort(gq, vq, vt, ld.ca, ld.style)
        if cv then vn = min(vn, cv) end
      end
      -- (no harder than lead.a; the physical bound a after the delay)
      vn = max(vn, vq - la * M.LEAD_DT)
      if lim then vn = max(vn, vLow(sPred)) end
      local ds = 0.5 * (vq + vn) * M.LEAD_DT
      if ds <= 1e-6 and vn <= 1e-6 and select(2, pointAt(tq)) <= 1e-6 then break end
      sq, tq, vq = sq + ds, tq + M.LEAD_DT, vn
      S2[#S2 + 1], T2[#T2 + 1], V2[#V2 + 1] = sq, tq, vq
    end
    S, Tm, V, last, k = S2, T2, V2, #S2, 1
  end
  -- the track's speed at t
  local function vOf(tq)
    if tq >= Tm[last] then return V[last] end
    local j = 1
    while j < last and Tm[j + 1] <= tq do j = j + 1 end
    local dt = Tm[j + 1] - Tm[j]
    return dt > 1e-9 and V[j] + (V[j + 1] - V[j]) * (tq - Tm[j]) / dt or V[j]
  end
  return boxer(path, dims, sOf), {reach = sOf(horizon) - s0, tOf = tOf, sOf = sOf, vMax = vMax, vOf = vOf}
end

function M.curtain(path, s0, v0, a, delay, dims, entryD)
  v0 = finite(v0) and max(v0, 0) or 0
  a = finite(a) and max(a, M.MIN_A) or M.MIN_A
  delay = finite(delay) and max(delay, 0) or 0
  local tB = v0 / a
  local function sOf(t)
    if t <= delay then return s0 + v0 * t end
    local tau = min(t - delay, tB)
    return s0 + v0 * delay + v0 * tau - 0.5 * a * tau * tau
  end
  return boxer(path, dims, sOf, entryD)
end

-- (Codex review B of 0.4.4, P1k item 1) a slow track's velocity reading is
-- not its motion: a respawned car's 0.30 m/s noise carried over the stopped
-- horizon grew its box onto the line 200 m ahead (a needless brake), while a
-- 0.49 m/s creep taken as standing braked one round late (contact). A track
-- below STOPPED_V moves by its MEASURED displacement over its fixes of the
-- last SLOW_WIN .. SLOW_KEEP s (creep moves it, noise does not; at most its
-- reading's speed), spanned
-- from its last fix; until the guard has seen it that long, both hypotheses:
-- standing (over the stopped horizon) and its reading (over the moving
-- horizon, as any moving track).
M.SLOW_WIN = 0.5        -- s
M.SLOW_KEEP = 1.0       -- s
-- (Codex review A of 0.4.4, P1k item 1) a moving track older than FRESH_S
-- (P6's ageMax while the picture fails) may have braked: it is anywhere from
-- its last fix to its extrapolated place. That span is checked in pieces of
-- at most AGED_SEG_M (at most AGED_SEGS of them), a conflict anywhere counts.
M.AGED_SEG_M = 8        -- m
M.AGED_SEGS = 24

-- The time along an aged track's extrapolation (speed spd, its fix age s
-- old) that it has reached at least, braking at most aMax (m/s^2) since the
-- fix: 0 without a valid aMax.
function M.agedStart(spd, age, aMax)
  if not (finite(spd) and spd > 0 and finite(age) and age > 0 and finite(aMax) and aMax > 0) then return 0 end
  local tb = min(age, spd / aMax)
  return (spd * tb - 0.5 * aMax * tb * tb) / spd
end

-- The fixes the guard has seen of each track (weak: a lost or respawned
-- track is a new table, its history gone with it).
local fixesOf = setmetatable({}, {__mode = "k"})

-- Records tr's fix; its measured velocity over SLOW_WIN .. SLOW_KEEP s, or nil.
function M.measured(tr)
  if not (finite(tr.t) and finite(tr.x) and finite(tr.y)) then return nil end
  local h = fixesOf[tr]
  if not h or (h[#h] and h[#h].t > tr.t) then h = {}; fixesOf[tr] = h end
  local n = #h
  if n == 0 or h[n].t < tr.t then
    n = n + 1
    h[n] = {t = tr.t, x = tr.x, y = tr.y}
  end
  while n > 1 and tr.t - h[2].t >= M.SLOW_WIN and tr.t - h[1].t > M.SLOW_KEEP do
    table.remove(h, 1)
    n = n - 1
  end
  local dt = tr.t - h[1].t
  if dt < M.SLOW_WIN - 1e-9 then return nil end
  return (tr.x - h[1].x) / dt, (tr.y - h[1].y) / dt
end

-- The box spanning boxes a and b, in a's axes (b's extents projected on them).
local function span(a, b, out)
  local c, s = cos(a.yaw or 0), sin(a.yaw or 0)
  local dx, dy = b.x - a.x, b.y - a.y
  local dl, dw = dx * c + dy * s, -dx * s + dy * c
  local dyaw = (b.yaw or 0) - (a.yaw or 0)
  local cb, sb = abs(cos(dyaw)), abs(sin(dyaw))
  local bl, bw = b.hl * cb + b.hw * sb, b.hl * sb + b.hw * cb
  local l0, l1 = min(-a.hl, dl - bl), max(a.hl, dl + bl)
  local w0, w1 = min(-a.hw, dw - bw), max(a.hw, dw + bw)
  local ml, mw = (l0 + l1) / 2, (w0 + w1) / 2
  local az, bz = a.z, b.z
  out.x, out.y, out.yaw = a.x + c * ml - s * mw, a.y + s * ml + c * mw, a.yaw or 0
  out.z = (finite(az) and finite(bz)) and (az + bz) / 2 or az
  out.hl, out.hw = (l1 - l0) / 2, (w1 - w0) / 2
  return out
end

local RANK = {none = 0, wait = 1, brake = 2}

-- Is the other box behind the own one along the own heading?
local function fromBehind(e, o)
  return (o.x - e.x) * cos(e.yaw) + (o.y - e.y) * sin(e.yaw) < 0
end

-- (Codex review C of 0.4.4, P1l item 1) a track is judged from behind by
-- where it may be, each prediction on its own: a prediction whose first hit
-- comes from behind is no conflict (that hypothesis is a car closing in on
-- the own rear), the others still are; a track whose last fix is ahead of
-- the own car is never from behind. (An aged track's first piece, spanning
-- from a last fix the own car has passed, hid the lead 14 m/s ahead of it:
-- contact at 1.92 s.)

function M.check(T, ego, style, opts)
  opts = type(opts) == "table" and opts or {}
  style = type(style) == "table" and style or {}
  local res = {action = "none", n = 0}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(ego) ~= "table" or type(ego.path) ~= "table" then
    return res
  end
  local H = opts.horizon or style.guardHorizon or M.HORIZON
  local react = opts.react or M.REACT
  -- (an invalid rate: the default round for the curtain, never a hold; 1 / 0
  -- was an infinite delay the curtain read as none, Codex re-review of P1c)
  local hz = opts.hz or M.UPDATE_HZ
  local ageMax = finite(opts.ageMax) and max(opts.ageMax, TR.FRESH_S) or TR.FRESH_S
  local skip = type(opts.skip) == "table" and opts.skip or nil
  local passing = type(opts.passing) == "table" and opts.passing or nil
  local hzOk = finite(hz) and hz > 0
  local round = 1 / (hzOk and hz or M.UPDATE_HZ)
  local late = react + (style.obsDelay or 0) + round
  local path, dims, s = ego.path, ego.dims, ego.s
  local v = finite(ego.v) and max(ego.v, 0) or 0
  local stopA = ego.stopA
  local still = v < M.STILL_V
  local holdOk = hzOk and finite(s) and finite(ego.v) and finite(stopA) and stopA >= M.MIN_A
    and finite(T.clock)
  local pOpts, pStill = {lat0 = style.guardLat0}, {lat0 = style.guardLat0, latRate = 0}
  local sOpts = {pad = opts.pad or 0}
  -- (the planned track as the car can follow it: no harder than stopA, the
  -- speed held for the delay; a profile that stops sooner hides nothing, 10.7)
  -- (a stopped track's horizon: the own car's full stop braking after late)
  local aS = finite(stopA) and max(stopA, M.MIN_A) or M.MIN_A
  local Hs = late + v / aS
  if v > 0 and finite(s) and finite(path.length) then -- (P1j: capped where the curtain leaves the path)
    local rem = path.length - s - v * late
    if rem <= 0 then
      Hs = min(Hs, max(0, path.length - s) / v)
    elseif v * v > 2 * aS * rem then
      Hs = min(Hs, late + (v - sqrt(v * v - 2 * aS * rem)) / aS)
    end
  end
  Hs = max(H, Hs)
  local planned, info = M.egoTrack(path, ego.prof, s, v, dims, Hs, stopA, react + (style.obsDelay or 0))
  local b0 = planned(0)
  local x0, y0, hl0 = b0.x, b0.y, b0.hl
  local cy0, sy0 = cos(b0.yaw or 0), sin(b0.yaw or 0)
  local buf, bufA, bufB = {}, {}, {}
  local e = {}
  -- the track's predictions (each with its own horizon): a conflict with any
  -- counts, but for one whose first hit comes from behind (PB, P1l)
  local PF, PH, PB, np = {}, {}, {}, 0
  local function firstHit(fn, lastAhead)
    local tc
    for k = 1, np do
      PB[k] = false
      local t = TR.sweep(fn, PF[k], 0, PH[k], sOpts)
      if t then
        local pb = fn(t)
        e.x, e.y, e.yaw = pb.x, pb.y, pb.yaw
        if not lastAhead and fromBehind(e, PF[k](t)) then
          PB[k] = true
        elseif not tc or t < tc then
          tc = t
        end
      end
    end
    return tc
  end
  local function anyHit(fn, hOver)
    for k = 1, np do
      if not PB[k] and TR.sweep(fn, PF[k], 0, hOver or PH[k], sOpts) then return true end
    end
    return false
  end
  for id, tr in pairs(T.tracks) do
    local cls = tr.class
    local vmx, vmy = M.measured(tr)
    if cls and cls ~= "behind" and cls ~= "off" and not (skip and skip[id]) then
      -- (Codex second re-review, P1g) the track's place now: its last fix
      -- moved on by the time since (a missed observation left a 37 m/s car
      -- 3.7 m too far), at most FRESH_S
      -- (0.4.4 P6: opts.ageMax while the picture fails, the last fix carried
      -- on by its real age: a missing picture is never a road gone clear)
      local age = finite(T.clock) and finite(tr.t) and min(max(T.clock - tr.t, 0), ageMax) or 0
      local spd = tr.speed or 0
      local slow = spd < M.STOPPED_V
      local vmm = vmx and sqrt(vmx * vmx + vmy * vmy) or 0
      -- (the displacement confirms the reading, never exceeds it: a car
      -- braking to a stop moved faster over the window than it moves now)
      if vmm > spd then
        local k = vmm > 0 and spd / vmm or 0
        vmx, vmy, vmm = vmx * k, vmy * k, spd
      end
      local vo = max(spd, vmm)
      local Ht = slow and Hs or H
      local dx, dy = tr.x - x0, tr.y - y0
      local near = info.reach + M.PRUNE_M + hl0 + (tr.len or 0) / 2
      local reach = near + vo * (Ht + age)
      if dx * dx + dy * dy <= reach * reach then
        res.n = res.n + 1
        -- a car standing still does not wander sideways: its box keeps its width
        local po = spd < M.STILL_V and pStill or pOpts
        local entryD = cls == "oncoming" and ego.oncomingOffset and ego.oncomingOffset(tr, age) or nil
        if po == pOpts and cls == "oncoming" and finite(style.meetLat0) and finite(style.meetLatV) then
          local toward = MT.holdsLane(tr, T.rhd == true, style.meetLatV)
          -- (q142) a wide car in its own lane whose body reaches LANE_TOL over the divider: the same envelope
          -- for a settled, measured, moving track observed within the fresh time (its real age, not the
          -- clamped one), calm for LANE_CALM_S (tr.calmT restarts with any gap in the observations), its
          -- sideways speed now under LANE_TOL_V (any growing drift: the full envelope at once), and whose
          -- predicted body (no uncertainty) keeps LANE_TOL_GAP to the own planned body; else the full envelope
          if not toward and spd >= M.LANE_TOL_MIN_V and spd <= M.LANE_TOL_MAX_V and tr.dimsKnown == true
            and (tr.dFix or 0) >= M.SETTLE_FIXES and finite(T.clock) and finite(tr.t) and finite(tr.calmT)
            and T.clock - tr.t <= TR.FRESH_S and not (tr.velBad or tr.vUnk or tr.dirBad)
            and (tr.accel or 0) > M.LANE_TOL_ACC and tr.t - tr.calmT >= M.LANE_CALM_S then
            toward = MT.holdsLane(tr, T.rhd == true, M.LANE_TOL_V, M.LANE_TOL)
            if toward then
              local body = {lat0 = 0, latRate = 0}
              local bb = {}
              local function bodyAt(t) return TR.predict(T, tr, t + age, bb, body) end
              local own = entryD and boxer(path, dims, info.sOf, entryD) or planned
              if TR.sweep(own, bodyAt, 0, H, {pad = M.LANE_TOL_GAP}) then toward = nil end
            end
          end
          if toward then
            po = {lat0 = style.meetLat0, latRate = (style.meetLatRate or 0) + max(0, toward)}
          end
        elseif po == pOpts and passing and passing[id] and finite(style.meetLat0) and finite(style.meetLatV) then
          local pr = tr.pr
          local side = pr and finite(pr.tx) and finite(pr.ty) and finite(tr.vx) and finite(tr.vy)
            and abs(tr.vx * pr.ty - tr.vy * pr.tx) or nil
          if side and side < style.meetLatV then
            po = {lat0 = style.meetLat0, latRate = (style.meetLatRate or 0) + side}
          end
        end
        np = 0
        local function moving(t) return TR.predict(T, tr, t + age, buf, po) end
        if not slow and age > TR.FRESH_S + 1e-9 then
          -- (P1k) an aged moving track: anywhere from its last fix to its
          -- extrapolated place (the pieces of that span near enough)
          -- (0.4.6: braking at most style.leadDecelMax, the following
          -- bound's own limit, since its fix it has come at least
          -- M.agedStart's time of its extrapolation: a car at 15 m/s seen
          -- 3 s ago is not standing at its fix; a pass whose picture failed
          -- just past the divider was held beside that fix for good, half
          -- on the oncoming lane). (Codex review B of 0.4.6) only while
          -- the fix's rear (its half-length behind it, along the own
          -- heading) is at or behind the own front, judged every round from
          -- the own place now: a fix still ahead of the own front spans from
          -- the fix itself (a car seen ahead may stand where it was seen, a
          -- 30 m/s lead that crashed at its fix 0.5 s ago moved the span's
          -- start 13.75 m past it: brake -> none, a bad picture is not an
          -- empty road). The start only moves forward as the own car comes
          -- beside: the span never grows. (Codex re-check of 0.4.6, B1')
          -- the fix's near face is its half-extent along the own heading
          -- behind its centre, |cos rel| len / 2 + |sin rel| wid / 2 (rel: its
          -- heading against the own; an unknown heading max(len, wid) / 2,
          -- "ahead" the conservative side): a car stopped crosswise ahead is
          -- its half-width deep, not its half-length (its span moved off the
          -- path: brake -> none).
          local tEnd = H + age
          local tl, tw = tr.len or 0, tr.wid or 0
          local ext
          if tr.dirBad or not finite(tr.byaw) then
            ext = max(tl, tw) / 2
          else
            local rel = tr.byaw - (b0.yaw or 0)
            ext = abs(cos(rel)) * tl / 2 + abs(sin(rel)) * tw / 2
          end
          local fixAhead = dx * cy0 + dy * sy0 - ext > hl0
          local t0 = fixAhead and 0 or M.agedStart(spd, age, style.leadDecelMax)
          local K = max(1, min(M.AGED_SEGS, math.ceil(spd * (tEnd - t0) / M.AGED_SEG_M)))
          local q0 = TR.predict(T, tr, t0, bufA, po)
          local ax, ay = q0.x, q0.y
          for k = 1, K do
            local ta, tb = t0 + (tEnd - t0) * (k - 1) / K, t0 + (tEnd - t0) * k / K
            local q = TR.predict(T, tr, tb, bufA, po)
            local bx, by = q.x, q.y
            -- (the piece's chord against the own reach)
            local ex, ey = bx - ax, by - ay
            local l2 = ex * ex + ey * ey
            local u = l2 > 1e-9 and max(0, min(1, ((x0 - ax) * ex + (y0 - ay) * ey) / l2)) or 0
            local cx, cy = ax + ex * u - x0, ay + ey * u - y0
            if cx * cx + cy * cy <= near * near then
              np = np + 1
              PF[np] = function(t)
                local tt = t + age
                local a = TR.predict(T, tr, min(ta, tt), bufA, po)
                local b = TR.predict(T, tr, min(tb, tt), bufB, po)
                return span(a, b, buf)
              end
              PH[np] = H
            end
            ax, ay = bx, by
          end
        elseif not slow then
          np = 1
          PF[1], PH[1] = moving, H
        else
          -- (P1k) a slow track: its measured motion spanned from its last
          -- fix, over the stopped horizon (not yet measured: standing), and
          -- its reading over the moving horizon
          local pS = vmm < M.STILL_V and pStill or (po ~= pStill and po or pOpts)
          local mx, my = vmx or 0, vmy or 0
          local rate = pS.latRate or TR.UNC_LAT_RATE
          np = 1
          PF[1] = function(t)
            local tt = t + age
            local a = TR.predict(T, tr, 0, bufA, pS)
            a.hl = a.hl + TR.UNC_LON * vmm * tt
            a.hw = a.hw + rate * tt
            if vmm <= 0 then return a end
            bufB.x, bufB.y, bufB.z, bufB.yaw = a.x + mx * tt, a.y + my * tt, a.z, a.yaw
            bufB.hl, bufB.hw = a.hl, a.hw
            return span(a, bufB, buf)
          end
          PH[1] = Hs
          -- (Codex review C, P1l item 2) measured or not, its reading over
          -- the moving horizon too: a car standing until now that starts to
          -- slide keeps a small measured velocity a while (its box narrowed
          -- to the standing one's: braked 0.20 s late, contact). The
          -- reading's hypothesis spans from its last fix, its box grown by
          -- UNC_LON x speed along and keeping the standing box's width (Codex
          -- review D, P1m: the moving latRate grew a noisy along-road reading
          -- of a car standing 0.51 m beside the path onto it, a needless full
          -- brake, the follower hit). (Codex review E, P1n) STILL_V is the
          -- noise floor of the reading's direction: below it the hypothesis
          -- goes to the reading's prediction (along the road, turning with
          -- the track: a 0.29 m/s reading of a car standing beside the path
          -- towards it moved the box onto the path, a needless full brake);
          -- at or above it along the reading's own velocity (a sideways slide
          -- towards the path, a creep along the road, P1k), its heading from
          -- the reading's prediction (a slow truck turning onto the path kept
          -- the fix's heading beside it: contact)
          if spd > 0 then
            local rx, ry = tr.vx or 0, tr.vy or 0
            local raw = spd >= M.STILL_V
            np = 2
            PF[2] = function(t)
              local tt = t + age
              local a = TR.predict(T, tr, 0, bufA, pStill)
              a.hl = a.hl + TR.UNC_LON * spd * tt
              local b = TR.predict(T, tr, tt, bufB, pStill)
              if raw then
                b.x, b.y, b.z = a.x + rx * tt, a.y + ry * tt, a.z
                b.hl, b.hw = a.hl, a.hw
              end
              return span(a, b, buf)
            end
            PH[2] = H
          end
        end
        -- (a bound of how fast the bodies may close in: the sweep skips the
        -- time they cannot touch; vRel only makes the sweep cheaper)
        local grow = TR.UNC_LON * vo + (po.latRate or TR.UNC_LAT_RATE) + M.VREL_ADD
        sOpts.vRel = M.VREL_K * (info.vMax + vo) + grow
        -- Sweep the entire space between the planned line and the measured offset.
        local approach = entryD and boxer(path, dims, info.sOf, entryD) or planned
        local ahead = dx * cy0 + dy * sy0 >= 0
        local tc = firstHit(approach, ahead)
        local slowEntry = entryD and finite(style.narrowMeet) and v <= style.narrowMeet
        -- Holding still can strand the car on the oncoming side.
        if slowEntry and tc and still then
          tc = firstHit(planned, ahead) and firstHit(approach, ahead) or nil
        end
        local unsettled = tc and holdOk and not still and tc > M.SETTLE_TC and cls == "oncoming" and tr.fresh
          and (tr.dFix or 0) < M.SETTLE_FIXES and finite(tr.t) and finite(tr.freshT)
          and T.clock - tr.t <= TR.SEEN_S and T.clock - tr.freshT <= TR.FRESH_S
        if unsettled then
          -- braking at each round from late to the hold's end (wait), each a
          -- round later and at SETTLE_A_K x stopA, must stop clear
          local wait = late + max(0, TR.FRESH_S - (T.clock - tr.freshT)) + round + M.SETTLE_MARGIN
          local aChk = stopA * M.SETTLE_A_K
          local step = min(round, M.SETTLE_STEP)
          -- (the brake levels: full stopA to aChk, their stops <= SETTLE_LEVEL_DS
          -- apart; past the sweep budget no hold)
          local nR = math.ceil((wait - late) / step - 1e-9) + 1
          local nL = M.settleLevels(v, stopA, aChk, nR)
          unsettled = nL ~= nil
          local d = late
          while unsettled do
            local dd = min(d, wait) + round
            local hS = dd + v / aChk + M.SETTLE_STOP_PAD
            unsettled = hS <= M.SETTLE_HMAX
            for k = 0, nL do
              if not unsettled then break end
              -- (equal steps in 1 / a: equal steps of the stop's distance)
              local aK = 1 / (1 / stopA + (1 / aChk - 1 / stopA) * k / nL)
              unsettled = not anyHit(M.curtain(path, s, v, aK, dd, dims, entryD), max(H, hS))
            end
            if d >= wait - 1e-9 then break end
            d = d + step
          end
        end
        if unsettled then
          if res.settle == nil or tc < res.settleTc then res.settle, res.settleTc = id, tc end
        elseif tc then
          local action, best = "none", false
          if still then
            action = "wait"
          elseif anyHit(M.curtain(path, s, v, stopA, late, dims, entryD)) then
            -- (the curtains move at most at v <= info.vMax: the same bound holds)
            action = "brake"
            best = anyHit(M.curtain(path, s, v, stopA, react, dims, entryD))
            -- At low speed, keep the steering escape if even immediate
            -- braking would leave the car in the oncoming car's way.
            if slowEntry and best and not firstHit(planned, ahead) then action = "none" end
          end
          local r, rr = RANK[action], RANK[res.action]
          if r > rr or (r == rr and (res.tc == nil or tc < res.tc)) then
            res.action, res.tc, res.id, res.best = action, tc, id, best
          end
        end
      end
    end
  end
  return res
end

local LEADS = {lead = true, stopped = true, parked = true}
-- (q158) A slow car on the road whose velocity heading is past LEAD_DEG (a creeping car drifting sideways into the
-- corridor reads "crossing") is a lead as well: the class must not flap lead <-> crossing next to the corridor.
M.LEAD_SLOW_V = 3 -- m/s
-- (q167) Such a car moving out of the corridor at least this fast (m/s) and clear of it before the own front arrives
-- is no lead (a car turning off on the far side).
M.CROSS_OUT_V = 0.2
local function isLead(tr)
  local cls = tr.class
  if LEADS[cls] then return true end
  return cls == "crossing" and tr.onRoad == true and finite(tr.speed) and tr.speed < M.LEAD_SLOW_V
    and not (tr.velBad or tr.vUnk)
end
local LEAD_COS = cos(math.rad(TR.LEAD_DEG))

function M.leadDecel(tr, leadA, style)
  local Dmax = style and style.leadDecelMax or 10
  if not finite(leadA) or tr.class ~= "lead" or tr.vUnk or tr.velBad or not finite(tr.accel) then return Dmax, 1 end
  leadA = max(leadA, M.MIN_A)
  local D = min(Dmax, leadA)
  local f = max(0, min(1, max((-tr.accel / leadA - M.LEAD_SOFT_K) / (M.LEAD_HARD_K - M.LEAD_SOFT_K),
    finite(tr.speed) and (M.LEAD_CRAWL_V1 - tr.speed) / (M.LEAD_CRAWL_V1 - M.LEAD_CRAWL_V0) or 0)))
  return 1 / (1 / D + (1 / Dmax - 1 / D) * f), f
end

function M.followGap(v, followT)
  return max(M.FOLLOW_MIN, max(v or 0, 0) * max(M.FOLLOW_T_MIN, min(M.FOLLOW_T_MAX, followT)))
end

function M.leadStop(T, path, ego, style, skip, hold)
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(path) ~= "table" or type(ego) ~= "table" then
    return nil
  end
  style = type(style) == "table" and style or {}
  local _, _, hwOwn = bodyOf(ego.dims)
  local front = ego.dims and finite(ego.dims.front) and ego.dims.front or 3.6
  local v = finite(ego.v) and max(ego.v, 0) or 0
  local egoFront = ego.s + front
  local minGap = style.minGap or 4
  local delay = M.REACT + (style.obsDelay or 0)
  local side = style.sideGap or 0.5
  local bestS, bestId, bestV, bestGap, bestD, bestF
  local keep = minGap + v * delay
  local keepSoft = finite(ego.followT) and M.WALL_K * M.followGap(v, ego.followT) or keep
  local holdGap = type(hold) == "table" and {} or nil
  for id, tr in pairs(T.tracks) do
    -- skip[id]: true skips a parked car (a parked car's pass, 10.4), "pass"
    -- any car (an overtake's passed cars, 10.5)
    local sk = type(skip) == "table" and skip[id]
    if isLead(tr) and not ((tr.class == "parked" and sk) or sk == "pass") then
      local c = P.project(path, tr.x, tr.y, ego.hint, tr.z)
      -- (0.4.8 fix B, F4) a new track's unknown speed (fearless/traffic tr.vUnk, a respawn's v 0) beyond the
      -- own stop's reach plus its wait: skipped until its next samples tell (nearer: a standing car's stop);
      -- (0.4.8 fix D, M4) the reach at the own braking capability (ego.stopA; UNK_A without one) to the
      -- car's rear, and only until VUNK_S after its first fix by the traffic clock
      local unk = tr.vUnk and not (finite(T.clock) and finite(tr.first) and T.clock - tr.first >= TR.VUNK_S)
      local aUnk = finite(ego.stopA) and ego.stopA >= M.MIN_A and ego.stopA or M.UNK_A
      if unk and c.s - (tr.len or 4.5) / 2 - egoFront > v * (delay + TR.VUNK_S) + v * v / (2 * aUnk) + minGap then
        c = {s = -math.huge, lat = math.huge}
      end
      -- (q133a) a young respawn far ahead: no lead before its samples confirm it (LEAD_CONFIRM_S)
      local sp = tr.spawn
      if sp and not sp.known and finite(T.clock) and finite(tr.first) and T.clock - tr.first < M.LEAD_CONFIRM_S
        and c.s - (tr.len or 4.5) / 2 - egoFront > TR.SPAWN_MIN then
        c = {s = -math.huge, lat = math.huge}
      end
      local held = holdGap ~= nil and hold[id] == true
      local wid, len = tr.wid or 1.9, tr.len or 4.5
      local ahead = c.s > egoFront and c.s < path.length - 1e-3
      local within = ahead and (held or abs(c.lat) < (wid / 2 + hwOwn) + side)
      local centreIn = ahead and abs(c.lat) < (wid / 2 + hwOwn) + side
      -- (Codex third review, P1j) a car at an angle: its body (the oriented
      -- rect) against the own body's corridor, not its centre's offset; its
      -- nearest corner along the path is its rear (bodyS)
      local bodyS, bodyGap
      local still = tr.class ~= "parked" and (tr.cosPsi or 1) > LEAD_COS and not tr.vUnk and not tr.velBad
        and finite(tr.speed) and tr.speed < TR.STILL_V
      -- (q167) a held slow crossing car whose centre has left the corridor (a car ahead turning off across the road):
      -- its body is judged like an unheld one's, the hold not keeping it
      local turnOut = held and not still and not centreIn and tr.class == "crossing"
      local reach = abs(c.lat) < hwOwn + side + (len + wid) / 2
      if turnOut and not reach then within = false end
      if ahead and ((still and within) or ((not within or turnOut) and reach)) then
        local hx, hy = cos(tr.byaw or 0), sin(tr.byaw or 0)
        local lo, hi
        for k = 1, 4 do
          local fl, fw = (k <= 2) and len / 2 or -len / 2, (k % 2 == 1) and wid / 2 or -wid / 2
          local q = P.project(path, tr.x + hx * fl - hy * fw, tr.y + hy * fl + hx * fw, c.i, tr.z)
          lo, hi = min(lo or q.lat, q.lat), max(hi or q.lat, q.lat)
          bodyS = min(bodyS or q.s, q.s)
        end
        -- Use the same footprint for the hold release and the next pick.
        bodyGap = max(lo, -hi, 0) - hwOwn
        within = (still and held) or bodyGap < side
        if not within then bodyS = nil end
        -- (q167) a slow "crossing" lead (isLead, q158) whose body only reaches into the corridor and moves out of
        -- it (a car turning off on the far side): no lead when it clears the corridor before the own front gets there
        if within and not centreIn and tr.class == "crossing" and finite(tr.vx) and finite(tr.vy) then
          local vOut = (tr.vx * c.ty - tr.vy * c.tx) * (c.lat >= 0 and 1 or -1)
          if vOut >= M.CROSS_OUT_V and (side - bodyGap) / vOut < (bodyS - egoFront) / max(v, 1) then
            within, bodyS = false, nil
          end
        end
      end
      if within then
        local pz = select(3, placeAt(path, c.s))
        within = not (finite(tr.z) and abs(tr.z - pz) > M.LEAD_DZ)
      end
      if within and held then holdGap[id] = still and bodyGap or abs(c.lat) - (wid / 2 + hwOwn) end
      if within then
        local hx, hy = cos(tr.byaw or 0), sin(tr.byaw or 0)
        local half = len / 2
        local r = P.project(path, tr.x - hx * half, tr.y - hy * half, c.i, tr.z)
        local rs = bodyS and min(bodyS, r.s) or r.s
        local vL = (tr.speed or 0)
        local vx, vy = tr.vx, tr.vy
        if finite(vx) and finite(vy) then vL = max(0, vx * c.tx + vy * c.ty) end
        -- (a rejected velocity, fearless/traffic tr.velBad: its stopping point
        -- as a standing car's, never skipped; 0.4.3 5e case E, Codex 5e/5f #4)
        if tr.velBad then vL = 0 end
        local D, f = M.leadDecel(tr, ego.leadA, style)
        local stopS = rs + vL * vL / (2 * D) - front - (keepSoft + (keep - keepSoft) * f)
        if not bestS or stopS < bestS then
          bestS, bestId, bestV, bestGap, bestD, bestF = stopS, id, vL, rs - egoFront, D, f
        end
      end
    end
  end
  return bestS, bestId, bestV, bestGap, holdGap, bestD, bestF
end

-- (0.4.7 pass-047 5, 2) A gap return's follow target (prof.lead.slot =
-- {h, a, minGap, t}): the slot behind the gap's front car held at the gap's
-- follow distance max(minGap, v h) with the own car braking into it at a
-- (the customer's ~5 m/s^2 into a ~15 m slot), not the comfort gap's
-- boundGap at leadDecelMax: the closing speed dv over vL that still closes
-- to the follow distance after t s (the reaction and observation, the
-- guard's delayed bound) braking at a, dv t + dv^2 / (2 a) = gap - follow;
-- inside it vL + COMFORT_K (gap - follow), at least 0.
-- (0.4.10 game test 4.12. 20:02:58, Finding A) aL: the front car's observed
-- braking (m/s^2, counted from LEAD_BRAKE_A; to its stop): the closing is
-- nulled at a - aL only, so the curve is the relative one at a - aL while
-- the speeds meet before the front car stops, else the own stop behind its
-- stopping point (v tau + v^2 / (2 a) = gap - follow + vL^2 / (2 aL)). The
-- curve at a against its speed now asked a + aL of the own car: out at
-- 43 m/s behind a front car braking from 24 to 11 m/s at ~2.6 m/s^2 the
-- own car closed to 1.9 m at 14 m/s (the pass done late, not in its lane).
function M.slotV(gap, v, vL, slot, aL)
  v, vL = max(v or 0, 0), max(vL or 0, 0)
  local a = finite(slot.a) and slot.a > 0 and slot.a or 5
  local tau = finite(slot.t) and max(slot.t, 0) or 0
  local follow = max(finite(slot.minGap) and slot.minGap or 4, v * (finite(slot.h) and slot.h or 0.3))
  if not finite(gap) then return nil, follow end
  if gap < follow then return max(0, vL + M.COMFORT_K * (gap - follow)), follow end
  aL = finite(aL) and aL >= M.LEAD_BRAKE_A and vL > 0 and aL or 0
  local room = gap - follow
  local v0 = vL + a * (sqrt(tau * tau + 2 * room / a) - tau)
  if aL <= 0 then return v0, follow end
  -- the own stop behind the front car's stopping point
  local vStop = a * (sqrt(tau * tau + 2 * (room + vL * vL / (2 * aL)) / a) - tau)
  local aR = a - aL
  -- (never above the curve without its braking)
  if aR <= 1e-3 then return min(v0, max(vL, vStop)), follow end
  -- the relative curve, when the closing is nulled before the front car stops
  local dv = aR * (sqrt(tau * tau + 2 * room / aR) - tau)
  if tau + dv / aR <= vL / aL then return min(v0, vL + dv), follow end
  return min(v0, max(vL + dv, vStop)), follow
end

-- (q164) Whether the comfort target applies: gap under 2 g*; held (the lead's target is on), under 2.5 g* or while the target
-- vL + COMFORT_K (gap - g*) is not yet COMFORT_HOLD_DV over the speed (a following car's target meets its speed there: leaving
-- by the gap alone put the target back to nil, then to 8 m/s under the speed again at 2 g*).
-- (q164d) Not held under a creeping speed (own speed under COMFORT_HOLD_V): the car stands at about 2 g* behind a standing
-- lead, and the held band (2 g* and beyond, while the target is under v + COMFORT_HOLD_DV) kept a small positive target
-- (0.5-2.5 m/s, K (gap - g*) decaying with the gap) instead of nil: the car crept up to the lead for seconds and stopped
-- closer (7.2 m, not 8.8 m on main), inside the stuck back-off's reach (BO.DIR_FACE), and VEH.waitStep (the profile's end
-- at the lead, or a comfort target under PARK_SPEED) raised TRAFFIC_WAIT late or not at all. The pumping q164 fixes is
-- the pedals' steps of several m/s at speed; at a creep the target edge is a fraction of a m/s.
function M.comfortOn(gap, g, v, vL, held)
  if not finite(gap) then return false end
  if gap < 2 * g then return true end
  return held == true and v >= M.COMFORT_HOLD_V and (gap < M.COMFORT_HOLD_K * g or vL + M.COMFORT_K * (gap - g) < v + M.COMFORT_HOLD_DV)
end

-- (q164) held: the target of this lead is on (the caller's last one was not nil). The nil gate is then 2.5 g* instead of
-- 2 g*: braking lowers v and g*, which put the gap back over 2 g*, nil, free throttle, g* up again, brake (a limit cycle
-- on the edge, PC log 13.12. 22:08: 8 m/s steps between the pedals every 0.2 s behind a standing lead).
function M.comfort(gap, v, vL, stopA, style, gMin, D, followT, f, held)
  style = type(style) == "table" and style or {}
  v, vL = max(v or 0, 0), max(vL or 0, 0)
  local a = finite(stopA) and max(stopA, M.MIN_A) or 7
  local Dmax = D or style.leadDecelMax or 10
  local minGap = style.minGap or 4
  local boundGap = minGap + v * (M.REACT + (style.obsDelay or 0)) + v * v / (2 * a) - vL * vL / (2 * Dmax)
  local g = max(minGap, v * (style.headway or 0.5), boundGap + (style.followSlack or 0) * v)
  if finite(followT) and finite(f) and f < 1 then
    local gT = M.followGap(v, followT)
    local soft = max(gT, gT + v * v / (2 * a) - vL * vL / (2 * Dmax))
    local gHard = finite(gMin) and max(g, gMin) or g -- (as the f = 1 branch: no step there)
    f = max(f, 0)
    g = soft + (g - soft) * f
    if finite(gMin) then g = max(g, gMin) end
    if not finite(gap) or not M.comfortOn(gap, g, v, vL, held) then return nil, g end
    local gE = gT + max(0, vL * vL * (1 / (2 * a) - 1 / (2 * Dmax)))
    if finite(gMin) then gE = max(gE, gMin) end
    local x = gap - gE
    local dv = M.COMFORT_K * x
    if x > 0 then dv = min(dv, sqrt(2 * min(M.CLOSE_A, M.CLOSE_K * a) * x)) end
    return max(0, vL + dv + (M.COMFORT_K * (gap - gHard) - dv) * f), g
  end
  if finite(gMin) then g = max(g, gMin) end
  if not finite(gap) or not M.comfortOn(gap, g, v, vL, held) then return nil, g end
  return max(0, vL + M.COMFORT_K * (gap - g)), g
end

return M
