-- fearless/grip: the learned grip in the car's profile, pure (no game API;
-- docs/v0.3.5-grip-plan.md 3.2-3.4, 3.8 and 8 task 3). fearless/learn's
-- observations (steady / loss) become per-bin values in profile.surfaces,
-- and the queries answer "the limit on this surface, in this direction, at
-- this speed". The values are ratios to the game's friction estimate,
-- k = a / (mu_game * g) with mu_game = obj:getStaticFrictionCoef() during the
-- observation (3.2), so the limit is f * k * mu_game * g.
--
-- profile.surfaces[<material name>][<dir>] = NBINS bins (a dense array, one
-- per fearless/learn speed bin); a bin is a dense array
--   {ok, est, c, own, game_ai, loss}
-- ok = the measured ratio, est = the limit estimate (always >= ok, <= K_MAX),
-- c = the confidence 0..1, then the counts of the own AI's and the game AI's
-- steady observations and of the losses applied (3.3), each capped at
-- COUNT_MAX. The menu's confirmations of a bin are read from its c
-- (G.confirmed, 0.4.7). A bin whose counts are all 0 has no data of its own. Numbers
-- are rounded to 3 decimals and the counts capped so 8 surfaces x 3
-- directions x 5 bins fit profile.literal's 8 kB with room for the steer and
-- gear parts of tasks 5-6 (task 3b test); the per-bin event counts live in
-- the bins alone (no stats.bins copy).
--
-- Only observations change a bin; time never raises anything (3.4, "jumi").
--
-- The limit search (3.3, 3.4 "Rajanhaku omana riskibudjettinaan", 8 task 4):
-- the client's "Fearless" line (9 question 1 = C, bold) is that the own AI
-- looks for its lateral limit itself. A lateral bin of 0-50 m/s with full
-- confidence whose own-AI steady period held the limit in a bend that may
-- search (vown's probeOk for >= AT_LIMIT_SHARE of it, the steady's `probe`)
-- raises est by PROBE_STEP (why "probe"), at most once per PROBE_T s per bin
-- (0: the next bend that qualifies searches again). The estimate before it
-- (`pre`) is kept in the run's search state (G.newProbeRun, not in the
-- profile): a probe_abort (learn's early signs) takes est back to it, a loss
-- caps est at it, and both pause the search in that bin for PROBE_PAUSE_S
-- (every loss does, in every direction and from either driver). Each loss or
-- abort also halves the bin's step for the rest of the run (10 % -> 5 % ->
-- 2.5 %, PROBE_STEP_MIN; the run's state, not the profile): the first search
-- of a run stays the client's bold step, near the limit the step refines (8
-- task 4c: a 10 % step overshot the fake car's limit by 3-5 %). The braking
-- and accelerating bins and the bins from 50 m/s up rise only by the
-- measured ok.
local L = require("fearless/learn")

local G = {}

local floor, max, min = math.floor, math.max, math.min

-- Constants (docs/v0.3.5-grip-plan.md) --------------------------------------------------

G.K0 = 0.57          -- the ratio without data: 0.6 * 0.95 of today's vown.limit() (3.2)
G.K_MAX = 1.3        -- est ceiling against measurement errors, not a physical limit (3.3)
G.F_BASE = 0.70      -- f = min(cap, F_BASE + F_CONF * c): c 0 = today's 0.70 (3.3)
G.F_CONF = 0.30
G.C_STEP = 0.1       -- confidence per own-AI steady period at the limit (3.4)
G.C_LOSS = 0.3       -- confidence lost per grip loss (3.4)
G.LOSS_KEEP = 0.97   -- a loss caps est at 0.97 of the ratio at its onset (3.4) ...
G.LOSS_CUT = 0.8     -- ... but one loss cuts est by at most 20 % (a noisy slide at a low
                     -- acceleration must not halve it; repeated losses still take it down)
G.K_FLOOR = 0.15     -- a loss never takes est under this
G.LOSS_MIN_SHARE = 0.5 -- a loss whose onset asked under this share of est (a0 < 0.5 * est * mu * g)
                     -- is no evidence of the limit (a line error on a straight, a bump, a
                     -- steering transient: game test 24.11., a "line" loss at 0.07 m/s2 at
                     -- 26 m/s cut gravel's est 0.46 -> 0.37): est and ok stay, confidence drops
-- A line error alone (learn's sign "line": off the line by LINE_LOSS in a bend
-- the plan takes at its curve limit) is grip evidence only from this ratio up
-- (a0 >= LINE_MIN_K * mu * g): the plan's limit without data (F_BASE * K0,
-- today's vown.limit()). Under it the plan's own limit was the learned est,
-- not the tyres', and running wide there is the steering's lag behind the
-- line: game test 25.11. ("nine", mu 1.46-1.58), 38 line losses at a0 of a
-- median 0.15 * mu * g with the rear slip under 1.5 deg, no countersteer and
-- no yaw sign took the lateral est 0.57 -> 0.18 over 60 km while the car never
-- slid; the bends then ran at sqrt(0.18 / 0.57) = 0.56 of a fresh profile's
-- speed. Such a loss changes nothing in the bin (est, ok, c, counts, the
-- search); the slide, countersteer and understeer signs and an uncontrolled
-- slide (lost) cut as before, and fearless_vown's recovery still answers it.
-- 0.4.2 re-review 2: a0 is the realised acceleration, low also when the
-- tyres saturated under a higher demand (and understeer's sign needs the
-- steering to grow): the loss is skipped only when the lateral acceleration
-- asked at its onset (learn's aNeed) is under the same limit too. Without
-- aNeed it counts (the safe side).
G.LINE_MIN_K = G.F_BASE * G.K0
-- The own AI's lateral loss where the driving line itself asked under the same
-- limit (learn's aPath < LINE_MIN_K * mu * g: a straight or a gentle bend,
-- 0.4.3 A1a) is no lateral evidence, a slide episode "lost" included: the
-- slide came from the throttle, the steering loop or a bump (game log 26.11.,
-- a full-throttle launch on a straight weaving +-5-8 deg took the lateral est
-- 0.57 -> 0.36). The lateral bin stays entirely unchanged (est, ok, the
-- confidence c and the counts; no search pause or step halving; why
-- "path_low", nothing changed, like line_low): a lower c would slow every
-- bend (the cap's 0.70 + 0.30 c, the customer's "unnecessary slowing").
-- With a known aPath this rule runs first, before line_low and the other
-- loss rules. vown's own recovery still answers the slide. A power one (learn's power: the plan accelerated hard or traction
-- control cut) that is a real rear slide (POWER_WHY) is a loss of the accelerating bin of the same surface and bin
-- instead ("power_slide": est at most LOSS_CUT of it, no a0 term: a0 is
-- lateral), so the next launches ask less throttle. Without aPath (the game
-- AI, older callers) a loss counts as before.
-- The whys of a real rear slide: only these under power cut the accelerating
-- bin; a "yaw" or "line" loss with a low aPath is path_low even under power
-- (a noise-level understeer sign at a launch is no power slide).
G.POWER_WHY = {beta = true, countersteer = true, slide_cost = true, slide_lost = true}
G.ABS_MIN_SHARE = L.ABS_MIN_SHARE -- an ABS braking loss counts from this share of the plan's braking up (0.4.3 M)
G.COUNT_MAX = 9999   -- a bin's counts stop here (profile size)
G.CAP_MAX = 1.0      -- the menu cap when none is given (vown CAP_MAX)
-- The limit search (3.4, 9 question 1 = C: "Fearless", tune later if too bold)
G.PROBE_STEP = 0.10    -- a successful search bend raises est by 10 % (the run's first step)
G.PROBE_STEP_MIN = 0.025 -- a bin's step halves per loss or abort in the run down to this
G.PROBE_T = 0          -- s between two searches of one bin (0: the next qualifying bend)
G.PROBE_PAUSE_S = 60   -- s without a search in a bin after its loss or abort (3.4, 3.8)
G.PROBE_MAX_BIN = 3    -- bins 1-3 (< 50 m/s) search; from 50 m/s up only ok raises est (3.3)
G.PROBE_HOLD = 0.93    -- a search bend held a median of >= 0.93 * k * mu * g, k = the limit it
                       -- drove by at its mean speed (between the bins' centres) but at most the
                       -- bin's est: a lower bin next to it would else hold it back for good. The
                       -- plan's 0.97 is never reached on the fake car: its median holds 0.95-0.96
                       -- of the limit (the speed loop runs ~2.5 % under a bend's plan speed and the
                       -- smoothed line's curvature varies along the bend)
-- The slide credit (0.4.7, the client 29.11.: a rear-wheel-drive car takes a
-- gravel road with the tyres spinning and a little sideslip, the rally style;
-- approved "with conditions"). A controlled slide ("ok") of the own AI on a
-- loose surface in a bend the plan took at its curve limit confirms the
-- lateral limit a little: C_SLIDE to that lateral bin's c only (ok, est and
-- the search untouched; braking and accelerating bins never), only while c is
-- under CREDIT_C_MAX and never over it, once per bend, never while frozen,
-- only to a bin with its own lateral evidence (an own steady or a measured
-- ok: an empty bin keeps inheriting its est) and not within CREDIT_QUIET_S of
-- the end of a lost or cost slide (or of a counted lateral loss) in the same
-- bin, on a continuous clock across runs (G.quiet). The episode's gates: the plan at the curve limit for
-- AT_LIMIT_SHARE of it and its line's demand from LINE_MIN_K * mu * g up, a
-- peak slip angle of at most CREDIT_BETA_DEG, a line error of at most
-- CREDIT_LINE, no speed deficit known over SLIDE_COST (no cost), the
-- countersteer under CREDIT_CS, traction control never under CREDIT_TCS_MIN
-- (saturated: most of the torque cut, wheelspin past any traction), not in
-- the air. c raises f (+0.015 of the share per credit), so it stays capped.
G.C_SLIDE = 0.05
G.CREDIT_C_MAX = 0.5
G.CREDIT_QUIET_S = 60
G.CREDIT_BETA_DEG = 12
G.CREDIT_LINE = 0.5      -- m
G.CREDIT_CS = 0.9        -- the countersteer weight (plan.slide)
G.CREDIT_TCS_MIN = 0.3   -- the traction control coefficient
-- Evidence above the plan (q138, gravel night 11-12.12.: the lateral est sat at
-- the 0.57 prior for 15 min while the car held 5.6-9 m/s^2 and slid at 6-12,
-- the plan using 35-40 % of the grip; and 67 ABS activations in one run each
-- cut the brake est by 20 % though the tyres gave 5-8 m/s^2 against a plan of
-- 2-2.8). The plan stays under est, so a steady period never exceeds it: the
-- sustained acceleration at a controlled slide's onset or the deceleration
-- from a clean ABS episode on loose ground above est * mu * g is what the tyres
-- gave, and raises est (never ok: nothing was held steadily) to
-- EVIDENCE_SHARE of it, at most EVIDENCE_STEP of est per observation, K_MAX
-- at most. It works on a bin without data (the cold start: a bin at the prior
-- that no steady period ever reaches), which then holds its own est. Cut as
-- before by every real loss (slide_lost, cost, yaw, a lock without ABS).
G.EVIDENCE_SHARE = 0.9
G.EVIDENCE_STEP = 0.2
G.DIRS = {"lat", "brake", "accel"}
G.NBINS = #L.SPEED_BINS + 1
-- bin fields
G.OK, G.EST, G.C, G.N_OWN, G.N_GAME, G.N_LOSS = 1, 2, 3, 4, 5, 6
G.BIN_LEN = 6

local OK, EST, C, N_OWN, N_GAME, N_LOSS = G.OK, G.EST, G.C, G.N_OWN, G.N_GAME, G.N_LOSS
local DIR_SET = {}
for _, d in ipairs(G.DIRS) do DIR_SET[d] = true end

-- The bins' centre speeds (m/s): the middle of each bin; the last (open)
-- bin's centre is as far above its lower edge as the bin below's half
-- width (0-15, 15-30, 30-50, 50-80, 80+ -> 7.5, 22.5, 40, 65, 95; 3.3).
G.CENTERS = {}
do
  local edges = L.SPEED_BINS
  local lo = 0
  for i, hi in ipairs(edges) do
    G.CENTERS[i] = (lo + hi) / 2
    lo = hi
  end
  local n = #edges
  local half = n >= 2 and (edges[n] - edges[n - 1]) / 2 or edges[n] / 2
  G.CENTERS[n + 1] = edges[n] + half
end

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function round3(x) return floor(x * 1000 + 0.5) / 1000 end

-- Bins ----------------------------------------------------------------------------------

function G.newBin() return {0, 0, 0, 0, 0, 0} end

function G.hasData(b)
  return type(b) == "table" and ((b[N_OWN] or 0) + (b[N_GAME] or 0) + (b[N_LOSS] or 0)) > 0
end

-- The bin's confirmations (0.4.7, the menu): what its confidence holds now,
-- floor(c / C_STEP) (a steady at the limit is one, two slide credits are one;
-- a loss that cut c takes them back). Read from c, so the bin keeps its 6
-- fields and older profiles read the same way.
function G.confirmed(b)
  if not G.hasData(b) or not num(b[C]) or b[C] <= 0 then return 0 end
  return floor(b[C] / G.C_STEP + 1e-9)
end

local function dirBins(profile, surf, dir)
  local s = type(profile) == "table" and type(profile.surfaces) == "table" and profile.surfaces[surf] or nil
  local bins = type(s) == "table" and s[dir] or nil
  return type(bins) == "table" and bins or nil
end

-- The effective est and c per bin: a bin with data has its own, a bin
-- without data the bin below's est (the first: K0) and c 0 (3.3).
local function effective(bins)
  local e, c = {}, {}
  for i = 1, G.NBINS do
    local b = bins and bins[i]
    if G.hasData(b) then
      e[i], c[i] = b[EST], b[C]
    else
      e[i], c[i] = i > 1 and e[i - 1] or G.K0, 0
    end
  end
  return e, c
end

-- k (est) and c at speed v: linear between the bins' centres, constant
-- outside them. Unknown surface or no data: K0 and 0.
local function atRaw(profile, surf, dir, v)
  if type(surf) ~= "string" or not DIR_SET[dir] then return G.K0, 0 end
  local bins = dirBins(profile, surf, dir)
  if not bins then return G.K0, 0 end
  local e, c = effective(bins)
  local cs, n = G.CENTERS, G.NBINS
  v = num(v) and v or 0
  if v <= cs[1] then return e[1], c[1] end
  if v >= cs[n] then return e[n], c[n] end
  for i = 1, n - 1 do
    if v < cs[i + 1] then
      local t = (v - cs[i]) / (cs[i + 1] - cs[i])
      return e[i] + (e[i + 1] - e[i]) * t, c[i] + (c[i + 1] - c[i]) * t
    end
  end
  return e[n], c[n]
end

-- (0.4.19, 72) The accelerating direction's planning floor: the plan reads
-- at least ACCEL_PLAN_FLOOR of mu * g as k there, whatever the bins learned
-- (they keep their own est down to K_FLOOR). Traction control and the slide
-- hold meter the wheels, so a low accelerating est only slowed the plan:
-- the 0.4.17 Italy drive (spz_hl2_junker, 18 cuts, no raise: power_slide
-- 0.57 -> 0.15) planned ~1.6 m/s^2 where the car did 2.1 at its pedal, its
-- median speed half of the same driver's Finnish roads.
G.ACCEL_PLAN_FLOOR = 0.35
function G.at(profile, surf, dir, v)
  local k, c = atRaw(profile, surf, dir, v)
  if dir == "accel" and k < G.ACCEL_PLAN_FLOOR then k = G.ACCEL_PLAN_FLOOR end
  return k, c
end

local function shareOf(c, cap)
  cap = num(cap) and cap or G.CAP_MAX
  return min(cap, G.F_BASE + G.F_CONF * c)
end

-- The style's prior for the share of mu * g the plan uses while a bin is not
-- confirmed (0.4.3 M; style.gripShare, nil: none). Without data f * k is
-- F_BASE * K0 = 0.40, and the confidence that would raise it comes only from
-- steady periods at that limit, which the plan's curve entries never give:
-- the tight bends ran at 0.53 g and the braking began 430 m early (game log
-- 26.11.). The prior is a floor of the planned share: laterally in full up to
-- PRIOR_LAT_V1 and blended linearly from there to the share without it at
-- PRIOR_LAT_V2, nothing from PRIOR_LAT_V2 up (the gentle fast bends stay as
-- they were, and the bend limit has no step in speed: a step at one speed
-- made the plan's limit jump where a bend's speed crossed it); for braking at
-- every speed, but only where the caller asks for it (brakePrior: the ramps
-- into a bend, fearless/speed opts.curveBrake; a stop, a window's end, the
-- car ahead's stopping point and every check keep today's braking, 0.4.3 5b:
-- the prior on every braking moved the stops and the window-end cruises);
-- the accelerating direction never. It scales with k / K0 under
-- K0, so a learned loss still cuts the bin below it (a real slide wins), and
-- with a menu cap under F_BASE as the cap scales today's share. A fully
-- confirmed bin (c = 1: its f * k is measured) does not take it; the
-- prior's weight fades out linearly over the last PRIOR_C_FADE of c (G.at
-- interpolates c over speed, so a cut-off at c = 1 made the bend limit
-- step where a confirmed bin's centre met a partly confirmed one, 0.4.3 5b).
G.PRIOR_C_FADE = 0.1 -- the prior's weight is clamp((1 - c) / PRIOR_C_FADE, 0, 1) times the speed's
G.PRIOR_LAT_V1 = 20 -- m/s: the lateral prior holds in full up to this speed ...
G.PRIOR_LAT_V2 = 30 -- m/s: ... and blends out linearly up to this one
G.PRIOR_LAT_V = G.PRIOR_LAT_V2 -- m/s: from here no lateral prior

-- The prior's weight in dir at speed v: braking 1 when brakePrior (else 0);
-- laterally 1 up to PRIOR_LAT_V1, linear to 0 at PRIOR_LAT_V2; 0 accelerating.
function G.priorWeight(dir, v, brakePrior)
  if dir == "brake" then return brakePrior == true and 1 or 0 end
  if dir ~= "lat" or not num(v) or v >= G.PRIOR_LAT_V2 then return 0 end
  if v <= G.PRIOR_LAT_V1 then return 1 end
  return (G.PRIOR_LAT_V2 - v) / (G.PRIOR_LAT_V2 - G.PRIOR_LAT_V1)
end

-- Whether the style's prior may apply on surf (0.4.3 5b): not on a loose
-- class (learn.lua's CLASS: dirt, gravel, sand, grass, snow, ...), where the
-- prior has no measured evidence (it was measured on asphalt) and an
-- unconfirmed gravel bin then entered the bends too fast. Asphalt and an
-- unknown surface (nil: the game's roads are asphalt, and at a run's start
-- the contact is not known yet) keep it.
function G.priorOn(surf)
  return L.surfaceClass(surf) ~= "loose"
end

local function priorShare(prior, dir, v, k, c, cap, brakePrior, surf)
  if not num(prior) or prior <= 0 or not num(c) or not G.priorOn(surf) then return nil end
  local w = G.priorWeight(dir, v, brakePrior) * max(0, min(1, (1 - c) / G.PRIOR_C_FADE))
  if w <= 0 then return nil end
  cap = num(cap) and cap or G.CAP_MAX
  return prior * min(1, k / G.K0) * min(1, cap / G.F_BASE), w
end

-- {k, c, f, fp}: the limit on surf in dir at speed v is f * k * mu_game * g;
-- the plan drives by fp * k * mu_game * g, fp = f unless the style's prior
-- (above) is higher, then fp * k = f * k + w * (prior share - f * k). An empty profile or an
-- unknown surface gives k = K0, c = 0, f = min(cap, 0.70): without a prior
-- exactly today's vown.limit(). brakePrior: the braking takes the prior (a
-- ramp into a bend); without it the braking is today's. A loose surf takes
-- no prior (G.priorOn); in mixed contact minLimit then takes its bin.
function G.limit(profile, surf, dir, v, cap, prior, brakePrior)
  local k, c = G.at(profile, surf, dir, v)
  local f = shareOf(c, cap)
  local fp = f
  local p, w
  if k > 0 then p, w = priorShare(prior, dir, v, k, c, cap, brakePrior, surf) end
  if p and p > f * k then fp = (f * k + w * (p - f * k)) / k end
  return {k = k, c = c, f = f, fp = fp, dir = dir}
end

-- (0.4.8 N3, N5) The racing pass's share: an overtake plans and drives
-- (fearless_vown dirLimit's g.race, fearless/watch's wish) with fp * k =
-- max(the ordinary fp * k, the learned estimate in full under the menu cap,
-- RACE * min(1, k / K0) of mu * g scaled by the cap), RACE = RACE_LOOSE on a
-- loose surface (G.priorOn false: no style prior there) and RACE_PAVED on a
-- paved one (learn's class asphalt), so a learned loss still cuts it (as the
-- prior's k / K0). An unknown surface (no contact yet, an unlisted material)
-- keeps the ordinary share, and in mixed contact it then limits. Only the
-- bends and the braking (lim.dir lat / brake, G.limit's dir; none given:
-- both): the acceleration keeps the ordinary share on every surface (N5:
-- asphalt's racing 0.7 mu g of acceleration overplanned the power and broke
-- the pass's timing, and gravel's 0.8 * 0.55 = 0.44 g out-planned asphalt's
-- ordinary 0.40 g, the shadow's wish faster on gravel; the pass's measured
-- envelope, passAccel, still raises it). N3, gravel: the customer's
-- clean gravel passes (30.11. shadow drive 19:13-19:19, mu 0.71): lateral p95
-- 6.3 m/s^2 (0.9 mu g), braking p95 5.6; the 0.7 share planned 0.40 mu g
-- (2.8 m/s^2) and was slower in the bends than the traffic it was to pass
-- (horizon / gain for 5 min, drive 3 18:57-19:02). N5, asphalt: with the
-- racing share on gravel only, the same car on the same road planned faster
-- bends on gravel (0.8 * 0.71 = 0.57 g) than on asphalt (0.40 mu g, the
-- style prior only laterally under 30 m/s). The customer's 8 clean asphalt
-- passes of drive 3 (18:50-18:55, pull-out to return, mu 1.30, 410 samples):
-- braking with the pedal p50 / p75 / p95 0.65 / 0.71 / 0.87 mu g (8.3 / 9.1 /
-- 11.1 m/s^2), lateral p95 0.90 mu g by v * yaw rate (0.59 by the
-- accelerometer); RACE_PAVED 0.7 is his p50-p75 braking and ~0.8 of his p95
-- (as N3's 0.8 of 0.9). The order holds for the game's mu values: asphalt
-- 0.7 * 1.11..1.35 = 0.78..0.95 g over gravel 0.8 * 0.66..0.71 = 0.53..0.57 g
-- (RACE_PAVED * mu_asphalt >= RACE_LOOSE * mu_gravel down to mu_asphalt 0.81).
G.RACE_LOOSE = 0.8
G.RACE_PAVED = 0.7
function G.raceFp(lim, cap)
  local cls = type(lim) == "table" and lim.dir ~= "accel" and L.surfaceClass(lim.surf) or nil
  local race = cls == "loose" and G.RACE_LOOSE or cls == "asphalt" and G.RACE_PAVED or nil
  if not race or not num(lim.fp) or not num(lim.k) or lim.k <= 0 then
    return type(lim) == "table" and lim.fp or nil
  end
  cap = num(cap) and min(1, cap) or G.CAP_MAX
  local fk = max(cap * lim.k, race * min(1, lim.k / G.K0) * cap / G.CAP_MAX)
  return max(lim.fp, fk / lim.k)
end

-- Mixed contact (3.2): the lowest planned share fp * k over the surfaces in
-- contact. surfs: a list of material names or a set {name = anything}; a
-- name that is not a string (an unknown surface) takes the default. Empty:
-- the default. race (0.4.8 N3 fix, N5 also on paved): each surface's share is first the
-- racing pass's G.raceFp (lim.fp; lim.fp0 the ordinary share), so the
-- surface that limits the racing share is the one taken (with dirt and
-- asphalt in contact, dirt's ordinary 0.350 mu g was the minimum and its
-- racing uplift 0.702 mu g, above asphalt's 0.399 mu g braking limit).
function G.minLimit(profile, surfs, dir, v, cap, prior, brakePrior, race)
  local best
  local function one(name)
    local lim = G.limit(profile, name, dir, v, cap, prior, brakePrior)
    lim.surf = name
    if race then lim.fp0, lim.fp = lim.fp, G.raceFp(lim, cap) end
    return lim
  end
  for key, x in pairs(type(surfs) == "table" and surfs or {}) do
    local name = type(key) == "number" and x or key
    local lim = one(type(name) == "string" and name or nil)
    if not best or lim.fp * lim.k < best.fp * best.k then best = lim end
  end
  return best or one(nil)
end

-- Whether the profile holds bins for surf (a surface change then matters).
function G.hasSurface(profile, surf)
  if type(surf) ~= "string" then return false end
  for _, dir in ipairs(G.DIRS) do
    if dirBins(profile, surf, dir) then return true end
  end
  return false
end

-- A frozen copy of the profile's bins for the surfaces in surfs (a list or a
-- set as minLimit takes): limit queries on it answer as the profile did now,
-- whatever is learned later (fearless_vown compares the profile it planned
-- with against the live one).
function G.snapshot(profile, surfs)
  local out = {surfaces = {}}
  local src = type(profile) == "table" and type(profile.surfaces) == "table" and profile.surfaces or {}
  for key, x in pairs(type(surfs) == "table" and surfs or {}) do
    local name = type(key) == "number" and x or key
    local s = type(name) == "string" and src[name] or nil
    if type(s) == "table" then
      local copy = {}
      for _, dir in ipairs(G.DIRS) do
        local bins = s[dir]
        if type(bins) == "table" then
          local cb = {}
          for i = 1, G.NBINS do
            local b = bins[i]
            cb[i] = type(b) == "table" and {b[1], b[2], b[3], b[4], b[5], b[6]} or nil
          end
          copy[dir] = cb
        end
      end
      out.surfaces[name] = copy
    end
  end
  return out
end

-- Learning ------------------------------------------------------------------------------

-- The bin of surf/dir/bin, created when missing. A new bin starts with the
-- effective est it had (the bin below's, or K0), so a first observation
-- moves the limit from where it was.
local function binFor(profile, surf, dir, bin)
  if type(profile.surfaces) ~= "table" then profile.surfaces = {} end
  local s = profile.surfaces[surf]
  if type(s) ~= "table" then
    s = {}
    profile.surfaces[surf] = s
  end
  local bins = s[dir]
  if type(bins) ~= "table" then
    bins = {}
    for i = 1, G.NBINS do bins[i] = G.newBin() end
    s[dir] = bins
  end
  local b = bins[bin]
  if not G.hasData(b) then
    local e = effective(bins)
    b = G.newBin()
    b[EST] = e[bin]
    bins[bin] = b
  end
  return b
end

local function count(profile, src)
  local st = profile.stats
  if type(st) ~= "table" then
    st = {}
    profile.stats = st
  end
  if type(st.events) ~= "table" then st.events = {} end
  st.events[src] = (num(st.events[src]) and st.events[src] or 0) + 1
end

local function bump(b, i) b[i] = min(G.COUNT_MAX, b[i] + 1) end

-- The limit search's run state ----------------------------------------------------------

-- The run's search state (owned by fearless_vlearn, reset with the run; never
-- in the profile): per "surf|dir|bin" the est before the open search (pre;
-- false = no search open, the key was looked at), the sim time of the last
-- loss or abort (lossT), of the last search (probeT) and the bin's search
-- step in this run (step; nil = PROBE_STEP, halved per loss or abort).
-- 0.4.7: creditBend (the bend of the run's last slide credit).
function G.newProbeRun() return {pre = {}, lossT = {}, probeT = {}, step = {}} end

-- The slide credit's quiet time (0.4.7): per profile key, surface and
-- lateral bin the clock (ctx.clock: fearless_vlearn's vehicle sim clock,
-- running between the runs too; else ctx.t) of the last counted lateral loss
-- (not one rejected as path_low or line_low) or the end of the last lost or
-- cost slide. Module state: it outlives the run (a new run 4 s after a loss
-- must not credit the bin), not the vehicle's Lua.
G.quiet = {}
function G.resetQuiet() G.quiet = {} end

local function quietKey(profile, surf, bin)
  return (type(profile.key) == "string" and profile.key or "") .. "|" .. surf .. "|" .. bin
end

local function probeKey(surf, dir, bin) return surf .. "|" .. dir .. "|" .. bin end

-- The run's search step of a key (PROBE_STEP until a loss or abort halves it).
local function stepOf(run, key)
  local s = type(run) == "table" and type(run.step) == "table" and run.step[key]
  return num(s) and s or G.PROBE_STEP
end

-- A loss or abort in the run: the key's step halves, down to PROBE_STEP_MIN.
local function halveStep(run, key)
  if type(run) ~= "table" then return end
  if type(run.step) ~= "table" then run.step = {} end
  run.step[key] = max(G.PROBE_STEP_MIN, stepOf(run, key) / 2)
end

-- The open search's pre of a lateral bin, or nil. The first look at a key in
-- a run takes a search left open by an earlier run (c 1 and est above ok, no
-- pre: est may be unconfirmed) as one with pre = max(ok, est / (1 + PROBE_STEP)),
-- so the early abort guards it as it guards a search of this run.
local function preOf(profile, run, surf, dir, bin)
  if type(run) ~= "table" or type(run.pre) ~= "table" or dir ~= "lat" or type(surf) ~= "string" then return nil end
  local key = probeKey(surf, dir, bin)
  local pre = run.pre[key]
  if pre == nil then
    pre = false
    local bins = dirBins(profile, surf, dir)
    local b = bins and bins[bin]
    if bin <= G.PROBE_MAX_BIN and G.hasData(b) and b[C] >= 1 - 1e-9 and b[EST] > b[OK] then
      pre = max(b[OK], round3(b[EST] / (1 + G.PROBE_STEP)))
    end
    run.pre[key] = pre
  end
  return pre or nil
end

-- Whether the lateral bin of surf at speed bin `bin` is searching (an open
-- search: pre known and est above it). run: G.newProbeRun()'s state.
function G.probing(profile, run, surf, bin)
  if not L.surfaceClass(surf) or not num(bin) or bin < 1 or bin > G.NBINS or bin ~= floor(bin) then return false end
  local pre = preOf(profile, run, surf, "lat", bin)
  if not pre then return false end
  local bins = dirBins(profile, surf, "lat")
  local b = bins and bins[bin]
  return G.hasData(b) and b[EST] > pre + 1e-9
end

local function timeOf(ctx) return num(ctx.t) and ctx.t or 0 end
local function clockOf(ctx) return num(ctx.clock) and ctx.clock or timeOf(ctx) end

-- The est the evidence of a measured acceleration a0 (m/s^2) allows over the
-- current est on a surface of mu * g = g, or nil when it does not exceed est:
-- max(est, min(est * (1 + EVIDENCE_STEP), EVIDENCE_SHARE * a0 / g, K_MAX)).
function G.evidenceUp(est, a0, g)
  if not (num(est) and num(a0) and num(g) and a0 > 0 and g > 0) then return nil end
  local up = min(G.K_MAX, est * (1 + G.EVIDENCE_STEP), G.EVIDENCE_SHARE * a0 / g)
  return up > est and up or nil
end

-- Applies one observation (fearless/learn's steady / loss / probe_abort, or a
-- profiling move's limit / floor from src "profile" only, v0.3.7 plan 3.5;
-- `kind` or the learn_obs message's `what`) to the profile in place. ctx =
-- {mu, frozen, run, t, prior, cap}: mu = the game's friction estimate when the
-- observation carries none (o.mu), frozen = the profile is frozen by damage
-- (only losses and aborts act, 3.1), run = the run's search state
-- (G.newProbeRun; without it nothing searches), t its sim time (s) and prior
-- the style's gripShare and cap the menu cap the plan drove by (nil: CAP_MAX):
-- line_low's floor is the planned lateral share where the prior lifted it
-- (G.limit), else LINE_MIN_K.
-- Returns the changes {surf, dir, bin, q = "ok" | "est" | "c", old, new, why,
-- src}; a changing observation is one learning event in profile.stats
-- (events[src], 3.1; per bin the bin's own counts tell). The second result
-- is "probe_pause" when a steady would have searched but its bin's pause
-- after a loss or an abort held it back (learn_skip counts it), "line_low"
-- when a line loss under LINE_MIN_K (realised and asked) was no grip
-- evidence (nothing changed), "path_low" when an own lateral loss's line
-- asked under LINE_MIN_K (aPath, checked first; the lateral bin is left
-- unchanged, a power one cut the accelerating bin instead), "abs_low" when
-- an ABS braking loss decelerated under ABS_MIN_SHARE of the plan's braking
-- (aPlan; nothing changed), "credit_<why>" when a slide credit's candidate
-- gave none (G.creditBlock; nothing changed).
function G.apply(profile, o, ctx)
  local out = {}
  if type(profile) ~= "table" or type(o) ~= "table" then return out end
  ctx = type(ctx) == "table" and ctx or {}
  local kind = o.kind or o.what
  local dir, surf, bin = o.dir, o.surf, o.bin
  if not DIR_SET[dir] or not L.surfaceClass(surf) then return out end -- unknown: no learning (3.2)
  if not num(bin) or bin < 1 or bin > G.NBINS or bin ~= floor(bin) then return out end
  local run = type(ctx.run) == "table" and type(ctx.run.pre) == "table" and ctx.run or nil
  local key = probeKey(surf, dir, bin)
  local pre = preOf(profile, run, surf, dir, bin) -- before this observation changes the bin
  local note
  local mu = num(o.mu) and o.mu > 0 and o.mu or (num(ctx.mu) and ctx.mu > 0 and ctx.mu) or 1
  local g = mu * L.GRAVITY
  local src = (o.src == "own" or o.src == "profile") and o.src or "game_ai"
  -- a profiling move gives only limit / floor, and only it gives them (v0.3.7 plan 3.5)
  if (src == "profile") ~= (kind == "limit" or kind == "floor") then return out end
  -- a lost or cost slide's end (its log record): the bin's slide credit
  -- waits CREDIT_QUIET_S from here (0.4.7; a counted lateral loss below too)
  if dir == "lat" and kind == "slide" and (o.ctl == "lost" or o.ctl == "cost") then
    G.quiet[quietKey(profile, surf, bin)] = clockOf(ctx)
  end
  local b, why
  local function set(q, i, v)
    v = round3(v)
    if v ~= b[i] then
      out[#out + 1] = {surf = surf, dir = dir, bin = bin, q = q, old = b[i], new = v, why = why, src = src}
      b[i] = v
    end
  end
  if kind == "steady" and o.bridged == true then
    -- a loose own period that is a steady only through its bridged samples
    -- (fearless/learn, 0.4.7): it confirms the limit (c) of a bin that has its
    -- own lateral evidence, never ok, est or a search
    if ctx.frozen or src ~= "own" then return out end
    local bins = dirBins(profile, surf, dir)
    local b0 = bins and bins[bin]
    if not (G.hasData(b0) and (b0[N_OWN] > 0 or b0[OK] > 0)) then return out, "bridge_empty" end
    why = "steady_bridge"
    b = b0
    if o.atLimit == true then set("c", C, min(1, b[C] + G.C_STEP)) end
    bump(b, N_OWN)
  elseif kind == "steady" then
    if ctx.frozen or not num(o.a) or o.a <= 0 then return out end
    local atLimit = src == "own" and o.atLimit == true
    why = atLimit and "steady" or (src == "own" and "steady_free" or "game_ai")
    local k = min(G.K_MAX, o.a / g)
    b = binFor(profile, surf, dir, bin)
    set("ok", OK, max(b[OK], k))
    set("est", EST, min(G.K_MAX, max(b[EST], b[OK])))
    if atLimit then set("c", C, min(1, b[C] + G.C_STEP)) end
    bump(b, src == "own" and N_OWN or N_GAME)
    -- the open search is confirmed once the measured ok reaches its pre
    if pre and b[OK] >= pre - 1e-9 then
      run.pre[key], pre = false, nil
    end
    -- a search bend: the steady held est at the limit with full confidence
    local held = num(o.v) and min(b[EST], (G.at(profile, surf, dir, o.v))) or b[EST]
    if run and atLimit and o.probe == true and dir == "lat" and bin <= G.PROBE_MAX_BIN and b[C] >= 1 - 1e-9
      and num(o.a_med) and o.a_med >= G.PROBE_HOLD * held * g - 1e-9
      and (not run.probeT[key] or timeOf(ctx) - run.probeT[key] >= G.PROBE_T - 1e-9) then
      -- the step from est, but at most the step over the limit the bend drove
      -- by: between the bins' centres the car drives by a mix with the next bin,
      -- and a bin next to a lower one must not rise far over anything it showed
      local step = stepOf(run, key)
      local up = min(G.K_MAX, round3(b[EST] * (1 + step)), round3(held * (1 + step)))
      if up > b[EST] then
        if run.lossT[key] and timeOf(ctx) - run.lossT[key] < G.PROBE_PAUSE_S - 1e-9 then
          note = "probe_pause"
        else
          run.pre[key], run.probeT[key] = b[EST], timeOf(ctx)
          why = "probe"
          set("est", EST, up)
        end
      end
    end
  elseif kind == "loss" then
    local lineMin = G.LINE_MIN_K * g - 1e-9
    -- the own lateral loss on a line that asked no lateral grip first (before
    -- line_low and the other rules: the path decides when it is known)
    if dir == "lat" and src == "own" and num(o.aPath) and o.aPath < lineMin then
      if o.power == true and G.POWER_WHY[o.why] then
        -- a power slide: the accelerating bin's loss (searches follow the loss rules)
        why, dir, key = "power_slide", "accel", probeKey(surf, "accel", bin)
        pre = preOf(profile, run, surf, dir, bin)
        b = binFor(profile, surf, dir, bin)
        set("est", EST, min(b[EST], max(G.LOSS_CUT * b[EST], G.K_FLOOR)))
        if pre then set("est", EST, min(b[EST], pre)) end
        set("ok", OK, min(b[OK], b[EST]))
        set("c", C, max(0, b[C] - G.C_LOSS))
        bump(b, N_LOSS)
        if run then
          run.pre[key], run.lossT[key] = false, timeOf(ctx)
          halveStep(run, key)
        end
        if #out > 0 then count(profile, src) end
      end
      -- otherwise no lateral evidence: the lateral bin stays as it is (est,
      -- ok, c, counts; no search pause nor step halving), like line_low. A
      -- lower c would slow every bend (the cap's 0.70 + 0.30 c).
      return out, "path_low"
    end
    -- line_low's floor follows the plan's own lateral share where the style's
    -- prior lifted it (ctx.prior, 0.4.3 M): the share G.limit gave the plan in
    -- this bin at this speed (fp * k, the prior blended by speed and by c, with
    -- the bin's learned k and the menu cap ctx.cap), so running wide under it
    -- with no slide sign is still the steering's lag behind the line, not the
    -- tyres' limit. Where the prior did not lift the plan over f * k (a
    -- confirmed bin, a loose surface, from PRIOR_LAT_V2 up, a cap or a learned
    -- k below it) the plan drove by its measured share: LINE_MIN_K as before
    -- (0.4.3 5b). The path rule above keeps LINE_MIN_K: a slide on such a
    -- bend is lateral evidence.
    local lineLow = lineMin
    if dir == "lat" and num(o.v) and num(ctx.prior) then
      local lim = G.limit(profile, surf, "lat", o.v, ctx.cap, ctx.prior)
      if lim.fp > lim.f + 1e-12 then lineLow = max(lineMin, lim.fp * lim.k * g - 1e-9) end
    end
    if o.why == "line" and o.lost ~= true and not (num(o.a0) and o.a0 >= lineLow)
      and num(o.aNeed) and o.aNeed < lineLow then
      return out, "line_low"
    end
    -- an ABS braking loss at a light braking (0.4.3 M): ABS or the lock
    -- limiter acting while the car decelerated under ABS_MIN_SHARE of the
    -- braking the plan allowed there (aPlan: the plan's braking limit, its
    -- stopping capability with a measured deficit included) is a wheel at a
    -- bump or a light pedal's lock limiter, not the tyres' limit (game log
    -- 26.11., losses at 0.96-4.23 m/s2 on mu 1.32 cut the braking bins 3-4
    -- 0.57 -> 0.46): nothing changes. Without aPlan it counts (the safe side).
    -- (fearless/learn keeps such a period's loss armed: a later deceleration
    -- from ABS_MIN_SHARE of the plan up in it is told once more, 0.4.3 5b)
    if dir == "brake" and o.why == "abs" and L.absLow(o.a0, o.aPlan) then
      return out, "abs_low"
    end
    -- an ABS activation of a car with ABS (learn's sys, q138) is what the
    -- tyres gave, not a loss: no cut, the measured deceleration raises est
    -- when it is above it (a damaged car's frozen profile learns nothing)
    if dir == "brake" and src == "own" and o.why == "abs" and o.sys == true and L.surfaceClass(surf) == "loose" then
      if ctx.frozen then return out end
      b = binFor(profile, surf, dir, bin)
      local up = G.evidenceUp(b[EST], o.a0, g)
      if not up then return out, "abs_ok" end
      why = "abs_evidence"
      set("est", EST, up)
      bump(b, N_OWN)
      if #out > 0 then count(profile, src) end
      return out
    end
    why = "loss"
    -- a counted lateral loss (not path_low / line_low above): the bin's slide
    -- credit waits CREDIT_QUIET_S from here (0.4.7)
    if dir == "lat" then G.quiet[quietKey(profile, surf, bin)] = clockOf(ctx) end
    b = binFor(profile, surf, dir, bin)
    local low = false
    local counts = num(o.a0) and o.a0 > 0 and o.a0 >= G.LOSS_MIN_SHARE * b[EST] * g - 1e-9
    if o.lost == true then
      -- an uncontrolled slide (learn's slide episode "lost", 0.4.2 9c): the
      -- safety cut, at least LOSS_CUT whatever its onset's acceleration (no
      -- loss_low exemption); 0.97 of that acceleration when it counts and is lower
      why = "slide_lost"
      local cut = G.LOSS_CUT * b[EST]
      if counts then cut = min(cut, G.LOSS_KEEP * o.a0 / g) end
      set("est", EST, min(b[EST], max(cut, G.K_FLOOR)))
    elseif counts then
      local cut = max(G.LOSS_KEEP * o.a0 / g, G.LOSS_CUT * b[EST], G.K_FLOOR)
      set("est", EST, min(b[EST], cut))
    elseif num(o.a0) and o.a0 > 0 then
      why, low = "loss_low", true
    end
    -- a loss at a low demand is no evidence of the limit: it takes
    -- confidence only. An open search keeps its est and pre (the cap at pre
    -- would undo the search), and neither the pause (lossT) nor the step's
    -- halving follows: they would treat it as the limit's evidence after all
    -- (0.4.1 review 5). Any other loss in a search: est back to at most the
    -- search's pre, the bin paused, its step halved.
    if not low then
      if pre then set("est", EST, min(b[EST], pre)) end
      set("ok", OK, min(b[OK], b[EST]))
    end
    set("c", C, max(0, b[C] - G.C_LOSS))
    bump(b, N_LOSS)
    if run and not low then
      run.pre[key], run.lossT[key] = false, timeOf(ctx)
      halveStep(run, key)
    end
  elseif kind == "limit" or kind == "floor" then
    -- a profiling move's measured result (docs/v0.3.7-profiling-plan.md 3.5,
    -- 10.4-10.5): a_ok = the best steady acceleration, a_pre = the one just
    -- before the grip ran out (limit only). The ratios are cut to K_MAX before
    -- they are set. A limit is the measured edge: est may fall to 0.97 of it
    -- (LOSS_CUT does not apply) and c = 1. A limit without a
    -- usable a_pre is a floor: ok and est rise to the measured, c stays. A limit
    -- under an older ok lowers ok too (as a loss does), so 10.4 holds on a
    -- learned profile as well. A frozen
    -- (damaged) car measures nothing.
    if ctx.frozen then return out end
    local kOk = num(o.a_ok) and o.a_ok > 0 and min(G.K_MAX, o.a_ok / g) or 0
    local kPre = kind == "limit" and num(o.a_pre) and o.a_pre > 0 and min(G.K_MAX, o.a_pre / g) or nil
    b = binFor(profile, surf, dir, bin)
    if kPre then
      why = "profile_limit"
      -- rounded down: the allowed f * est * mu * g stays <= 0.97 * a_pre (10.4);
      -- a steady period that ran up to the loss (a slow ramp) is cut to it too
      local kKeep = floor(G.LOSS_KEEP * kPre * 1000 + 1e-6) / 1000
      set("ok", OK, min(max(b[OK], kOk), kKeep))
      set("est", EST, min(G.K_MAX, kKeep))
      set("c", C, 1)
      bump(b, N_LOSS)
    else
      why = "profile_floor"
      set("ok", OK, max(b[OK], kOk))
      set("est", EST, min(G.K_MAX, max(b[EST], b[OK])))
      bump(b, N_OWN)
    end
    -- a measured limit closes the bin's open search (its est is measured now)
    if run and pre then run.pre[key] = false end
  elseif kind == "slide_credit" then
    local block = G.creditBlock(profile, o, ctx, run, key, g)
    -- sustained acceleration at the onset raises est (q138): also on a bin
    -- without data or with c at its credit cap, not for a slide born in a bend
    -- overshoot's window (o.noRaise, fearless_vlearn)
    local r = type(o.gate) == "table" and o.gate or o
    local rise
    if not o.noRaise and num(r.aEvidence) and not G.creditBlock(profile, o, ctx, run, key, g, true) then
      local gg = num(r.mu) and r.mu > 0 and r.mu * L.GRAVITY or g
      local bins = dirBins(profile, surf, dir)
      local b0 = bins and bins[bin]
      rise = G.evidenceUp(G.hasData(b0) and b0[EST] or effective(bins)[bin], r.aEvidence, gg)
    end
    if block and not rise then return out, "credit_" .. block end
    b = binFor(profile, surf, dir, bin)
    if not block then
      why = "slide_credit"
      set("c", C, min(G.CREDIT_C_MAX, b[C] + G.C_SLIDE))
    end
    if rise then
      why = "slide_evidence"
      set("est", EST, rise)
      bump(b, N_OWN)
    end
    run.creditBend = o.bend
  elseif kind == "probe_abort" then
    -- the early signs of a search going too far (learn): est back to pre, a
    -- pause; c stays (no slide happened)
    if not pre then return out end
    why = "probe_abort"
    b = binFor(profile, surf, dir, bin)
    set("est", EST, min(b[EST], max(b[OK], pre)))
    run.pre[key], run.lossT[key] = false, timeOf(ctx)
    halveStep(run, key)
  else
    return out
  end
  if #out > 0 then count(profile, src) end
  return out, note
end

-- Why a slide credit's candidate (fearless/learn's kind "slide_credit") gives
-- no credit (nil: it does; 0.4.7, the gates above). key: its lateral bin's
-- probe key, g = mu * g.
function G.creditBlock(profile, o, ctx, run, key, g, forEst)
  if o.src ~= "own" then return "src" end
  if o.dir ~= "lat" or L.surfaceClass(o.surf) ~= "loose" then return "surface" end
  if o.mixed then return "mixed" end
  if o.hazard then return "hazard" end
  if ctx.frozen then return "frozen" end
  if not run then return "run" end
  -- the raw values (learn's gate; the log's are rounded), else the fields
  local r = type(o.gate) == "table" and o.gate or o
  if o.ctl ~= "ok" or (num(r.v_loss) and r.v_loss > L.SLIDE_COST)
    or (not forEst and not num(r.v_loss)) then return "cost" end
  if not forEst and (not num(r.lim_share) or r.lim_share < L.AT_LIMIT_SHARE) then return "limit" end
  -- the line's demand against the raw friction (the re-review: 1.00049 logged 1.000 let a lower one pass)
  if num(r.mu) and r.mu > 0 then g = r.mu * L.GRAVITY end
  if not num(r.aPath) or r.aPath < G.LINE_MIN_K * g then return "path" end
  if not num(r.beta_max) or r.beta_max > G.CREDIT_BETA_DEG then return "beta" end
  if not num(r.line_max) or r.line_max > G.CREDIT_LINE then return "line" end
  if not num(r.cs_max) or r.cs_max >= G.CREDIT_CS then return "countersteer" end
  if num(r.tcs_min) and r.tcs_min < G.CREDIT_TCS_MIN then return "tcs" end
  if o.air then return "air" end
  local bins = dirBins(profile, o.surf, "lat")
  local b = bins and bins[o.bin]
  -- the est's raise (forEst, q138) needs neither the bin's own evidence nor room in c
  if not forEst then
    if not (G.hasData(b) and (b[N_OWN] > 0 or b[OK] > 0)) then return "empty" end
    if b[C] >= G.CREDIT_C_MAX - 1e-9 then return "cap" end
  end
  if o.bend == nil or run.creditBend == o.bend then return "bend" end
  local bad = G.quiet[quietKey(profile, o.surf, o.bin)]
  if bad and clockOf(ctx) - bad < G.CREDIT_QUIET_S then return "recent" end
  return nil
end

-- Checking and summary ------------------------------------------------------------------

local function validBin(b)
  if type(b) ~= "table" or #b ~= G.BIN_LEN then return false end
  for i = 1, G.BIN_LEN do
    if not num(b[i]) or b[i] < 0 then return false end
  end
  return b[OK] <= b[EST] + 1e-9 and b[EST] <= G.K_MAX + 1e-9 and b[C] <= 1 + 1e-9
end

-- true, or nil and the first broken path (profile.validate's surfaces check).
-- Directions other than DIRS are kept unchecked (forward compatible).
function G.validSurfaces(surfaces)
  if surfaces == nil then return true end
  if type(surfaces) ~= "table" then return nil, "surfaces" end
  for name, s in pairs(surfaces) do
    if type(name) ~= "string" or type(s) ~= "table" then return nil, "surfaces." .. tostring(name) end
    for _, dir in ipairs(G.DIRS) do
      local bins = s[dir]
      if bins ~= nil then
        local path = "surfaces." .. name .. "." .. dir
        if type(bins) ~= "table" or #bins ~= G.NBINS then return nil, path end
        for i = 1, G.NBINS do
          if not validBin(bins[i]) then return nil, path .. "." .. i end
        end
      end
    end
  end
  return true
end

-- The number of learned surfaces, the best confidence over their bins (nil
-- while nothing is learned) and per surface {surf, n = its confirmations over
-- every direction and bin (G.confirmed), best = its best confidence or nil},
-- the most confirmed first (then by name).
function G.summary(profile)
  local n, best, list = 0, nil, {}
  local surfaces = type(profile) == "table" and type(profile.surfaces) == "table" and profile.surfaces or {}
  for name, s in pairs(surfaces) do
    n = n + 1
    local one = {surf = tostring(name), n = 0}
    for _, dir in ipairs(G.DIRS) do
      local bins = type(s) == "table" and s[dir] or nil
      for _, b in ipairs(type(bins) == "table" and bins or {}) do
        if G.hasData(b) and num(b[C]) then
          if best == nil or b[C] > best then best = b[C] end
          if one.best == nil or b[C] > one.best then one.best = b[C] end
          one.n = one.n + G.confirmed(b)
        end
      end
    end
    list[#list + 1] = one
  end
  table.sort(list, function(a, b)
    if a.n ~= b.n then return a.n > b.n end
    return a.surf < b.surf
  end)
  return n, best, list
end

G.SUMMARY_SURFS = 4 -- the menu's line names this many surfaces, then "+N more"

-- The menu's one-line grip text (0.4.7): "no grip learned yet", or per
-- learned surface its confirmations ("not yet confirmed" while none), the best
-- confidence last when any bin has some, e.g. "2 surfaces learned:
-- DIRT_DUSTY 1 confirmed limit, ASPHALT 12 confirmed limits (best confidence 40%)".
function G.summaryText(profile)
  local n, best, list = G.summary(profile)
  if n == 0 then return "no grip learned yet" end
  local parts = {}
  for i, one in ipairs(list) do
    if i > G.SUMMARY_SURFS then
      parts[#parts + 1] = string.format("+%d more", #list - G.SUMMARY_SURFS)
      break
    end
    local k = one.n
    parts[#parts + 1] = one.surf .. (k > 0 and string.format(" %d confirmed %s", k, k == 1 and "limit" or "limits")
      or " not yet confirmed")
  end
  local text = string.format("%d %s learned: %s", n, n == 1 and "surface" or "surfaces", table.concat(parts, ", "))
  if best and best > 0 then text = text .. string.format(" (best confidence %d%%)", floor(best * 100 + 0.5)) end
  return text
end

return G
