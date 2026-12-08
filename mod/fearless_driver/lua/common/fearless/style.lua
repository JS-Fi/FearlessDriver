-- fearless/style: the own driver's traffic style parameters in one place
-- (docs/v0.4-traffic-plan.md 1, 3.1). Pure data, no game globals. Modules
-- that handle traffic take a style table as a parameter and never read these
-- values themselves, so later driving styles are new tables here.
local M = {}

-- "Fearless": the bold overtaker (the customer's 0.4 line, plan 1).
M.fearless = {
  -- Following (plan 3.6 and 10.2)
  minGap = 4,          -- m: the least bumper gap to a car ahead (also behind its stopping point)
  headway = 0.5,       -- s: the comfort gap v * headway (a target, not the safety bound, 10.2)
  followT = 0.5,       -- s: the wanted time gap behind a moving lead not braking hard (q117, the owner's 7.12.: "far
                       -- too long"; fearless/guard followGap: 0.3 .. 1.2 s, at least 5 m); headway and followSlack
                       -- size the gap behind a lead braking hard, standing or unknown
  leadDecelMax = 10,   -- m/s^2: the upper bound of a leader's braking (its stopping point, 10.2)
  obsDelay = 0.1,      -- s: the observation delay added to the reaction time (10.2, 10.3)
  followSlack = 0.25,  -- s: the comfort gap's margin v * followSlack over the safety bound, so the
                       -- car ahead's hard stop does not bind in steady following (10.2)
  -- Vehicle guard (plan 3.4, 10.3; fearless/guard)
  guardHorizon = 4,    -- s: the swept conflict check's horizon
  guardLat0 = 0.2,     -- m: the guard's sideways uncertainty at t = 0 (fearless/traffic UNC_LAT0 0.5
                       -- would grow a box 0.5 m at once: a pass 0.5-0.6 m beside a car would brake).
                       -- 0.2 m covers the 10 Hz observation and the measurement's error; the
                       -- uncertainty still grows UNC_LAT_RATE a second
  -- Overtaking (plan 3.7, 10.4, 10.9)
  passGain = 1,        -- m/s: own wish speed over the leader's that makes a pass worth it (0.4.6 G, the
                       -- customer's decision 29.11. "Kyllä, kaikki": 2 -> 1; the gravel holds sat at 1.6-1.9)
  runT = 1.0,          -- s: the run (q122): a wanted pass keeps the speed up to a slower car until the last braking
                       -- point plus this much time of the closing speed (vown VEH.runHold; the code's least is 0.4 s)
  stretchT = 12,       -- s: a pass whose passed car speeds up goes on, its return moved, while it gets by within this (q122)
  passGap = 5,         -- m: rear bumper ahead of the passed car when the pass ends
  passMargin = 30,     -- m: meeting point of a visible oncoming car beyond the pass
  vAssume = 25,        -- m/s: the least speed assumed for an unseen oncoming car
  sightRays = 8,       -- rays a frame for the pass sight check (shared with the scan)
  sideGap = 0.5,       -- m: the least side gap to the passed car
  passSideGap = 0.35,  -- m: the bodies' gap the evader keeps to a car driven the same way while overtaking it
                       -- on a two-way road (fearless/pass probe obs.margin: in place of evade MARGIN 0.6 there;
                       -- 0.4.3 Q: a 2.1 m car behind a slow lead on a 6.6 m road); nil keeps MARGIN
  passDividerT = 0.15, -- s: a pass accepted while closing on the lead reaches the divider at least this far
                       -- ahead (vown PASS_DIVIDER_T 1 s without it; 0.4.3 Q2: the bold pass does not wait
                       -- ~1 s for it, a lead speeding up after the divider is the locked choice's). 0.4.7, the
                       -- customer's decision 29.11. "Sinun tasollesi": 0.3 -> 0.15, d3: his clean passes B and J
                       -- were held only by this gate (B at dDiv 11.2 m at 38 m/s = 0.29 s). The gate keeps its
                       -- job, a lead speeding up seen (vown PASS_DRIFT) before the car is out, over 0.15 s; a fixed
                       -- time and not one scaled with the closing speed: the drift shows in the lead's speed, not in
                       -- the closing rate, and the abort before the divider is checked without it
  oncomingGap = 0.6,   -- m: the least side gap a pass line keeps to an oncoming car (fearless/pass
                       -- validate, fearless/reserve check): running beside one at sideGap is legal but too
                       -- aggressive. 0.4.7, the customer's decision 29.11. "Sinun tasollesi": 1.0 -> 0.6, his
                       -- clean fast-road meetings' least body gap 0.61 m (d3: 5/5 and both straddle meetings);
                       -- keeps out his 0.24 / 0.03 m misjudgements (0.5 would admit A's 0.58). The box still
                       -- grows by guardLat0 + UNC_LAT_RATE t
  reserveTail = 0.5,   -- s: the oncoming lane stays free this long after the own car leaves it (10.4,
                       -- fearless/reserve: a reserved pass of a parked car or an overtake; for tracked cars
                       -- only. 0.4.6 T, the customer's decision 29.11.: 2 -> 1; 0.4.7 "Sinun tasollesi": 1 -> 0.5,
                       -- his clean tails 2.2 s and more at both; validate keeps out A's 0.05 s and K's 0.10 s,
                       -- do not go below 0.5: 0 would admit them)
  -- (0.4.3 5f: an overtake without lane counts is planned on every road where the passing side fits,
  -- fearless_vown passFits; the half-width gate passUnknownHw stopped every pass on Earth's 5.8 m roads)
  sightTrust = true,   -- 0.4.3 5f "Kyllä, luota": a pass whose sight need fits the tracking (every real
                       -- oncoming car is tracked and the reservation checks it) is accepted with the sight a
                       -- respawned car needs (fearless/reserve sightNeedSpawn) when the classic one is short
  spawnV0 = 0.5,       -- m/s, m/s^2: that car's start and acceleration (up to vAssume): from rest, the
  spawnA = 3,          -- customer's bold choice (2026-11-28, "Bolder (1 s)": with 330 m of sight a pass on an
                       -- empty road starts ~1 s after it is worth it, not ~14 s). The Earth log
                       -- 20261127_211632 (21:16-22:39): 85 respawn jumps, 39 of them from rest (v < 1 m/s),
                       -- 18 of those at 10-21 m/s within 1.1 s; the respawns' travel p90 63 / 103 / 139 m at
                       -- 4 / 6 / 8 s. So a car respawned out of sight can be faster than this model; once
                       -- tracked, the pass's own checks (the oncoming check, the abort before the divider)
                       -- take it. The cautious envelope of every respawn measured is one key away:
                       -- spawnV0 = 13 (spawnA 3 kept; test_vown_pass_fit (c) prints it)
  boldSightSlack = 160, -- m: the bold sight (fearless/reserve sightOk "bold", 0.4.5 PC 3, the customer's "yes,
                       -- bolder"; 0.4.7 "Rohkea ohitus kaikkialle": tracked oncoming cars no longer switch it off,
                       -- the reservation judges them): with no crossing car or bad track over the reach and a
                       -- good picture, a sight
                       -- down to needSpawn - 100 (0.4.6 B, the customer's decision 29.11.: 40 -> 100; 0.4.5's
                       -- 40 was the smallest relaxation that turned all five >= 3 s shadow holds; the hard
                       -- minimum, reserve boldNeed, stays); 0.4.8 fix I: 100 -> 160 from the customer's clean
                       -- shadow passes 30.11. (#11 needed 120, #21 153)
  boldSightShare = 0.1, -- ... or this share of needSpawn when less (0.4.8 N1, fearless/reserve boldFloor): the
                       -- customer's clean passes 30.11. behind fast leads saw 82-232 m of needs 306-703 m (the
                       -- needSpawn - 160 floor asked 146-543 m); his platoons: tarmac 112 m of 703 (0.15), gravel
                       -- 82 m of 700 (0.10)
  boldViewT = 1.6,     -- s: the bold sight's hard minimum (fearless/reserve boldNeed, 0.4.8 N1): this view time at
                       -- the current speed (+ reaction and minGap) on a mu 1 road, x BOLD_A / the braking left on
                       -- grip or a descent; not the stop from the pass's peak. His boldest clean passes 30.11.:
                       -- tarmac 86 m at 35 m/s (1.62 s with the start's 10 m), gravel (stopA 5.2) 69 m at 17 m/s
  boldSightSlackStill = 40, -- m: ... the bold sight's slack for an overtake of a standing lead (fearless/pass
                       -- plan.standing; at most boldSightSlack): a queue that stands before a bend may stand
                       -- for what is round it, so the unseen stretch is not trusted as an empty road beyond
                       -- 0.4.5's 40 m (0.4.6 B review: a standing queue before a blind bend was passed on a
                       -- sight of 190 m for needSpawn 258 m)
  spawnPad = 10,       -- m: its meeting point beyond the pass (fearless/reserve sightNeedSpawn; 0.4.5 PC 2, the
                       -- shadow drives: passMargin's 30 -> 10; the classic sightNeed keeps passMargin)
  -- Standing cars (0.4.3, the customer's fearless mode: no long waits behind a car that stands)
  stuckWait = 2,       -- s: a car facing the own way that stands this long in the own corridor is gone
                       -- round like a parked car (fearless/parked opts.stuckWait); a calmer style waits longer
  squeezeGap = 0.25,   -- m: the side margin to a standing car squeezed past on a narrow road (fearless/evader
                       -- ctx.squeeze: in place of evade MARGIN 0.6 when the full margin does not fit) ...
  squeezeV = 3,        -- m/s: ... at a planned speed at most this through the squeeze (a speed cap there)
  -- A narrow road's passage cap (0.4.3 C1, vown VEH.passage): the centred clearance g between the car's
  -- side and the road's edge or a kerb (fearless/line room) caps the speed at squeezeV up to squeezeGap,
  -- linearly up to passFastV at passFreeGap, none from there (a style without these keys: no cap)
  passFreeGap = 1.5,   -- m: from this clearance no passage cap (hw >= ~2.65 m for a 2.1 m car)
  passFastV = 53,      -- m/s: the cap's speed at passFreeGap (40 m/s per m: 0.45 m -> 11 m/s, 0.75 -> 23)
  -- Grip (0.4.3 M; fearless/grip's prior)
  gripShare = 0.6,     -- the plan's grip use as a share of mu * g while a bin has no confirmation:
                       -- laterally in full up to 20 m/s, blended to none at 30 m/s, and for braking into a bend
                       -- (nil: F_BASE * K0 = 0.40 as before)
  -- Crossing cars (plan 3.9, 10.12)
  crossPad = 1,        -- m: added to both widths of a conflict zone
  crossGap = 0.8,      -- s: time gap before / after a crossing car
  -- Lane mode (plan 3.8, 10.6, 10.8)
  laneSightT = 6,      -- s: traffic within v * laneSightT ahead switches to the lane ...
  laneSightMin = 120,  -- m: ... at least this far ...
  laneSightMax = 400,  -- m: ... at most this far
  laneHold = 3,        -- s: without traffic this long the line goes back to the full road
  laneReturnA = 4,     -- m/s^2: peak lateral acceleration assumed for a cosine return
  laneReturnReact = 0.5, -- s: reaction time before starting the return
  laneReturnMargin = 10, -- m: clearance beyond the reaction and return distance
  -- Meeting an oncoming car on a narrow two-way road (10.8; 0.4.3 L1: the game's own traffic meets at
  -- ~1 m between the bodies without slowing). An oncoming car "holding its lane" (fearless/meet holdsLane:
  -- its near side on its own side of the divider, moving towards the own side slower than meetLatV) gets
  -- a narrower envelope in the meeting's inner bound and room (vown meetEnv) and in the vehicle guard:
  -- its near side at t = near0 - max(0, vTowards) t - (meetLat0 + meetLatRate t) (vown keeps its
  -- MIRROR_PAD for both cars' mirrors, which the tracked width leaves out; the guard has none). Any other
  -- oncoming car keeps guardLat0 and fearless/traffic UNC_LAT_RATE. A style without these keys (nil)
  -- keeps that envelope for every car.
  meetLat0 = 0.1,      -- m: the sideways uncertainty at t = 0 of an oncoming car holding its lane
  meetLatRate = 0.03,  -- m/s: its growth
  meetLatV = 0.5,      -- m/s: a sideways speed towards the own side under which the car holds its lane
  meetGap = 0.3,       -- m: the side gap to an oncoming car met on a narrow road (fearless/meet
                       -- inner; docs/v0.4.2-meet-plan.md 8.3): oncomingGap 1.0 stays the fast pass's
  narrowSpare = 0.15,  -- m each side: beside a car holding its lane, an own side narrower than the car
                       -- + 2 this is no meeting room (vown NARROW_SPARE 0.3 for the others)
  narrowSlowV = 8,     -- m/s: the most speed past an oncoming car on a narrow road whose margins' room falls
                       -- up to vown NARROW_SLOW_TOL short but whose body physically fits (no stop, q78)
  narrowMeet = 12,     -- m/s: the most speed at a meeting on a narrow two-way road (10.8) whose body
                       -- gap is under 2 narrowSpare (or whose car does not hold its lane)
  meetFreeGap = 0.6,   -- m: body gap at which the meeting cap reaches meetFastV
  meetFastV = 30,      -- m/s: between 2 narrowSpare and meetFreeGap the cap rises linearly from narrowMeet to this
  meetFreeGapHi = 0.8, -- m: meetings with at least this body gap can run free
  meetFreeV = 80,      -- m/s: the upper end of the ramp from meetFastV to free at meetFreeGapHi
  -- Observation (plan 3.1, 7)
  trackRange = 600,    -- m: moving cars farther than this are not tracked (a pass's sight need, 10.9) ...
  parkRange = 400,     -- m: ... parked ones (isParked, under 1 m/s) farther than this
  passReach = 600,     -- m: an overtake's plan (its return, its sight estimate) reaches at most this far
                       -- (0.4.7 "Sinun tasollesi": 400 -> 600; d3: the AI's return reach on the customer's clean
                       -- passes 170-500 m, 400 held 9 horizon/sret records on the fast road, 600 clears ~96 %)
}

-- The style table of a name; an unknown name gives the fearless style.
function M.get(name)
  local s = type(name) == "string" and rawget(M, name) or nil
  if type(s) == "table" then return s end
  return M.fearless
end

return M
