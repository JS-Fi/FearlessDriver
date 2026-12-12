-- q138 (gravel night 11-12.12.2026): the grip learning must converge to the real
-- limit. fearless/grip raises est on evidence above the plan (a controlled
-- slide's onset acceleration, an ABS activation of a car with ABS) and no
-- longer cuts the brake est for ABS. docs/briefs/q138_gravel_night_analysis.md 4, 7.
local T = require("testlib")
local E = require("env")

local env = E.newEnv()
local G = env.require("fearless/grip")
local PR = env.require("fearless/profile")

local GRAV = 9.81
local MU = 0.65 -- the game's friction on DIRT_DUSTY in the log (0.57-0.70)

local function fresh() return PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"}) end

local function binOf(p, surf, dir, i) return p.surfaces[surf][dir][i] end

local function credit(extra)
  local o = {kind = "slide_credit", ctl = "ok", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own", mu = MU,
    v = 10.5, dur = 3.2, beta_max = 10, line_max = 0.3, v_loss = 0.01, lim_share = 0.9, cs_max = 0.4, tcs_min = 0.6,
    aPath = 2.6, bend = 1, a0 = 8.9, aEvidence = 8.9}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- a lateral bin with its own steady evidence at the 0.57 prior (the log's gravel bin)
local function gravel(c)
  local p = fresh()
  local bins = {}
  for i = 1, G.NBINS do bins[i] = G.newBin() end
  bins[1] = {0.374, 0.57, c or 0.1, 1, 0, 0}
  p.surfaces.DIRT_DUSTY = {lat = bins}
  return p
end

local function absLoss(a0, extra)
  local o = {kind = "loss", dir = "brake", bin = 3, surf = "DIRT_DUSTY", why = "abs", src = "own", a0 = a0, mu = MU,
    aPlan = 2.8}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

T.test("gravel: evidenceUp is max(est, min(est * 1.2, 0.9 a0 / g, K_MAX)), nil when it does not rise", function()
  local g = MU * GRAV
  T.near(G.evidenceUp(0.57, 8.9, g), 0.57 * 1.2, 1e-9, "step-capped")
  T.near(G.evidenceUp(0.57, 4.5, g), 0.9 * 4.5 / g, 1e-9, "target under the step cap")
  T.near(G.evidenceUp(1.2, 30, g), G.K_MAX, 1e-9, "K_MAX")
  T.eq(G.evidenceUp(0.57, 0.5 * 0.57 * g, g), nil, "below est")
  T.eq(G.evidenceUp(0.57, 0.57 * g, g), nil, "at est: 0.9 of it is under est")
  T.eq(G.evidenceUp(0.57, nil, g), nil, "no measurement")
end)

T.test("gravel: a steady lateral period above the prior raises est (and ok) from a cold bin", function()
  local p = fresh()
  local a = 0.9 * MU * GRAV -- the car held 0.9 of mu * g
  local ch = G.apply(p, {kind = "steady", dir = "lat", bin = 1, surf = "DIRT_DUSTY", a = a, atLimit = false,
    src = "own", mu = MU})
  local b = binOf(p, "DIRT_DUSTY", "lat", 1)
  T.near(b[G.EST], 0.9, 1e-3, "est from the 0.57 prior to the held share")
  T.near(b[G.OK], 0.9, 1e-3)
  T.ok(#ch >= 1, "learned")
end)

T.test("gravel: a recovered slide's onset above est raises est by at most 20 %, toward 0.9 of the measured share",
  function()
  G.resetQuiet()
  local p, run = gravel(), G.newProbeRun()
  local ch, note = G.apply(p, credit(), {run = run, t = 100})
  T.eq(note, nil)
  local by = {}
  for _, c in ipairs(ch) do by[c.q] = c end
  T.near(by.est.new, 0.57 * 1.2, 1e-9, "0.57 -> 0.684 (step cap; 0.9 * 8.9 / 6.38 = 1.26 is the target)")
  T.eq(by.est.why, "slide_evidence")
  T.near(by.c.new, 0.15, 1e-9, "the credit's c as before")
  local b = binOf(p, "DIRT_DUSTY", "lat", 1)
  T.near(b[G.OK], 0.374, 1e-9, "ok untouched: nothing was held steadily")
  T.eq(b[G.N_LOSS], 0)
  -- the same bend: nothing more
  ch, note = G.apply(p, credit(), {run = run, t = 103})
  T.eq(#ch, 0)
  T.eq(note, "credit_bend")
  -- each next bend raises it again, up to 0.9 of the measured share and never over it
  for i = 2, 12 do G.apply(p, credit({bend = i}), {run = run, t = 100 + i * 10}) end
  local target = 0.9 * 8.9 / (MU * GRAV)
  T.near(binOf(p, "DIRT_DUSTY", "lat", 1)[G.EST], target, 1e-3, "converged to 0.9 a0 / (mu g)")
  -- the plan follows: limit = f * k * mu * g
  local lim = G.limit(p, "DIRT_DUSTY", "lat", 10)
  T.ok(lim.f * lim.k > 2 * 0.40, "over twice the old 0.40 mu g plan: " .. lim.f * lim.k)
  G.resetQuiet()
end)

T.test("gravel: a slide under est * mu * g, or without sustained acceleration, raises no est", function()
  G.resetQuiet()
  local p, run = gravel(), G.newProbeRun()
  local ch = G.apply(p, credit({aEvidence = 0.57 * MU * GRAV}), {run = run, t = 100})
  T.eq(#ch, 1, "c only")
  T.eq(ch[1].q, "c")
  ch = G.apply(p, credit({bend = 2, aEvidence = false}), {run = run, t = 110})
  T.eq(#ch, 1, "c only without sustained acceleration")
  T.near(binOf(p, "DIRT_DUSTY", "lat", 1)[G.EST], 0.57, 1e-9)
  G.resetQuiet()
end)

T.test("gravel night replay: a traffic-limited slide with low limit share raises est without crediting c", function()
  G.resetQuiet()
  -- beamng_earth_20261212_002243.jsonl, ge_t 1559.905: the credit and its paired slide.
  -- The sampled pre-onset |u*r| reaches a median of about 5 m/s^2 around the onset.
  local o = credit({bin = 2, v = 21.8, dur = 0.61, mu = 0.682, beta_max = 5, line_max = 0.36, lim_share = 0.52,
    cs_max = 0.15, tcs_min = 1, aPath = 3.82, bend = 44, a0 = 7.52, aEvidence = 5.024})
  o.v_loss = nil
  for _, case in ipairs({{o.lim_share, "cost"}, {1, "cost"}, {o.lim_share, "limit"}}) do
    local p, run = gravel(), G.newProbeRun()
    p.surfaces.DIRT_DUSTY.lat[2] = p.surfaces.DIRT_DUSTY.lat[1]
    o.lim_share, o.v_loss = case[1], case[2] == "limit" and 0.003 or nil
    T.eq(G.creditBlock(p, o, {}, run, nil, o.mu * GRAV), case[2], "confidence still gated")
    local ch = G.apply(p, o, {run = run, t = 1559.905})
    T.eq(#ch, 1)
    T.eq(ch[1].q, "est")
    T.eq(ch[1].why, "slide_evidence")
    T.near(ch[1].new, 0.9 * o.aEvidence / (o.mu * GRAV), 0.0005)
    T.eq(binOf(p, "DIRT_DUSTY", "lat", 2)[G.C], 0.1)
  end
end)

T.test("gravel: cold start: an empty bin and a bin at the credit's c cap still take the est's raise", function()
  G.resetQuiet()
  -- an empty bin (never a steady): the c credit has no evidence to confirm, the est does
  local e = fresh()
  local ch, note = G.apply(e, credit({bin = 2}), {run = G.newProbeRun(), t = 1})
  T.eq(note, nil)
  T.eq(#ch, 1)
  T.eq(ch[1].q, "est")
  local b = binOf(e, "DIRT_DUSTY", "lat", 2)
  T.near(b[G.EST], 0.57 * 1.2, 1e-9)
  T.eq(b[G.C], 0, "no confidence from an empty bin")
  T.eq(b[G.N_OWN], 1, "it holds its own est now")
  T.ok(G.hasData(b))
  -- c at CREDIT_C_MAX: no c, still est
  local q = gravel(G.CREDIT_C_MAX)
  ch, note = G.apply(q, credit(), {run = G.newProbeRun(), t = 1})
  T.eq(note, nil)
  T.eq(#ch, 1)
  T.eq(ch[1].q, "est")
  -- and the c-only reasons stay: a block with no raise reports it
  local none = gravel(G.CREDIT_C_MAX)
  ch, note = G.apply(none, credit({a0 = 1, aEvidence = 1}), {run = G.newProbeRun(), t = 1})
  T.eq(note, "credit_cap")
  G.resetQuiet()
end)

T.test("gravel: the credit's other gates keep the est as it is (hazard, cost, slide in a bend overshoot, frozen)", function()
  G.resetQuiet()
  for name, o in pairs({hazard = credit({hazard = true}), cost = credit({v_loss = 0.2}),
    noRaise = credit({noRaise = true}), air = credit({air = true}), line = credit({line_max = 0.9}),
    mixed = credit({mixed = true})}) do
    local p = gravel()
    G.apply(p, o, {run = G.newProbeRun(), t = 1})
    T.near(binOf(p, "DIRT_DUSTY", "lat", 1)[G.EST], 0.57, 1e-9, name .. ": est unchanged")
  end
  -- an overshoot-born slide keeps the c credit as before
  local p = gravel()
  local ch = G.apply(p, credit({noRaise = true}), {run = G.newProbeRun(), t = 1})
  T.eq(#ch, 1)
  T.eq(ch[1].q, "c")
  -- a frozen (damaged) car learns nothing
  local f = gravel()
  ch = G.apply(f, credit(), {run = G.newProbeRun(), t = 1, frozen = true})
  T.eq(#ch, 0)
  -- within the quiet time of a counted lateral loss: none
  local q = gravel()
  G.apply(q, {kind = "loss", dir = "lat", bin = 1, surf = "DIRT_DUSTY", why = "beta", a0 = 4, src = "own", mu = MU,
    aPath = 5}, {run = G.newProbeRun(), t = 1, clock = 50})
  local est = binOf(q, "DIRT_DUSTY", "lat", 1)[G.EST]
  local _, note = G.apply(q, credit(), {run = G.newProbeRun(), t = 2, clock = 60})
  T.eq(note, "credit_recent")
  T.near(binOf(q, "DIRT_DUSTY", "lat", 1)[G.EST], est, 1e-9)
  G.resetQuiet()
end)

T.test("gravel: a lost slide still cuts est after a raise", function()
  G.resetQuiet()
  local p, run = gravel(), G.newProbeRun()
  G.apply(p, credit(), {run = run, t = 100})
  G.apply(p, credit({bend = 2}), {run = run, t = 110})
  local before = binOf(p, "DIRT_DUSTY", "lat", 1)[G.EST]
  T.near(before, 0.57 * 1.2 * 1.2, 2e-3, "two raises")
  local ch = G.apply(p, {kind = "loss", dir = "lat", bin = 1, surf = "DIRT_DUSTY", why = "slide_lost", lost = true,
    a0 = 9, src = "own", mu = MU, aPath = 5}, {run = run, t = 120, clock = 120})
  local b = binOf(p, "DIRT_DUSTY", "lat", 1)
  T.near(b[G.EST], before * G.LOSS_CUT, 1e-3, "x0.8 as before")
  T.eq(b[G.N_LOSS], 1)
  local by = {}
  for _, c in ipairs(ch) do by[c.q] = c end
  T.eq(by.est.why, "slide_lost")
  G.resetQuiet()
end)

T.test("gravel: an ABS activation of a car with ABS is evidence, not a loss: est rises, no cut, no loss count", function()
  local p = fresh()
  local ch, note = G.apply(p, absLoss(8.4, {sys = true}), {})
  T.eq(note, nil)
  local b = binOf(p, "DIRT_DUSTY", "brake", 3)
  T.near(b[G.EST], 0.57 * 1.2, 1e-9, "0.57 -> 0.684 (0.9 * 8.4 / 6.38 = 1.18 is the target)")
  T.eq(b[G.N_LOSS], 0, "no loss counted")
  T.eq(b[G.N_OWN], 1)
  T.eq(b[G.C], 0, "c untouched")
  T.eq(ch[1].why, "abs_evidence")
  -- 67 activations at a0 5-8: converges up to 0.9 of the lowest measured share, never down
  local lows = {5, 6, 8, 2.5, 7, 3.1}
  for _, a0 in ipairs(lows) do G.apply(p, absLoss(a0, {sys = true}), {}) end
  for _ = 1, 20 do G.apply(p, absLoss(8, {sys = true}), {}) end
  T.near(binOf(p, "DIRT_DUSTY", "brake", 3)[G.EST], 0.9 * 8 / (MU * GRAV), 1e-3, "est at 0.9 of the best measured")
  -- an activation under est: no cut
  local before = binOf(p, "DIRT_DUSTY", "brake", 3)[G.EST]
  local _, n2 = G.apply(p, absLoss(0.5 * before * MU * GRAV, {sys = true, aPlan = 0.5 * before * MU * GRAV}), {})
  T.eq(n2, "abs_ok")
  T.near(binOf(p, "DIRT_DUSTY", "brake", 3)[G.EST], before, 1e-9, "no cut")
  T.eq(binOf(p, "DIRT_DUSTY", "brake", 3)[G.N_LOSS], 0)
end)

T.test("gravel: ABS evidence: abs_low and a frozen profile change nothing; a car without ABS is cut as before", function()
  -- abs_low (a0 under 0.8 of the plan's braking) first
  local p = fresh()
  local ch, note = G.apply(p, absLoss(1.0, {sys = true, aPlan = 6}), {})
  T.eq(#ch, 0)
  T.eq(note, "abs_low")
  -- frozen
  ch = G.apply(p, absLoss(8.4, {sys = true}), {frozen = true})
  T.eq(#ch, 0)
  T.eq(p.surfaces.DIRT_DUSTY, nil, "no bin made")
  -- without sys (the lock limiter of a car without ABS): the loss as today (x0.8 at most)
  local q = fresh()
  ch = G.apply(q, absLoss(3.2, {aPlan = 3.2, mu = 1}), {})
  local b = binOf(q, "DIRT_DUSTY", "brake", 3)
  T.near(b[G.EST], 0.57 * G.LOSS_CUT, 1e-9, "0.57 -> 0.456")
  T.eq(b[G.N_LOSS], 1)
  T.eq(ch[1].why, "loss")
  -- Paved: the ordinary loss path.
  local a = fresh()
  ch = G.apply(a, absLoss(3.2, {sys = true, aPlan = 3.2, mu = 1, surf = "ASPHALT"}), {})
  T.near(binOf(a, "ASPHALT", "brake", 3)[G.EST], 0.57 * G.LOSS_CUT, 1e-9, "asphalt: cut as before")
  T.eq(ch[1].why, "loss")
  -- sys on a non-brake direction is no evidence
  local r = fresh()
  ch = G.apply(r, absLoss(8, {sys = true, dir = "accel"}), {})
  T.eq(binOf(r, "DIRT_DUSTY", "accel", 3)[G.N_LOSS], 1, "an accelerating abs loss is a loss as before")
end)

T.test("gravel: a game AI ABS activation keeps the ordinary loss path", function()
  local p = fresh()
  local ch = G.apply(p, absLoss(3.2, {sys = true, src = "game_ai", mu = 1}), {})
  local b = binOf(p, "DIRT_DUSTY", "brake", 3)
  T.eq(ch[1].why, "loss")
  T.near(b[G.EST], 0.57 * G.LOSS_CUT, 1e-9)
  T.eq(b[G.N_OWN], 0)
  T.eq(p.stats.events.own or 0, 0)
  T.eq(p.stats.events.game_ai, 1)
end)
