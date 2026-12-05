-- fearless/grip (docs/v0.3.5-grip-plan.md 3.2-3.4, 8 task 3a): the learned
-- bins (ok / est / c), the limit queries (an empty profile = today's
-- vown.limit()), mixed contact, the 8 kB profile with 8 surfaces, the
-- replay of the 22.11 fixtures through learn + grip, and the adapter's mu.
local T = require("testlib")
local E = require("env")
local R = require("replay_learn")
local json = require("json")

local env = E.newEnv()
local G = env.require("fearless/grip")
local PR = env.require("fearless/profile")
local L = env.require("fearless/learn")

local GRAV = 9.81

local function fresh() return PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"}) end

local function steady(a, extra)
  local o = {kind = "steady", dir = "lat", bin = 2, surf = "ASPHALT", a = a, atLimit = true, src = "own"}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

local function loss(a0, extra)
  local o = {kind = "loss", dir = "lat", bin = 2, surf = "ASPHALT", a0 = a0, why = "beta", src = "own"}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

local function binOf(p, surf, dir, i) return p.surfaces[surf][dir][i] end

local function changesOf(list)
  local out = {}
  for _, ch in ipairs(list) do out[ch.q] = ch end
  return out
end

-- today's vown.limit(): share() * EST_SHARE * MU_GAME * mu * g, share() = min(0.70, cap)
local function vownLimit(cap, mu) return math.min(0.70, cap) * 0.6 * 0.95 * mu * GRAV end

T.test("grip: an empty profile or an unknown surface gives exactly today's limit", function()
  local learned = fresh()
  G.apply(learned, steady(7)) -- ASPHALT lat learned: other surfaces stay at the default
  local cases = 0
  for _, p in ipairs({fresh(), {}, learned}) do
    for _, surf in ipairs({"ASPHALT", "GRAVEL", "?", false}) do
      if not (p == learned and surf == "ASPHALT") then
        for _, dir in ipairs(G.DIRS) do
          for _, v in ipairs({0, 5, 7.5, 15, 22.5, 31, 40, 64, 80, 95, 150}) do
            for cap = 0.5, 1.0001, 0.05 do
              for _, mu in ipairs({0.2, 0.55, 1, 1.6}) do
                local lim = G.limit(p, surf or nil, dir, v, cap)
                T.eq(lim.k, G.K0)
                T.eq(lim.c, 0)
                T.near(lim.f * lim.k * mu * GRAV, vownLimit(cap, mu), 1e-12, "limit at cap " .. cap)
                cases = cases + 1
              end
            end
          end
        end
      end
    end
  end
  T.ok(cases > 3000, "cases " .. cases)
  T.eq(G.limit(nil, "ASPHALT", "lat", 20).f, 0.70, "no cap: the menu's 1.0, f 0.70")
  T.eq(G.minLimit(fresh(), {}, "lat", 20, 1).k, G.K0, "no surfaces: the default")
end)

T.test("grip: the own AI's steady at the limit sets ok/est and adds confidence up to f = the cap", function()
  local p = fresh()
  local ch = G.apply(p, steady(6))
  local k = math.floor(6 / GRAV * 1000 + 0.5) / 1000
  local by = changesOf(ch)
  T.eq(#ch, 3, "ok, est and c changed")
  T.eq(by.ok.old, 0)
  T.eq(by.ok.new, k)
  T.eq(by.est.old, G.K0, "a new bin starts from the limit it had")
  T.eq(by.est.new, k)
  T.eq(by.c.new, 0.1)
  T.eq(by.c.why, "steady")
  T.eq(by.c.src, "own")
  T.deepEq({by.ok.surf, by.ok.dir, by.ok.bin}, {"ASPHALT", "lat", 2})
  T.deepEq(binOf(p, "ASPHALT", "lat", 2), {k, k, 0.1, 1, 0, 0})
  T.eq(#p.surfaces.ASPHALT.lat, 5, "a dense array of five bins")
  T.eq(p.stats.events.own, 1, "one learning event")
  T.eq(p.stats.bins, nil, "no per-bin copy of the counts: the bin holds them")
  for _ = 1, 12 do G.apply(p, steady(6)) end
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.C], 1, "confidence up to 1")
  T.eq(p.stats.events.own, 10, "events only while something changed (c reached 1 on the 10th)")
  T.eq(G.limit(p, "ASPHALT", "lat", 22.5, 1).f, 1.0, "f = 0.70 + 0.30 at c 1")
  T.eq(G.limit(p, "ASPHALT", "lat", 22.5, 0.8).f, 0.8, "never over the cap")
  T.near(G.limit(p, "ASPHALT", "lat", 22.5, 1).k, k, 1e-12)
end)

T.test("grip: a free steady and the game AI's raise only ok/est, never the confidence", function()
  local p = fresh()
  local by = changesOf(G.apply(p, steady(7, {atLimit = false})))
  T.eq(by.ok.why, "steady_free")
  T.eq(by.c, nil, "no confidence")
  by = changesOf(G.apply(p, steady(7.5, {src = "game_ai", atLimit = true})))
  T.eq(by.ok.why, "game_ai", "the game AI's steady")
  T.eq(by.c, nil, "the game AI never adds confidence, even marked atLimit")
  local b = binOf(p, "ASPHALT", "lat", 2)
  T.eq(b[G.C], 0)
  T.eq(b[G.N_OWN], 1)
  T.eq(b[G.N_GAME], 1)
  T.eq(p.stats.events.game_ai, 1)
  -- under the limit it had: ok rises, est stays (est >= ok, nothing lowers it)
  local q = fresh()
  by = changesOf(G.apply(q, steady(3, {bin = 1})))
  T.eq(by.ok.new, 0.306)
  T.eq(by.est, nil, "est stays at K0")
  T.eq(binOf(q, "ASPHALT", "lat", 1)[G.EST], G.K0)
end)

T.test("grip: a loss caps est at 0.97 of its onset's ratio, ok follows, confidence - 0.3", function()
  local p = fresh()
  for _ = 1, 3 do G.apply(p, steady(8)) end
  local by = changesOf(G.apply(p, loss(7)))
  local cut = math.floor(0.97 * 7 / GRAV * 1000 + 0.5) / 1000
  T.eq(by.est.new, cut)
  T.eq(by.ok.new, cut, "ok <= est")
  T.near(by.c.new, 0, 1e-12, "0.3 - 0.3")
  T.eq(by.est.why, "loss")
  -- a loss above the estimate leaves est, takes confidence
  for _ = 1, 5 do G.apply(p, steady(6.5)) end
  local before = binOf(p, "ASPHALT", "lat", 2)[G.EST]
  by = changesOf(G.apply(p, loss(12)))
  T.eq(by.est, nil, "est stays")
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.EST], before)
  T.near(by.c.new, 0.2, 1e-12, "0.5 - 0.3")
  -- the game AI's losses and losses without an onset acceleration count too
  by = changesOf(G.apply(p, loss(nil, {src = "game_ai"})))
  T.near(by.c.new, 0, 1e-12, "c - 0.3, floored at 0")
  T.eq(by.est, nil, "no a0: est stays")
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.N_LOSS], 3)
  -- accel losses (not TCS: learn never reports those) act like the others
  local q = fresh()
  G.apply(q, steady(4, {dir = "accel", bin = 1}))
  by = changesOf(G.apply(q, loss(5, {dir = "accel", bin = 1, why = "beta"})))
  T.eq(by.est.new, math.floor(0.97 * 5 / GRAV * 1000 + 0.5) / 1000)
end)

T.test("grip: one loss cuts est by at most 20 %, repeated losses take it down, never under K_FLOOR", function()
  local p = fresh()
  G.apply(p, steady(0.57 * GRAV)) -- est 0.57 (the 22.11 replay's case)
  local by = changesOf(G.apply(p, loss(0.36 * GRAV / 0.97)))
  T.eq(by.est.new, math.floor(0.8 * 0.57 * 1000 + 0.5) / 1000, "a noisy slide at a low acceleration: -20 %")
  local est = by.est.new
  for _ = 1, 2 do
    G.apply(p, loss(0.36 * GRAV / 0.97))
    local e = binOf(p, "ASPHALT", "lat", 2)[G.EST]
    T.ok(e < est and e >= 0.36 - 1e-9, "each further loss lowers it towards the onset's 0.97: " .. e)
    est = e
  end
  T.near(est, 0.36, 1e-3, "the third loss reaches the onset's cut")
  for _ = 1, 30 do
    G.apply(p, loss(G.LOSS_MIN_SHARE * binOf(p, "ASPHALT", "lat", 2)[G.EST] * GRAV))
  end
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.EST], G.K_FLOOR, "floored")
  T.ok(binOf(p, "ASPHALT", "lat", 2)[G.OK] <= G.K_FLOOR, "ok follows")
  -- a loss above est never raises it
  local q = fresh()
  G.apply(q, steady(3))
  local before = binOf(q, "ASPHALT", "lat", 2)[G.EST]
  G.apply(q, loss(9))
  T.eq(binOf(q, "ASPHALT", "lat", 2)[G.EST], before)
end)

T.test("grip: a loss at a low demand (under LOSS_MIN_SHARE of est) keeps est and ok, takes confidence", function()
  local p = fresh()
  -- est 0.46 (game test 24.11.: gravel, a "line" loss at 0.07 m/s2; a line
  -- loss that low is no evidence at all now, LINE_MIN_K: the slide sign here)
  G.apply(p, steady(0.46 * GRAV))
  local b = binOf(p, "ASPHALT", "lat", 2)
  local est, ok, c = b[G.EST], b[G.OK], b[G.C]
  local by = changesOf(G.apply(p, loss(0.07)))
  T.eq(by.est, nil, "no est change")
  T.eq(b[G.EST], est)
  T.eq(b[G.OK], ok)
  if c > 0 then T.ok(b[G.C] < c, "confidence drops") end
  for _ = 1, 10 do G.apply(p, loss(0.4 * est * GRAV)) end
  T.eq(b[G.EST], est, "repeated low losses keep it too")
  -- just over the share the loss cuts as before (at most 20 %)
  G.apply(p, loss(0.51 * est * GRAV))
  T.eq(b[G.EST], math.floor(0.8 * est * 1000 + 0.5) / 1000)
end)

-- Game test 25.11. ("nine", log 223149): line losses at 40-68 m/s, a0 2.1-4.6
-- m/s2 at mu 1.46-1.50, the rear slip under 1.5 deg, took ASPHALT's bin 4
-- 0.277 -> 0.222 -> 0.178 and bin 3 0.292 -> 0.234 -> 0.228.
T.test("grip: a line loss under LINE_MIN_K * mu * g is no grip evidence; slides and higher line losses still cut", function()
  local function nine(est)
    local p = fresh()
    p.surfaces.ASPHALT = {lat = {G.newBin(), G.newBin(), G.newBin(), {0, est, 0, 0, 0, 25}, G.newBin()}}
    return p, binOf(p, "ASPHALT", "lat", 4)
  end
  -- the plan asked its own low limit there (~2.35 m/s2, the est's; 0.4.2
  -- re-review 2: a line loss is skipped only when the demand was low too)
  local function at(a0, mu, extra)
    local o = loss(a0, {why = "line", bin = 4, mu = mu, v = 63.8, aNeed = math.max(2.35, a0 or 0)})
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  T.near(G.LINE_MIN_K, 0.399, 1e-9, "the plan's limit without data (F_BASE * K0)")
  for _, case in ipairs({{2.13, 1.46}, {2.1, 1.464}, {4.57, 1.497}, {0.4, 1.5}}) do
    local p, b = nine(0.277)
    local snap = PR.copy(p)
    local ch, note = G.apply(p, at(case[1], case[2]))
    T.eq(#ch, 0, "no change at a0 " .. case[1])
    T.eq(note, "line_low")
    T.deepEq(p, snap, "the bin, its counts untouched")
    T.eq(b[G.EST], 0.277)
  end
  -- no a0 is no evidence either
  local p0 = nine(0.277)
  T.eq(#G.apply(p0, at(nil, 1.5)), 0, "no a0")
  -- a line loss from LINE_MIN_K up cuts as before (at most 20 %)
  local p, b = nine(0.6)
  local by = changesOf(G.apply(p, at(0.4 * 1.5 * GRAV, 1.5)))
  T.eq(by.est and by.est.new, 0.48, "a line loss over the share cuts")
  T.eq(b[G.N_LOSS], 26, "counted")
  -- the same low acceleration with a slide sign, or an uncontrolled slide, still cuts
  local q, qb = nine(0.277)
  G.apply(q, at(2.13, 1.46, {why = "beta"}))
  T.eq(qb[G.EST], 0.222, "a slide at that acceleration cuts")
  local r, rb = nine(0.277)
  G.apply(r, at(2.13, 1.46, {why = "slide_lost", lost = true}))
  T.eq(rb[G.EST], G.K_FLOOR, "an uncontrolled slide cuts (to 0.97 of its onset, floored)")
end)

-- 0.4.2 re-review 2 (Codex): a0 is the realised |u r|, low also when the
-- tyres saturated: u 20 m/s, r 0.15 rad/s while the steering asks 0.30 at mu
-- 1, constant steering (no understeer sign: it needs the steering to grow),
-- 1.2 m off the line in a bend at the curve limit. a0 3.0 m/s2 is under
-- LINE_MIN_K * g (3.91), the demand 6.0 is not: the line losses count.
T.test("grip: a line loss whose demand reached LINE_MIN_K counts though its realised a0 is low (saturated tyres)", function()
  local p = fresh()
  p.surfaces.ASPHALT = {lat = {G.newBin(), {0, 0.57, 0, 0, 0, 25}, G.newBin(), G.newBin(), G.newBin()}}
  local b = binOf(p, "ASPHALT", "lat", 2)
  local contact = {}
  for i = 1, 4 do contact[i] = {mat = "ASPHALT", load = 4000} end
  contact = L.contact(contact)
  local s, n, aNeed = L.new(), 0, nil
  for _ = 1, 270 do -- 4.5 s at 60 Hz
    local obs = {u = 20, r = 0.15, rNeed = 0.30, steer = 0.2, contact = contact, src = "own", beta = 0, gear = 3,
      latErr = 1.2, latLimited = true, mu = 1}
    for _, o in ipairs(L.step(s, obs, 1 / 60)) do
      if o.kind == "loss" then
        T.eq(o.why, "line", "a line loss")
        n, aNeed = n + 1, o.aNeed
        G.apply(p, o)
      end
    end
  end
  print(string.format("grip: a saturated line loss, %d losses (aNeed %s m/s2), est 0.57 -> %.3f", n, tostring(aNeed),
    b[G.EST]))
  T.ok(n >= 8, "the loss goes on, told again: " .. n)
  T.near(aNeed, 6.0, 1e-6, "the demand at its onset: rNeed * u")
  T.ok(b[G.EST] <= 0.35, "the losses cut est: " .. b[G.EST])
  -- the demand at the limit with a low realised a0, given directly: counts
  local q, qb = fresh(), nil
  q.surfaces.ASPHALT = {lat = {G.newBin(), G.newBin(), G.newBin(), {0, 0.6, 0, 0, 0, 25}, G.newBin()}}
  qb = binOf(q, "ASPHALT", "lat", 4)
  local _, note = G.apply(q, loss(0.35 * 1.5 * GRAV, {why = "line", bin = 4, mu = 1.5, aNeed = 0.5 * 1.5 * GRAV}))
  T.eq(note, nil, "not line_low")
  T.eq(qb[G.EST], 0.48, "cut as before (at most 20 %)")
  -- no demand told: counts, as before 0.4.2's line_low (the safe side)
  local r = fresh()
  r.surfaces.ASPHALT = {lat = {G.newBin(), G.newBin(), G.newBin(), {0, 0.6, 0, 0, 0, 25}, G.newBin()}}
  G.apply(r, loss(0.35 * 1.5 * GRAV, {why = "line", bin = 4, mu = 1.5}))
  T.eq(binOf(r, "ASPHALT", "lat", 4)[G.EST], 0.48, "no aNeed: cut as before")
end)

T.test("grip: frozen by damage only losses act; unknown surfaces and bad observations learn nothing", function()
  local p = fresh()
  G.apply(p, steady(6))
  local snap = PR.copy(p)
  T.eq(#G.apply(p, steady(9), {frozen = true}), 0, "no positive change while frozen")
  T.deepEq(p, snap, "nothing counted")
  T.ok(#G.apply(p, loss(4), {frozen = true}) > 0, "a loss acts while frozen")
  local q = fresh()
  local noSurf, noSurfLoss = steady(6), loss(3)
  noSurf.surf, noSurfLoss.surf = nil, nil
  for _, o in ipairs({noSurf, steady(6, {surf = "RUBBER"}), steady(6, {surf = "?"}), noSurfLoss,
    steady(6, {dir = "up"}), steady(6, {bin = 0}), steady(6, {bin = 6}),
    steady(6, {bin = 2.5}), steady(0), steady(-3), steady(0 / 0), {kind = "other", dir = "lat", bin = 1,
      surf = "ASPHALT", a = 5}}) do
    T.eq(#G.apply(q, o), 0, "no change")
  end
  T.eq(next(q.surfaces), nil, "no surface created")
  T.eq(q.stats.events.own, 0)
  T.eq(#G.apply(nil, steady(6)), 0, "no profile")
end)

T.test("grip: est <= 1.3 and ok <= est over any sequence; the observation's mu is used", function()
  local p = fresh()
  local by = changesOf(G.apply(p, steady(40)))
  T.eq(by.ok.new, G.K_MAX, "a measurement error is capped")
  T.eq(by.est.new, G.K_MAX)
  -- a deterministic pseudo-random walk of steadies and losses
  local seed = 12345
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local q = fresh()
  for _ = 1, 3000 do
    local dir = G.DIRS[1 + math.floor(rnd() * 3)]
    local bin = 1 + math.floor(rnd() * 5)
    local src = rnd() < 0.5 and "own" or "game_ai"
    if rnd() < 0.7 then
      G.apply(q, steady(rnd() * 16, {dir = dir, bin = bin, src = src, atLimit = rnd() < 0.5, mu = 0.3 + rnd()}))
    else
      G.apply(q, loss(rnd() * 16, {dir = dir, bin = bin, src = src}), {frozen = rnd() < 0.2})
    end
  end
  for _, dir in ipairs(G.DIRS) do
    for i, b in ipairs(q.surfaces.ASPHALT[dir]) do
      T.ok(b[G.EST] <= G.K_MAX and b[G.OK] <= b[G.EST] and b[G.C] >= 0 and b[G.C] <= 1,
        string.format("%s bin %d: ok %.3f est %.3f c %.3f", dir, i, b[G.OK], b[G.EST], b[G.C]))
    end
  end
  T.ok(G.validSurfaces(q.surfaces), "valid")
  -- k = a / (mu g): the observation's mu, else ctx.mu, else 1
  local m = fresh()
  T.eq(changesOf(G.apply(m, steady(4, {mu = 0.8})))["ok"].new, math.floor(4 / (0.8 * GRAV) * 1000 + 0.5) / 1000)
  T.eq(changesOf(G.apply(m, steady(6, {bin = 3}), {mu = 1.2}))["ok"].new,
    math.floor(6 / (1.2 * GRAV) * 1000 + 0.5) / 1000)
end)

T.test("grip: the limit interpolates between bin centres; a bin without data takes the one below's est, c 0",
  function()
    T.deepEq(G.CENTERS, {7.5, 22.5, 40, 65, 95}, "centres from learn's bins")
    local p = fresh()
    local bins = {}
    for i = 1, 5 do bins[i] = G.newBin() end
    bins[2] = {0.7, 0.8, 0.6, 3, 0, 0}
    bins[4] = {0.9, 1.0, 1.0, 2, 1, 0}
    p.surfaces.ASPHALT = {lat = bins}
    local function at(v) return G.limit(p, "ASPHALT", "lat", v, 1) end
    T.eq(at(0).k, G.K0, "bin 1 without data: K0")
    T.eq(at(7.5).k, G.K0)
    T.near(at(15).k, (G.K0 + 0.8) / 2, 1e-12, "halfway between the centres 7.5 and 22.5")
    T.near(at(15).c, 0.3, 1e-12, "c too")
    T.eq(at(22.5).k, 0.8)
    T.eq(at(40).k, 0.8, "bin 3 without data: bin 2's est ...")
    T.eq(at(40).c, 0, "... and c 0")
    T.near(at(52.5).k, 0.9, 1e-12, "between 40 and 65")
    T.near(at(52.5).c, 0.5, 1e-12)
    T.eq(at(65).k, 1.0)
    T.eq(at(95).k, 1.0, "bin 5 without data: bin 4's est")
    T.eq(at(95).c, 0)
    T.eq(at(140).k, 1.0, "constant above the last centre")
    T.near(at(52.5).f, 0.70 + 0.30 * 0.5, 1e-12, "f from the interpolated c")
    T.eq(G.limit(p, "ASPHALT", "brake", 30).k, G.K0, "another direction: the default")
    -- a first observation in bin 3 starts from bin 2's estimate
    local by = changesOf(G.apply(p, steady(3, {bin = 3})))
    T.eq(by.est, nil, "est stays at the inherited 0.8")
    T.eq(binOf(p, "ASPHALT", "lat", 3)[G.EST], 0.8)
  end)

T.test("grip: mixed contact takes the lowest f * k of the surfaces in contact", function()
  local p = fresh()
  for _ = 1, 10 do G.apply(p, steady(9)) end   -- ASPHALT 0.917, c 1 -> f 1
  G.apply(p, steady(3, {surf = "GRASS", src = "game_ai"})) -- GRASS est K0 (ok 0.306)
  -- GRASS est 0.297 (-20 % per loss down to 0.97 of the onset's 3 m/s2; over LOSS_MIN_SHARE)
  for _ = 1, 5 do G.apply(p, loss(3, {surf = "GRASS"})) end
  T.eq(binOf(p, "GRASS", "lat", 2)[G.EST], 0.297)
  local m = G.minLimit(p, {"ASPHALT", "GRASS"}, "lat", 22.5, 1)
  T.eq(m.surf, "GRASS")
  T.near(m.f * m.k, 0.70 * 0.297, 1e-9)
  m = G.minLimit(p, {ASPHALT = 3000, GRASS = 900}, "lat", 22.5, 1)
  T.eq(m.surf, "GRASS", "a load set works too")
  m = G.minLimit(p, {"ASPHALT", false}, "lat", 22.5, 1)
  T.eq(m.surf, nil, "an unknown surface in contact: the default is lower than learned asphalt")
  T.near(m.f * m.k, 0.70 * G.K0, 1e-12)
  m = G.minLimit(p, {"ASPHALT"}, "lat", 22.5, 1)
  T.near(m.f * m.k, 1.0 * 0.917, 1e-12, "asphalt alone")
end)

-- A full profile: 8 surfaces x 3 directions x 5 bins, the widest numbers.
local SURFS = {"ASPHALT", "ASPHALT_WET", "COBBLESTONE", "DIRT_DUSTY", "SANDY_ROAD", "GRAVEL", "FOLIAGE_THIN", "SNOW"}
local function fullProfile()
  local p = fresh()
  p.key = "pickup|vehicles/pickup/d15_4wd_A.pc|" .. string.rep("f", 8)
  p.model, p.config, p.hash = "pickup", "vehicles/pickup/d15_4wd_A.pc", string.rep("f", 8)
  p.updated = "2026-11-23T12:00:00"
  p.profiled = {at = 1764000000, surf = "ASPHALT", moves = 9999} -- 0.3.7's last profiling
  p.stats.runs, p.stats.km, p.stats.events = 999, 12345.678901, {own = 99999, game_ai = 99999, profile = 99999}
  for _, s in ipairs(SURFS) do
    p.surfaces[s] = {}
    for _, dir in ipairs(G.DIRS) do
      local bins = {}
      for i = 1, G.NBINS do
        bins[i] = {0.123 + i / 1000, 1.234 - i / 1000, 0.567, G.COUNT_MAX, G.COUNT_MAX, G.COUNT_MAX}
      end
      p.surfaces[s][dir] = bins
    end
  end
  return p
end

T.test("grip: 8 surfaces full fit the 8 kB literal; validate and JSON round trips", function()
  local p = fullProfile()
  local lit, why = PR.encode(p)
  T.eq(why, nil, "fits: " .. #lit .. " bytes")
  T.ok(#lit < PR.MAX_LITERAL, "literal " .. #lit .. " < " .. PR.MAX_LITERAL)
  io.write(string.format("grip: a full profile (8 surfaces x 3 dirs x 5 bins) is %d bytes as a literal\n", #lit))
  local back = assert(loadstring("return " .. lit))()
  local v, vwhy = PR.validate(back, p.key)
  T.ok(v, "validates: " .. tostring(vwhy))
  T.deepEq(v, p, "literal round trip")
  local j = assert(PR.validate(json.decode(json.encode(p)), p.key))
  T.deepEq(j.surfaces, p.surfaces, "JSON round trip keeps the dense bins")
  local n, best = PR.surfaceSummary(p)
  T.eq(n, 8)
  T.eq(best, 0.567)
  local n0, best0, list0 = PR.surfaceSummary(fresh())
  T.eq(n0, 0, "nothing learned: 0")
  T.eq(best0, nil, "nothing learned: no confidence")
  T.deepEq(list0, {}, "nothing learned: no surfaces (0.4.7)")
end)

T.test("grip: the counts stop at COUNT_MAX; 8 full surfaces leave room for the steer and gear parts", function()
  local p = fresh()
  local b = {0.5, 0.5, 1, G.COUNT_MAX - 1, 0, G.COUNT_MAX}
  p.surfaces.ASPHALT = {lat = {G.newBin(), b, G.newBin(), G.newBin(), G.newBin()}}
  for _ = 1, 3 do G.apply(p, steady(0.5 * GRAV)) end
  G.apply(p, loss(9))
  T.eq(b[G.N_OWN], G.COUNT_MAX)
  T.eq(b[G.N_LOSS], G.COUNT_MAX)
  -- tasks 5-6 add the steer and gear parts: ~1.5 kB together
  local full = fullProfile()
  local reserve = {}
  for i = 1, 9 do
    reserve[i] = {g0 = 0.1234 + i, k = 0.001234, r = {12.345, 23.456, 34.567, 45.678, 56.789, 67.891}, n = 9999}
  end
  full.steer = {g0 = 0.123456, k = 0.00123456, n = 9999, bins = reserve}
  full.gear = {launch = {ASPHALT = 2, GRAVEL = 2, DIRT = 1}, shift = reserve}
  local lit = PR.literal(full)
  local steerGear = #PR.literal({steer = full.steer, gear = full.gear})
  io.write(string.format("grip: a full profile with the steer and gear reserve (%d bytes) is %d bytes\n", steerGear, #lit))
  T.ok(steerGear >= 1400, "a realistic reserve: " .. steerGear)
  local enc, why = PR.encode(full)
  T.eq(why, nil, "fits")
  T.ok(#enc < PR.MAX_LITERAL, #enc .. " < " .. PR.MAX_LITERAL)
  -- a task 3a profile with stats.bins loads without it
  local old = fresh()
  old.stats.bins = {["ASPHALT/lat/2"] = 3}
  T.eq(PR.validate(old, old.key).stats.bins, nil, "stats.bins dropped")
end)

T.test("grip: broken surfaces are rejected (the caller takes the defaults)", function()
  local function why(mut)
    local p = fullProfile()
    mut(p)
    local v, reason = PR.validate(p)
    T.eq(v, nil, "rejected")
    return reason
  end
  T.eq(why(function(p) p.surfaces.ASPHALT.lat[5] = nil end), "type:surfaces.ASPHALT.lat", "4 bins")
  T.eq(why(function(p) p.surfaces.ASPHALT.lat[2] = {1, 1, 1, 1, 1} end), "type:surfaces.ASPHALT.lat.2", "short bin")
  T.eq(why(function(p) p.surfaces.GRAVEL.brake[1][G.EST] = 1.5 end), "type:surfaces.GRAVEL.brake.1", "est > 1.3")
  T.eq(why(function(p) p.surfaces.GRAVEL.brake[1][G.OK] = 1.25 end), "type:surfaces.GRAVEL.brake.1", "ok > est")
  T.eq(why(function(p) p.surfaces.SNOW.accel[3][G.C] = 1.2 end), "type:surfaces.SNOW.accel.3", "c > 1")
  T.eq(why(function(p) p.surfaces.SNOW.accel[3][G.N_LOSS] = -1 end), "type:surfaces.SNOW.accel.3", "negative")
  T.eq(why(function(p) p.surfaces.SNOW.accel[3][1] = "x" end), "type:surfaces.SNOW.accel.3", "a string")
  T.eq(why(function(p) p.surfaces.SNOW.lat = 5 end), "type:surfaces.SNOW.lat", "not a table")
  T.eq(why(function(p) p.surfaces.SNOW = true end), "type:surfaces.SNOW", "a surface not a table")
  local ok = PR.validate((function() local p = fullProfile() p.surfaces.SNOW.yaw = {1} return p end)())
  T.ok(ok and ok.surfaces.SNOW.yaw, "an unknown direction is kept (forward compatible)")
end)

-- The replay ---------------------------------------------------------------------------

local FIX = "tests/lua/fixtures/learn_replay_"

-- Every raise stays under the fixture's raw extreme / g (mu 1); a loss never raises.
local function checkReplay(sum, label)
  local ay, ax = 0, 0
  for _, m in pairs(sum.maxBySeg or {}) do ay, ax = math.max(ay, m.ay), math.max(ax, m.ax) end
  local rises = 0
  for _, ch in ipairs(sum.changes) do
    if ch.why == "loss" then
      T.ok(ch.new <= ch.old, label .. ": a loss lowers (line " .. ch.line .. " " .. ch.q .. ")")
    elseif ch.q ~= "c" and ch.new > ch.old then
      rises = rises + 1
      local cap = (ch.dir == "lat" and ay or ax) / GRAV + 1e-3
      T.ok(ch.new <= cap, string.format("%s: line %d %s %s %.3f over the raw %.3f", label, ch.line, ch.dir, ch.q,
        ch.new, cap))
    end
  end
  for _, s in pairs(sum.profile.surfaces) do
    for _, dir in ipairs(G.DIRS) do
      for _, b in ipairs(s[dir] or {}) do
        T.ok(b[G.OK] <= (dir == "lat" and ay or ax) / GRAV + 1e-3, label .. ": ok under the raw extreme")
      end
    end
  end
  return rises
end

T.test("replay: the fixtures through learn + grip raise nothing over the raw extremes, losses only lower", function()
  local own = R.replayFile(FIX .. "own.jsonl")
  T.ok(checkReplay(own, "own") > 5, "the own AI's fixture raises its brake and accel bins")
  T.ok(own.profile.surfaces.ASPHALT.brake, "brake learned")
  T.eq(own.profile.stats.events.game_ai, 0)
  T.ok(own.profile.stats.events.own > 0, "own events")
  local game = R.replayFile(FIX .. "game.jsonl")
  checkReplay(game, "game")
  T.ok(game.profile.stats.events.game_ai > 0, "game AI events")
  for _, s in pairs(game.profile.surfaces) do
    for _, dir in ipairs(G.DIRS) do
      for _, b in ipairs(s[dir] or {}) do T.eq(b[G.C], 0, "the game AI gives no confidence") end
    end
  end
  checkReplay(R.replayFile(FIX .. "crash.jsonl"), "crash")
  T.eq(next(R.replayFile(FIX .. "game.jsonl", {surface = "unknown"}).profile.surfaces), nil, "unknown: nothing")
  T.ok(R.format(own):find("learned profile", 1, true), "the summary prints the profile")
end)

-- The adapter's mu ---------------------------------------------------------------------

local DT = 1 / 60

local function vec(x, y, z) return {x = x, y = y, z = z} end

-- fearless_vlearn on stubs: a car holding u 20 m/s and r 0.25 rad/s (5 m/s^2) on
-- ASPHALT; getStaticFrictionCoef = mu.
local function adapterRun(mu, profile, frozen, secs)
  local wl = {}
  for i = 0, 3 do wl[i] = {contactMaterialID1 = 10, contactMaterialID2 = 10, downForceRaw = 3500, node1 = i} end
  local obj = {}
  function obj:getVelocity() return vec(0, 20, 0) end
  function obj:getDirectionVector() return vec(0, 1, 0) end
  function obj:getDirectionVectorUp() return vec(0, 0, 1) end
  function obj:getYawAngularVelocity() return 0.25 end
  function obj:getNodePosition(id) return vec(0, id < 2 and 1.4 or -1.4, 0) end
  function obj:getStaticFrictionCoef() return mu end
  local venv = E.newEnv({obj = obj, wheels = {wheels = wl}, electrics = {values = {gearIndex = 3}},
    beamstate = {damage = 0},
    particles = {getMaterialsParticlesTable = function() return {[10] = {name = "ASPHALT"}} end}})
  local M = E.loadExtension(venv, E.VEHICLE_DIR, "fearless_vlearn")
  local sent = {}
  local c = {simDt = DT, send = function(kind, _, f)
    f.kind = kind
    sent[#sent + 1] = f
  end, sendError = function(where, err) sent[#sent + 1] = {kind = "error", where = where, msg = tostring(err)} end}
  for _ = 1, math.floor((secs or 2) / DT) do
    M.step("r1", c, {src = "game_ai", profile = profile, frozen = frozen})
  end
  local plan = M.plan()
  M.finish("r1", c, {profile = profile, frozen = frozen})
  return sent, plan
end

local function kinds(sent, kind)
  local out = {}
  for _, m in ipairs(sent) do if m.kind == kind then out[#out + 1] = m end end
  return out
end

T.test("vlearn: the same motion under mu 0.8 and 1.2 learns k inversely to mu; learn events and plan.kl/c",
  function()
    local ks = {}
    for _, mu in ipairs({0.8, 1.2}) do
      local p = fresh()
      local sent, plan = adapterRun(mu, p)
      T.eq(#kinds(sent, "error"), 0, "no errors")
      local obs = kinds(sent, "learn_obs")[1]
      T.ok(obs and obs.what == "steady" and obs.mu == mu, "the steady carries its mu")
      local b = p.surfaces.ASPHALT.lat[L.bin(20)]
      ks[mu] = b[G.OK]
      T.near(b[G.OK], 5 / (mu * GRAV), 0.002, "k = a / (mu g) at mu " .. mu)
      local ev = kinds(sent, "learn")
      T.ok(#ev >= 1 and ev[1].surf == "ASPHALT" and ev[1].dir == "lat" and ev[1].src == "game_ai"
        and ev[1].why == "game_ai", "learn events")
      T.eq(p.stats.events.game_ai, 1, "one learning event")
      T.eq(plan.kl, G.K0, "plan.kl: the lateral k here (before the steady was told)")
      T.eq(plan.c, 0)
    end
    T.near(ks[0.8] / ks[1.2], 1.2 / 0.8, 0.01, "inverse to mu: the same physical acceleration")
    -- frozen: the steady is told but learns nothing
    local p = fresh()
    local sent = adapterRun(1, p, true)
    T.eq(#kinds(sent, "learn_obs"), 1, "observed")
    T.eq(#kinds(sent, "learn"), 0, "not learned while frozen")
    T.eq(next(p.surfaces), nil)
    -- no profile: observations only
    sent = adapterRun(1, nil)
    T.eq(#kinds(sent, "learn"), 0)
    T.eq(#kinds(sent, "error"), 0)
  end)

-- The limit search (docs/v0.3.5-grip-plan.md 3.4, 8 task 4) ------------------------------

-- A profile whose ASPHALT lat bins (and brake / accel ones) hold ok = est, c.
local function searchProfile(est, c, ok)
  local p = fresh()
  p.surfaces.ASPHALT = {}
  for _, dir in ipairs(G.DIRS) do
    local bins = {}
    for i = 1, G.NBINS do bins[i] = {ok or est, est, c, 1, 0, 0} end
    p.surfaces.ASPHALT[dir] = bins
  end
  return p
end

-- A search bend at est 0.8 (mu 1): a ~0.785, median 0.97 of the limit.
local function bendWith(extra)
  local o = steady(7.7, {probe = true, a_med = 0.97 * 0.8 * GRAV, dur = 3})
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

local function estOf(p, dir, bin) return p.surfaces.ASPHALT[dir][bin or 2][G.EST] end
local function whyOf(list, q)
  for _, ch in ipairs(list) do if ch.q == q then return ch.why end end
  return nil
end

T.test("grip search: a search bend with c 1 raises est 10 % (why probe) and opens the search", function()
  local p, run = searchProfile(0.8, 1), G.newProbeRun()
  T.eq(G.PROBE_STEP, 0.10)
  T.eq(G.PROBE_T, 0)
  T.eq(G.PROBE_PAUSE_S, 60)
  T.eq(G.PROBE_MAX_BIN, 3)
  T.ok(not G.probing(p, run, "ASPHALT", 2), "ok = est: no search open")
  local ch = G.apply(p, bendWith(), {run = run, t = 10})
  T.near(estOf(p, "lat"), 0.88, 1e-9, "est x 1.1")
  T.eq(whyOf(ch, "est"), "probe")
  T.eq(run.pre["ASPHALT|lat|2"], 0.8, "pre = the est before")
  T.ok(G.probing(p, run, "ASPHALT", 2), "the bin searches")
  T.ok(not G.probing(p, run, "ASPHALT", 3), "only that bin")
  T.eq(p.stats.events.own, 1, "one learning event")
  -- T = 0: the next search bend searches again from the new est (the search before is
  -- confirmed once ok reaches its pre)
  ch = G.apply(p, bendWith({a = 0.9 * 0.88 * GRAV, a_med = 0.97 * 0.88 * GRAV}), {run = run, t = 11})
  T.near(estOf(p, "lat"), 0.968, 1e-9, "0.88 x 1.1")
  T.eq(run.pre["ASPHALT|lat|2"], 0.88)
end)

T.test("grip search: each missing condition alone stops the rise", function()
  local cases = {
    {"c 0.8", function() return searchProfile(0.8, 0.8), bendWith() end},
    {"not at the limit", function() return searchProfile(0.8, 1), bendWith({atLimit = false}) end},
    {"no probe", function() return searchProfile(0.8, 1), bendWith({probe = false}) end},
    {"probe missing", function() return searchProfile(0.8, 1), bendWith({probe = "yes"}) end},
    {"game AI", function() return searchProfile(0.8, 1), bendWith({src = "game_ai"}) end},
    {"bin 4", function() return searchProfile(0.8, 1), bendWith({bin = 4}) end},
    {"bin 5", function() return searchProfile(0.8, 1), bendWith({bin = 5}) end},
    {"brake", function() return searchProfile(0.8, 1), bendWith({dir = "brake"}) end},
    {"accel", function() return searchProfile(0.8, 1), bendWith({dir = "accel"}) end},
    {"median 0.92", function() return searchProfile(0.8, 1), bendWith({a_med = 0.92 * 0.8 * GRAV}) end},
    {"no median", function() return searchProfile(0.8, 1), bendWith({a_med = false}) end},
  }
  for _, case in ipairs(cases) do
    local p, o = case[2]()
    local dir, bin = o.dir, o.bin
    G.apply(p, o, {run = G.newProbeRun(), t = 0})
    T.ok(estOf(p, dir, bin) <= 0.8 + 1e-9, case[1] .. ": est stays " .. estOf(p, dir, bin))
  end
  -- c 0.9 that this steady lifts to 1 searches (c after its rise)
  local p = searchProfile(0.8, 0.9)
  G.apply(p, bendWith(), {run = G.newProbeRun(), t = 0})
  T.near(estOf(p, "lat"), 0.88, 1e-9, "c 0.9 + 0.1 = 1 searches")
  -- frozen, no run, no ctx: nothing
  p = searchProfile(0.8, 1)
  T.eq(#G.apply(p, bendWith(), {frozen = true, run = G.newProbeRun(), t = 0}), 0, "frozen")
  G.apply(p, bendWith(), {t = 0})
  T.eq(estOf(p, "lat"), 0.8, "no run state: no search")
  G.apply(p, bendWith())
  T.eq(estOf(p, "lat"), 0.8, "no ctx: no search (the old calls)")
  -- the median must reach PROBE_HOLD of the limit: just at it searches
  p = searchProfile(0.8, 1)
  G.apply(p, bendWith({a_med = G.PROBE_HOLD * 0.8 * GRAV}), {run = G.newProbeRun(), t = 0})
  T.near(estOf(p, "lat"), 0.88, 1e-9, "a_med = PROBE_HOLD x est x mu x g searches")
end)

T.test("grip search: est stops at K_MAX; between the bins' centres the step is from the limit driven by", function()
  local p, run = searchProfile(1.25, 1), G.newProbeRun()
  G.apply(p, bendWith({a = 0.9 * 1.25 * GRAV, a_med = 0.97 * 1.25 * GRAV}), {run = run, t = 0})
  T.eq(estOf(p, "lat"), G.K_MAX, "1.25 x 1.1 capped at K_MAX")
  local ch = G.apply(p, bendWith({a = 0.9 * 1.3 * GRAV, a_med = 0.97 * 1.3 * GRAV}), {run = run, t = 1})
  T.eq(estOf(p, "lat"), G.K_MAX, "at K_MAX: no rise")
  T.eq(whyOf(ch, "est"), nil, "no est change")
  -- bin 2 (centre 22.5) at 0.8 next to bin 3 (centre 40) at 0.6: at 31.25 m/s the car
  -- drives by 0.7; the bend that held 0.97 of 0.7 searches, est at most 0.7 x 1.1
  p = searchProfile(0.8, 1)
  p.surfaces.ASPHALT.lat[3] = {0.6, 0.6, 1, 1, 0, 0}
  G.apply(p, bendWith({a = 0.6 * GRAV, a_med = 0.97 * 0.7 * GRAV, v = 31.25}), {run = G.newProbeRun(), t = 0})
  T.near(estOf(p, "lat"), 0.8, 1e-9, "0.7 x 1.1 = 0.77 < 0.8: no rise over what was driven")
  p = searchProfile(0.7, 1)
  p.surfaces.ASPHALT.lat[3] = {0.6, 0.6, 1, 1, 0, 0}
  G.apply(p, bendWith({a = 0.6 * GRAV, a_med = 0.97 * 0.65 * GRAV, v = 31.25}), {run = G.newProbeRun(), t = 0})
  T.near(estOf(p, "lat"), 0.715, 1e-9, "driven by 0.65: est 0.7 -> 0.65 x 1.1")
end)

T.test("grip search: an abort takes est back to pre, keeps c and pauses the bin 60 s; then it searches again",
  function()
    local p, run = searchProfile(0.8, 1), G.newProbeRun()
    G.apply(p, bendWith(), {run = run, t = 5})
    T.near(estOf(p, "lat"), 0.88, 1e-9, "searching")
    local abort = {kind = "probe_abort", dir = "lat", bin = 2, surf = "ASPHALT", why = "beta", src = "own"}
    local ch = G.apply(p, abort, {run = run, t = 6})
    T.eq(estOf(p, "lat"), 0.8, "est back to pre")
    T.eq(whyOf(ch, "est"), "probe_abort")
    T.eq(binOf(p, "ASPHALT", "lat", 2)[G.C], 1, "c stays (no slide)")
    T.eq(binOf(p, "ASPHALT", "lat", 2)[G.N_LOSS], 0, "not a loss")
    T.ok(not G.probing(p, run, "ASPHALT", 2), "the search is closed")
    T.eq(run.lossT["ASPHALT|lat|2"], 6, "the pause starts")
    T.eq(#G.apply(p, abort, {run = run, t = 7}), 0, "a second abort without a search does nothing")
    -- paused: the next search bend learns but does not search, and says why
    local _, note = G.apply(p, bendWith(), {run = run, t = 6 + 59})
    T.eq(estOf(p, "lat"), 0.8, "no search within 60 s")
    T.eq(note, "probe_pause", "the pause held it back")
    _, note = G.apply(p, bendWith({probe = false}), {run = run, t = 6 + 59.5})
    T.eq(note, nil, "no pause note when the bend could not search anyway")
    G.apply(p, bendWith(), {run = run, t = 6 + 60})
    T.near(estOf(p, "lat"), 0.84, 1e-9, "after 60 s it searches again, by the halved step 5 %")
    -- an abort while frozen still acts
    G.apply(p, abort, {run = run, t = 70, frozen = true})
    T.eq(estOf(p, "lat"), 0.8, "frozen: the abort acts")
    -- an abort keeps est >= ok
    p, run = searchProfile(0.8, 1), G.newProbeRun()
    G.apply(p, bendWith(), {run = run, t = 0})
    binOf(p, "ASPHALT", "lat", 2)[G.OK] = 0.85
    G.apply(p, abort, {run = run, t = 1})
    T.eq(estOf(p, "lat"), 0.85, "est = max(ok, pre)")
  end)

T.test("grip search: a loss in a search caps est at pre; every loss pauses its bin, either driver, any direction",
  function()
    local p, run = searchProfile(0.8, 1), G.newProbeRun()
    G.apply(p, bendWith(), {run = run, t = 0})
    -- a slide at 0.86: the plain cut would keep 0.97 x 0.86 = 0.834 > pre
    G.apply(p, loss(0.86 * GRAV), {run = run, t = 1})
    T.eq(estOf(p, "lat"), 0.8, "est <= pre")
    T.ok(not G.probing(p, run, "ASPHALT", 2), "the search is closed")
    T.eq(run.lossT["ASPHALT|lat|2"], 1)
    T.near(binOf(p, "ASPHALT", "lat", 2)[G.C], 0.7, 1e-9, "c - 0.3")
    -- the game AI's loss and a brake loss pause their bins too
    G.apply(p, loss(5, {src = "game_ai", bin = 3}), {run = run, t = 2})
    T.eq(run.lossT["ASPHALT|lat|3"], 2, "the game AI's loss pauses")
    G.apply(p, loss(5, {dir = "brake", bin = 2}), {run = run, t = 3})
    T.eq(run.lossT["ASPHALT|brake|2"], 3, "a brake loss pauses its bin")
    T.near(estOf(p, "brake"), 0.8 * G.LOSS_CUT, 1e-9, "the brake bin's own cut (no search there)")
    -- a paused bin back at c 1 does not search within 60 s of the loss
    local q, r2 = searchProfile(0.8, 1), G.newProbeRun()
    G.apply(q, loss(0.9 * GRAV), {run = r2, t = 0})
    binOf(q, "ASPHALT", "lat", 2)[G.C] = 1
    local _, note = G.apply(q, bendWith(), {run = r2, t = 30})
    T.eq(estOf(q, "lat"), 0.8, "paused after the loss")
    T.eq(note, "probe_pause")
    G.apply(q, bendWith(), {run = r2, t = 60})
    T.near(estOf(q, "lat"), 0.84, 1e-9, "60 s after the loss it searches, by the halved step 5 %")
  end)

T.test("grip search: a low-demand loss (loss_low) in an open search keeps est and pre, no pause, no halving, "
  .. "takes confidence (0.4.1 review 5)", function()
  local p, run = searchProfile(0.8, 1), G.newProbeRun()
  G.apply(p, bendWith(), {run = run, t = 0})
  T.near(estOf(p, "lat"), 0.88, 1e-9, "the search is open at 0.88")
  local c = binOf(p, "ASPHALT", "lat", 2)[G.C]
  local ch = G.apply(p, loss(0.3 * 0.88 * GRAV), {run = run, t = 1})
  T.eq(changesOf(ch).est, nil, "no est change")
  T.near(estOf(p, "lat"), 0.88, 1e-9, "est stays at the search's value, not back at pre")
  T.eq(whyOf(ch, "c"), "loss_low")
  T.near(binOf(p, "ASPHALT", "lat", 2)[G.C], c - G.C_LOSS, 1e-9, "confidence drops")
  T.eq(run.pre["ASPHALT|lat|2"], 0.8, "the search stays open with its pre")
  T.ok(G.probing(p, run, "ASPHALT", 2), "the bin still searches")
  T.eq(run.lossT["ASPHALT|lat|2"], nil, "no pause")
  T.eq(run.step["ASPHALT|lat|2"], nil, "the step is not halved")
  -- a loss over the share still closes it at pre
  G.apply(p, loss(0.86 * GRAV), {run = run, t = 2})
  T.eq(estOf(p, "lat"), 0.8, "est <= pre")
  T.eq(run.lossT["ASPHALT|lat|2"], 2)
end)

T.test("grip search: each abort or loss halves its bin's step for the run (10 -> 5 -> 2.5 %, floor 2.5 %)",
  function()
    T.eq(G.PROBE_STEP_MIN, 0.025)
    local p, run = searchProfile(0.8, 1), G.newProbeRun()
    T.eq(next(run.step), nil, "a new run: every bin at PROBE_STEP")
    local abort = {kind = "probe_abort", dir = "lat", bin = 2, surf = "ASPHALT", why = "line", src = "own"}
    local t = 0
    -- search (step), abort, wait out the pause: the step each time
    local function cycle()
      local before = estOf(p, "lat")
      G.apply(p, bendWith({a = 0.9 * before * GRAV, a_med = 0.97 * before * GRAV}), {run = run, t = t})
      local rise = estOf(p, "lat") / before - 1
      G.apply(p, abort, {run = run, t = t + 1})
      t = t + 61
      return rise
    end
    T.near(cycle(), 0.10, 1e-3, "the run's first search: 10 %")
    T.near(run.step["ASPHALT|lat|2"], 0.05, 1e-9, "the abort halves the step")
    T.near(cycle(), 0.05, 1e-3, "after one abort: 5 %")
    T.near(cycle(), 0.025, 2e-3, "after two: 2.5 %")
    T.near(cycle(), 0.025, 2e-3, "the floor PROBE_STEP_MIN holds")
    T.eq(run.step["ASPHALT|lat|2"], G.PROBE_STEP_MIN)
    T.eq(run.step["ASPHALT|lat|3"], nil, "the other bins keep 10 %")
    -- a loss halves too (any driver), and the step is the run's: a new run starts at 10 %
    G.apply(p, loss(0.9 * GRAV, {bin = 3, src = "game_ai"}), {run = run, t = t})
    T.near(run.step["ASPHALT|lat|3"], 0.05, 1e-9, "a loss halves its bin's step")
    T.eq(p.surfaces.ASPHALT.lat[2].step, nil, "nothing in the profile")
    local q, r2 = searchProfile(0.8, 1), G.newProbeRun()
    G.apply(q, bendWith(), {run = r2, t = 0})
    T.near(estOf(q, "lat"), 0.88, 1e-9, "a new run: 10 % again")
  end)

T.test("grip search: a search left open by an earlier run (c 1, est > ok) is guarded with a lazy pre", function()
  local p = searchProfile(0.88, 1, 0.8)
  local run = G.newProbeRun()
  T.ok(G.probing(p, run, "ASPHALT", 2), "est 0.88 over ok 0.8 at c 1: an open search")
  T.eq(run.pre["ASPHALT|lat|2"], 0.8, "pre = max(ok, est / 1.1)")
  local abort = {kind = "probe_abort", dir = "lat", bin = 2, surf = "ASPHALT", why = "line", src = "own"}
  G.apply(p, abort, {run = run, t = 1})
  T.eq(estOf(p, "lat"), 0.8, "the abort takes it back")
  -- ok above est / 1.1: pre = ok
  p, run = searchProfile(0.88, 1, 0.84), G.newProbeRun()
  T.ok(G.probing(p, run, "ASPHALT", 2))
  T.eq(run.pre["ASPHALT|lat|2"], 0.84)
  -- a loss first: est capped at the lazy pre
  p, run = searchProfile(0.88, 1, 0.8), G.newProbeRun()
  G.apply(p, loss(0.87 * GRAV), {run = run, t = 1})
  T.eq(estOf(p, "lat"), 0.8, "the loss caps est at the lazy pre")
  -- c under 1, ok = est, bins 4-5 or no data: no open search
  T.ok(not G.probing(searchProfile(0.88, 0.9, 0.8), G.newProbeRun(), "ASPHALT", 2), "c 0.9")
  T.ok(not G.probing(searchProfile(0.8, 1), G.newProbeRun(), "ASPHALT", 2), "ok = est")
  T.ok(not G.probing(searchProfile(0.88, 1, 0.8), G.newProbeRun(), "ASPHALT", 4), "bin 4")
  T.ok(not G.probing(fresh(), G.newProbeRun(), "ASPHALT", 2), "no data")
  T.ok(not G.probing(searchProfile(0.88, 1, 0.8), nil, "ASPHALT", 2), "no run state")
  T.ok(not G.probing(searchProfile(0.88, 1, 0.8), G.newProbeRun(), "RUBBER", 2), "unknown surface")
  -- the first look decides: once the run looked at the key, a later c 1 is not an earlier run's search
  p, run = searchProfile(0.88, 0.9, 0.8), G.newProbeRun()
  T.ok(not G.probing(p, run, "ASPHALT", 2))
  binOf(p, "ASPHALT", "lat", 2)[G.C] = 1
  T.ok(not G.probing(p, run, "ASPHALT", 2), "looked at already")
  -- a confirmed search closes: the next steady with ok >= pre
  p, run = searchProfile(0.8, 1), G.newProbeRun()
  G.apply(p, bendWith(), {run = run, t = 0})
  G.apply(p, bendWith({a = 0.82 * GRAV, probe = false}), {run = run, t = 1})
  T.eq(run.pre["ASPHALT|lat|2"], false, "ok 0.82 >= pre 0.8: confirmed")
  T.ok(not G.probing(p, run, "ASPHALT", 2), "no open search")
  T.near(estOf(p, "lat"), 0.88, 1e-9, "est stays")
end)

T.test("grip search: the search never touches the stop or the braking bins", function()
  local p, run = searchProfile(0.8, 1), G.newProbeRun()
  for i = 1, 20 do
    local est = estOf(p, "lat")
    G.apply(p, bendWith({a = 0.9 * est * GRAV, a_med = 0.97 * est * GRAV}), {run = run, t = i})
    G.apply(p, bendWith({dir = "brake", a = 0.79 * GRAV, a_med = 0.8 * GRAV}), {run = run, t = i})
  end
  T.eq(estOf(p, "lat"), G.K_MAX, "lat searched up to K_MAX")
  for _, dir in ipairs({"brake", "accel"}) do
    for i = 1, G.NBINS do T.eq(estOf(p, dir, i), 0.8, dir .. " bin " .. i .. " unchanged") end
  end
  for i = 4, 5 do T.eq(estOf(p, "lat", i), 0.8, "lat bin " .. i .. " unchanged") end
end)

-- Task 5: the real steer part (g0, K on 6 surfaces with the widest numbers)
-- beside 8 full surfaces and task 6's gear reserve still fits.
T.test("grip: 8 full surfaces, a full steer (6 surfaces) and the gear reserve fit the 8 kB literal", function()
  local full = fullProfile()
  full.steer = {g0 = 0.123456789012, k = {}}
  for i = 1, 6 do
    full.steer.k[SURFS[i]] = {k = 0.00123456789012 + i * 1e-9, s = 3599.12345678901}
  end
  local reserve = {}
  for i = 1, 9 do reserve[i] = {r = {12.345, 23.456, 34.567, 45.678, 56.789, 67.891}, n = 9999} end
  full.gear = {launch = {ASPHALT = 2, GRAVEL = 2, DIRT = 1}, shift = reserve}
  local enc, why = PR.encode(full)
  io.write(string.format("grip: a full profile with a full steer (%d bytes) and the gear reserve is %d bytes\n",
    #PR.literal(full.steer), #enc))
  T.eq(why, nil, "fits")
  T.ok(#enc < PR.MAX_LITERAL, #enc .. " < " .. PR.MAX_LITERAL)
  local back = assert(PR.validate(assert(loadstring("return " .. enc))(), full.key))
  T.eq(PR.literal(back.steer), PR.literal(full.steer), "the steer survives the round trip (to the literal's digits)")
end)

-- The profiling moves' results (docs/v0.3.7-profiling-plan.md 3.5, 10.4-10.5) -------------

local function measured(kind, aOk, aPre, extra)
  local o = {kind = kind, src = "profile", dir = "lat", bin = 2, surf = "ASPHALT", v = 20, mu = 1,
    a_ok = aOk, a_pre = aPre}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- A profile whose ASPHALT lat bin 2 holds {ok, est, c} (one own count: data).
local function withBin(ok, est, c)
  local p = fresh()
  local bins = {}
  for i = 1, G.NBINS do bins[i] = G.newBin() end
  bins[2] = {ok, est, c, 1, 0, 0}
  p.surfaces.ASPHALT = {lat = bins}
  return p
end

local function bin2(p, dir) return p.surfaces.ASPHALT[dir or "lat"][2] end

T.test("grip profile: a limit sets ok, est 0.97 * a_pre / g' and c 1; one profile event, one loss count", function()
  local p = fresh()
  local ch = G.apply(p, measured("limit", 0.6 * GRAV, 0.8 * GRAV))
  local b = bin2(p)
  T.near(b[G.OK], 0.6, 1e-9, "ok = a_ok / g'")
  T.near(b[G.EST], 0.776, 1e-9, "est = 0.97 * a_pre / g'")
  T.eq(b[G.C], 1, "a measured limit: full confidence")
  T.eq(b[G.N_LOSS], 1, "the loss count")
  T.eq(b[G.N_OWN] + b[G.N_GAME], 0, "no other count")
  T.ok(#ch >= 3, "ok, est and c change")
  for _, x in ipairs(ch) do
    T.eq(x.src, "profile", "the change's source")
    T.eq(x.why, "profile_limit", "the change's why")
  end
  T.eq(p.stats.events.profile, 1, "stats.events.profile")
  T.eq(p.stats.events.own, 0, "own events untouched")
  T.eq(p.stats.events.game_ai, 0, "game AI events untouched")
  -- g' = mu * g at the observation
  local q = fresh()
  G.apply(q, measured("limit", 0.3 * GRAV, 0.4 * GRAV, {mu = 0.5}))
  T.near(bin2(q)[G.EST], 0.776, 1e-9, "mu 0.5 halves g'")
end)

T.test("grip profile: a limit may lower est (no 20 % cut rule) and an older higher ok with it (10.4)", function()
  local p = withBin(0.5, 1.2, 0.3)
  G.apply(p, measured("limit", 0.55 * GRAV, 0.7 * GRAV))
  T.near(bin2(p)[G.EST], 0.679, 1e-9, "est 1.2 -> 0.679: more than LOSS_CUT's 20 %")
  T.near(bin2(p)[G.OK], 0.55, 1e-9, "ok rises")
  T.eq(bin2(p)[G.C], 1)
  local q = withBin(0.9, 1.0, 0.5)
  G.apply(q, measured("limit", 0.6 * GRAV, 0.5 * GRAV))
  T.near(bin2(q)[G.OK], 0.485, 1e-9, "the old ok falls to the measured edge")
  T.near(bin2(q)[G.EST], 0.485, 1e-9, "est = 0.97 * a_pre / g'")
  -- Codex 0.3.7: a learned a_ok 10 m/s^2, then a measured a_pre 8 m/s^2
  local r = withBin(10 / GRAV, 10 / GRAV, 0.5)
  G.apply(r, measured("limit", 9, 8))
  T.ok(bin2(r)[G.EST] * GRAV <= 0.97 * 8 + 1e-9, "est * mu * g <= 0.97 * a_pre on a learned profile")
  T.ok(bin2(r)[G.OK] <= bin2(r)[G.EST], "ok <= est")
  T.eq(bin2(r)[G.C], 1)
end)

T.test("grip profile: a limit without a usable a_pre is a floor; a floor keeps c and never lowers est", function()
  for _, aPre in ipairs({false, 0, -1, 0 / 0}) do
    local p = withBin(0.5, 0.8, 0.4)
    local ch = G.apply(p, measured("limit", 0.7 * GRAV, aPre or nil))
    local b = bin2(p)
    T.near(b[G.OK], 0.7, 1e-9, "ok rises: a_pre " .. tostring(aPre))
    T.near(b[G.EST], 0.8, 1e-9, "est stays")
    T.eq(b[G.C], 0.4, "c stays")
    T.eq(b[G.N_OWN], 2, "the floor's own count")
    T.eq(b[G.N_LOSS], 0, "no loss count")
    T.eq(ch[1].why, "profile_floor")
  end
  local p = withBin(0.5, 0.8, 0.4)
  G.apply(p, measured("floor", 0.9 * GRAV, 2 * GRAV))
  T.near(bin2(p)[G.OK], 0.9, 1e-9, "floor: ok rises")
  T.near(bin2(p)[G.EST], 0.9, 1e-9, "floor: est rises to ok (a floor ignores a_pre)")
  T.eq(bin2(p)[G.C], 0.4, "floor: c stays")
  T.eq(p.stats.events.profile, 1)
  local q = withBin(0.5, 0.8, 0.4)
  T.eq(#G.apply(q, measured("floor", 0.3 * GRAV)), 0, "a floor under ok changes nothing")
  T.eq(q.stats.events.profile, 0, "and is no event")
  T.eq(bin2(q)[G.EST], 0.8)
end)

T.test("grip profile: only src profile gives limit / floor; profile gives nothing else; frozen measures nothing",
  function()
    for _, src in ipairs({"own", "game_ai", nil}) do
      for _, kind in ipairs({"limit", "floor"}) do
        local p = withBin(0.5, 0.8, 0.4)
        local o = measured(kind, 0.9 * GRAV, 1.2 * GRAV)
        o.src = src
        T.eq(#G.apply(p, o), 0, tostring(src) .. " " .. kind .. ": skipped")
        T.deepEq(bin2(p), {0.5, 0.8, 0.4, 1, 0, 0}, "bin untouched")
      end
    end
    local p = withBin(0.5, 0.8, 0.4)
    T.eq(#G.apply(p, steady(0.9 * GRAV, {src = "profile"})), 0, "a profile steady: skipped")
    T.eq(#G.apply(p, loss(0.3 * GRAV, {src = "profile"})), 0, "a profile loss: skipped")
    for _, kind in ipairs({"limit", "floor"}) do
      T.eq(#G.apply(p, measured(kind, 0.9 * GRAV, 1.2 * GRAV), {frozen = true}), 0, "frozen " .. kind)
    end
    T.deepEq(bin2(p), {0.5, 0.8, 0.4, 1, 0, 0}, "bin untouched")
    T.eq(p.stats.events.profile, 0)
    -- own and game AI behave as before
    local q = fresh()
    G.apply(q, steady(0.6 * GRAV))
    T.eq(q.stats.events.own, 1, "own steady counted as own")
    T.eq(q.stats.events.profile, 0)
  end)

T.test("grip profile: an observation over K_MAX is cut before it is set; the profile stays valid", function()
  for _, kind in ipairs({"limit", "floor"}) do
    local p = fresh()
    G.apply(p, measured(kind, 5 * GRAV, 6 * GRAV))
    -- a limit keeps 0.97 of the cut a_pre (10.4): ok and est both
    local want = kind == "limit" and math.floor(G.LOSS_KEEP * G.K_MAX * 1000 + 1e-6) / 1000 or G.K_MAX
    T.eq(bin2(p)[G.OK], want, kind .. ": ok at K_MAX (a limit: 0.97 of it)")
    T.eq(bin2(p)[G.EST], want, kind .. ": est at K_MAX (a limit: 0.97 of it)")
    local v, why = PR.validate(p, p.key)
    T.ok(v ~= nil, kind .. ": valid: " .. tostring(why))
  end
end)

T.test("grip profile: only the observation's bin changes; the bins above keep their values", function()
  local p = withBin(0.5, 0.8, 0.4)
  local before = {}
  for i = 1, G.NBINS do before[i] = {unpack(p.surfaces.ASPHALT.lat[i])} end
  local up0 = G.limit(p, "ASPHALT", "lat", G.CENTERS[4])
  G.apply(p, measured("limit", 0.9 * GRAV, 1.1 * GRAV))
  for i = 1, G.NBINS do
    if i ~= 2 then T.deepEq(p.surfaces.ASPHALT.lat[i], before[i], "bin " .. i .. " untouched") end
  end
  T.eq(p.surfaces.ASPHALT.brake, nil, "no other direction")
  local up1 = G.limit(p, "ASPHALT", "lat", G.CENTERS[4])
  T.eq(up1.c, 0, "an empty bin above stays at c 0")
  T.ok(up1.k >= up0.k, "it takes the lower bin's est, as before (effective)")
end)

T.test("grip profile: after a limit the allowed f * est * mu * g <= 0.97 * a_pre at every cap", function()
  for _, mu in ipairs({0.6, 1.0, 1.15}) do
    for _, aPre in ipairs({4, 8, 11, 20}) do
      local p = withBin(0.2, 1.3, 0)
      local aOk = 0.85 * aPre
      G.apply(p, measured("limit", aOk, aPre, {mu = mu}))
      for cap = 0.70, 1.0001, 0.05 do
        local lim = G.limit(p, "ASPHALT", "lat", G.CENTERS[2], cap)
        local allowed = lim.f * lim.k * mu * GRAV
        T.ok(allowed <= 0.97 * aPre + 1e-6,
          string.format("mu %.2f a_pre %g cap %.2f: %.3f <= %.3f", mu, aPre, cap, allowed, 0.97 * aPre))
      end
    end
  end
end)

-- Slide episodes (0.4.2 9c, docs/v0.4.2-slide-plan.md 3.1, DoD 5.1) ---------------------

T.test("grip: a lost slide cuts est by at least 20 % whatever its a0 (no loss_low), else 0.97 a0 / g", function()
  -- a high a0 (0.97 a0 / g over est): a normal loss would not cut, a lost slide cuts 20 %
  local p = searchProfile(0.8, 0.5)
  local ch = G.apply(p, loss(1.2 * GRAV, {why = "slide_lost", lost = true}))
  T.near(estOf(p, "lat"), 0.64, 1e-9, "est 0.8 -> 0.64 at a high a0")
  T.eq(whyOf(ch, "est"), "slide_lost")
  T.near(binOf(p, "ASPHALT", "lat", 2)[G.C], 0.2, 1e-9, "confidence -0.3")
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.OK], 0.64, "ok <= est")
  local q = searchProfile(0.8, 0.5)
  G.apply(q, loss(1.2 * GRAV, {why = "slide_cost"}))
  T.eq(estOf(q, "lat"), 0.8, "control: a cost slide at a high a0 keeps est (a normal loss)")
  -- a low a0 (loss_low for a normal loss): still 20 %
  p = searchProfile(0.8, 0.5)
  ch = G.apply(p, loss(0.1 * GRAV, {why = "slide_lost", lost = true}))
  T.near(estOf(p, "lat"), 0.64, 1e-9, "est 0.8 -> 0.64 at a low a0")
  T.eq(whyOf(ch, "c"), "slide_lost", "no loss_low exemption")
  -- an a0 that counts and is lower than the 20 % cut: 0.97 a0 / g
  p = searchProfile(0.8, 0.5)
  G.apply(p, loss(0.5 * GRAV, {why = "slide_lost", lost = true}))
  T.near(estOf(p, "lat"), 0.485, 1e-9, "0.97 * 0.5")
  -- never under K_FLOOR
  p = searchProfile(0.16, 0.5)
  G.apply(p, loss(0.1 * GRAV, {why = "slide_lost", lost = true}))
  T.eq(estOf(p, "lat"), G.K_FLOOR)
end)

T.test("grip: a lost slide in an open search closes it at pre, pauses the bin and halves its step", function()
  local p, run = searchProfile(0.8, 1), G.newProbeRun()
  G.apply(p, bendWith(), {run = run, t = 0})
  T.near(estOf(p, "lat"), 0.88, 1e-9, "the search is open")
  G.apply(p, loss(0.1 * GRAV, {why = "slide_lost", lost = true}), {run = run, t = 1})
  T.near(estOf(p, "lat"), 0.704, 1e-9, "20 % under the search's 0.88 (under its pre 0.8)")
  T.eq(run.pre["ASPHALT|lat|2"], false, "the search is closed")
  T.eq(run.lossT["ASPHALT|lat|2"], 1, "the bin pauses")
  T.eq(run.step["ASPHALT|lat|2"], G.PROBE_STEP / 2, "the step halves")
end)

T.test("grip: the slide episode's log record changes nothing", function()
  local p = searchProfile(0.8, 0.5)
  local ch = G.apply(p, {kind = "slide", ctl = "ok", dir = "lat", bin = 2, surf = "ASPHALT", src = "own", dur = 1,
    beta_max = 8, a0 = 7, v = 20})
  T.eq(#ch, 0, "no changes")
  T.eq(estOf(p, "lat"), 0.8)
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.C], 0.5)
end)

-- 0.4.3 A1a: a lateral loss counts only where the path asked for lateral grip ------------

T.test("grip: an own lateral loss where the line asked under LINE_MIN_K is no lateral evidence (path_low)", function()
  local function bins(est)
    local p = fresh()
    p.surfaces.ASPHALT = {lat = {G.newBin(), {0.5, est, 0.6, 3, 0, 1}, G.newBin(), G.newBin(), G.newBin()},
      accel = {G.newBin(), {0.4, 0.6, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin()}}
    return p, binOf(p, "ASPHALT", "lat", 2), binOf(p, "ASPHALT", "accel", 2)
  end
  local low = 0.2 * 1.5 * GRAV -- a straight: under LINE_MIN_K * mu * g
  for _, extra in ipairs({{why = "beta"}, {why = "yaw"}, {why = "countersteer"}, {why = "line", aNeed = 6},
    {why = "slide_cost"}, {why = "slide_lost", lost = true}}) do
    local p, lat, acc = bins(0.57)
    local o = loss(6.68, {mu = 1.5, aPath = low})
    for k, v in pairs(extra) do o[k] = v end
    local run = G.newProbeRun()
    local ch, note = G.apply(p, o, {run = run, t = 10})
    T.eq(note, "path_low", extra.why)
    T.eq(lat[G.EST], 0.57, extra.why .. ": est unchanged")
    T.eq(lat[G.OK], 0.5, extra.why .. ": ok unchanged")
    T.near(lat[G.C], 0.6, 1e-9, extra.why .. ": confidence unchanged")
    T.eq(lat[G.N_LOSS], 1, extra.why .. ": not counted as a loss")
    T.eq(acc[G.EST], 0.6, extra.why .. ": accel untouched")
    T.eq(#ch, 0, extra.why .. ": nothing changed")
    T.eq(run.lossT["ASPHALT|lat|2"], nil, extra.why .. ": no search pause")
    T.eq(run.step["ASPHALT|lat|2"], nil, extra.why .. ": no step halving")
  end
  -- a power slide: the accel bin takes the loss, lat unchanged
  local p, lat, acc = bins(0.57)
  local snapLat = {lat[1], lat[2], lat[3], lat[4], lat[5], lat[6]}
  local run = G.newProbeRun()
  local ch, note = G.apply(p, loss(6.68, {why = "slide_lost", lost = true, mu = 1.5, aPath = low, power = true}),
    {run = run, t = 10})
  T.eq(note, "path_low")
  T.deepEq(lat, snapLat, "the lateral bin unchanged")
  T.near(acc[G.EST], 0.48, 1e-9, "accel est cut by LOSS_CUT")
  T.eq(acc[G.OK], 0.4, "ok under est stays")
  T.near(acc[G.C], 0.2, 1e-9, "accel confidence down")
  T.eq(acc[G.N_LOSS], 1, "accel loss counted")
  for _, c in ipairs(ch) do
    T.eq(c.dir, "accel")
    T.eq(c.why, "power_slide")
  end
  T.eq(run.lossT["ASPHALT|accel|2"], 10, "the accel bin's loss time")
  -- a low accel est: ok capped at est, est not under the floor
  local q = fresh()
  q.surfaces.ASPHALT = {accel = {G.newBin(), {0.16, 0.16, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin()}}
  G.apply(q, loss(6.68, {mu = 1.5, aPath = low, power = true}))
  T.near(binOf(q, "ASPHALT", "accel", 2)[G.EST], G.K_FLOOR, 1e-9, "floored")
  T.near(binOf(q, "ASPHALT", "accel", 2)[G.OK], G.K_FLOOR, 1e-9, "ok capped at est")
  -- a real bend (aPath over LINE_MIN_K): cut exactly as before
  local r, rl = bins(0.6)
  local by = changesOf(G.apply(r, loss(0.4 * 1.5 * GRAV, {mu = 1.5, aPath = 0.6 * 1.5 * GRAV, power = true})))
  T.eq(by.est and by.est.new, 0.48, "a real bend cuts the lateral est")
  T.eq(rl[G.EST], 0.48)
  T.eq(binOf(r, "ASPHALT", "accel", 2)[G.EST], 0.6, "accel untouched")
  -- the game AI with a low aPath: unchanged behaviour
  local gp, gl = bins(0.6)
  G.apply(gp, loss(0.4 * 1.5 * GRAV, {mu = 1.5, aPath = low, src = "game_ai"}))
  T.eq(gl[G.EST], 0.48, "game AI cuts as before")
  -- an uncontrolled slide without aPath: the safety cut as before
  local up, ul = bins(0.57)
  G.apply(up, loss(6.68, {why = "slide_lost", lost = true, mu = 1.5}))
  T.near(ul[G.EST], 0.44, 1e-9, "no aPath: the safety cut (0.97 of its onset)")
end)

T.test("grip: learn's own slide on a straight through grip leaves the lateral est (path_low)", function()
  local p = fresh()
  p.surfaces.ASPHALT = {lat = {G.newBin(), {0.5, 0.57, 0.6, 3, 0, 0}, G.newBin(), G.newBin(), G.newBin()}}
  local contact = {}
  for i = 1, 4 do contact[i] = {mat = "ASPHALT", load = 4000} end
  contact = L.contact(contact)
  local s, notes = L.new(), {}
  for i = 1, 240 do -- 4 s at 60 Hz: 0.5 s straight, then a 22 deg slide with countersteer
    local slide = i > 30
    local obs = {u = 20, r = 0.25, steer = 0.2, contact = contact, src = "own", gear = 3, mu = 1.5,
      beta = slide and math.rad(22) or 0, slide = slide and 0.6 or 0, pathLat = 0.4,
      demand = {lat = 5.5, accel = 0}, limit = {lat = 6, accel = 4}}
    for _, o in ipairs(L.step(s, obs, 1 / 60)) do
      if o.kind == "loss" then
        local _, note = G.apply(p, o)
        notes[#notes + 1] = (o.why or "?") .. ":" .. tostring(note)
      end
    end
  end
  T.ok(#notes >= 1, "a loss was told: " .. table.concat(notes, " "))
  T.eq(notes[1], "slide_lost:path_low")
  T.eq(binOf(p, "ASPHALT", "lat", 2)[G.EST], 0.57, "lat est unchanged")
end)

T.test("grip: a yaw or line loss under power with a low aPath is path_low, the accel bin unchanged", function()
  for _, extra in ipairs({{why = "yaw"}, {why = "line", aNeed = 6}}) do
    local p = fresh()
    p.surfaces.ASPHALT = {lat = {G.newBin(), {0.5, 0.57, 0.6, 3, 0, 1}, G.newBin(), G.newBin(), G.newBin()},
      accel = {G.newBin(), {0.4, 0.6, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin()}}
    local snapAcc = PR.copy(p.surfaces.ASPHALT.accel)
    local o = loss(0.06, {mu = 1.5, aPath = 0.2 * 1.5 * GRAV, power = true})
    for k, v in pairs(extra) do o[k] = v end
    local _, note = G.apply(p, o, {run = G.newProbeRun(), t = 10})
    T.eq(note, "path_low", extra.why)
    T.deepEq(p.surfaces.ASPHALT.accel, snapAcc, extra.why .. ": the accel bin unchanged")
    local lat = binOf(p, "ASPHALT", "lat", 2)
    T.eq(lat[G.EST], 0.57, extra.why .. ": lat est unchanged")
    T.near(lat[G.C], 0.6, 1e-9, extra.why .. ": lat c unchanged")
  end
end)

T.test("grip: an own line loss with a small a0 and aNeed on a low aPath is path_low (before line_low), nothing changed", function()
  local p = fresh()
  p.surfaces.ASPHALT = {lat = {G.newBin(), {0.5, 0.57, 0.6, 3, 0, 1}, G.newBin(), G.newBin(), G.newBin()},
    accel = {G.newBin(), {0.4, 0.6, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin()}}
  local snap = PR.copy(p.surfaces.ASPHALT)
  local run = G.newProbeRun()
  local ch, note = G.apply(p, loss(0.5, {why = "line", aNeed = 0.6, mu = 1.5, aPath = 0.2 * 1.5 * GRAV}),
    {run = run, t = 10})
  T.eq(note, "path_low", "the path rule first")
  T.eq(#ch, 0, "no changes")
  T.deepEq(p.surfaces.ASPHALT, snap, "the bins unchanged (est, ok, c, counts)")
  T.eq(run.lossT["ASPHALT|lat|2"], nil, "no search pause")
  T.eq(run.step["ASPHALT|lat|2"], nil, "no step halving")
  -- the same loss without aPath: line_low as before
  local _, before = G.apply(p, loss(0.5, {why = "line", aNeed = 0.6, mu = 1.5}))
  T.eq(before, "line_low", "no aPath: line_low")
end)

-- 0.4.3 M: the style's grip prior (fearless/style gripShare) and the ABS
-- loss at a light braking --------------------------------------------------------------

local PRIOR = env.require("fearless/style").fearless.gripShare

T.test("grip: the style's gripShare is the planned share of an unconfirmed bin (lat to 20 m/s, braking)", function()
  T.eq(PRIOR, 0.6, "fearless gripShare")
  local p = fresh()
  for _, v in ipairs({0, 7.5, 15, 19.9, 20}) do
    local lim = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR)
    T.near(lim.fp * lim.k, 0.6, 1e-12, "lateral up to 20 m/s at " .. v)
    T.eq(lim.f, 0.7, "f stays the learned share")
  end
  for _, v in ipairs({30, 40, 65, 95}) do
    local lim, old = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR), G.limit(p, "ASPHALT", "lat", v, 1)
    T.eq(lim.fp, lim.f, "lateral from 30 m/s: as before at " .. v)
    T.eq(lim.fp * lim.k, old.f * old.k, "bit for bit at " .. v)
  end
  for _, v in ipairs({5, 25, 40, 65, 95}) do
    local lim = G.limit(p, "ASPHALT", "brake", v, 1, PRIOR, true)
    T.near(lim.fp * lim.k, 0.6, 1e-12, "braking into a bend at every speed: " .. v)
    -- the other brakings (stops, window ends, checks) stay today's (0.4.3 5b)
    local plain, old = G.limit(p, "ASPHALT", "brake", v, 1, PRIOR), G.limit(p, "ASPHALT", "brake", v, 1)
    T.eq(plain.fp, plain.f, "braking without brakePrior: no prior at " .. v)
    T.eq(plain.fp * plain.k, old.f * old.k, "bit for bit at " .. v)
    local acc = G.limit(p, "ASPHALT", "accel", v, 1, PRIOR)
    T.eq(acc.fp, acc.f, "accelerating: never")
  end
  -- the expected effect: a tight bend x sqrt(0.6 / 0.399), a braking zone x 0.399 / 0.6
  io.write(string.format("grip prior: bend speed x%.3f, braking distance x%.3f\n",
    math.sqrt(0.6 / (G.F_BASE * G.K0)), G.F_BASE * G.K0 / 0.6))
  -- the menu cap under F_BASE scales the prior as it scales today's share
  local capped = G.limit(p, "ASPHALT", "lat", 10, 0.5, PRIOR)
  T.near(capped.fp * capped.k, 0.6 * 0.5 / 0.7, 1e-12, "cap 0.5")
  -- mixed contact: the lowest planned share (a loose wheel takes no prior, 0.4.3 5b)
  local mix = G.minLimit(p, {"ASPHALT", "GRAVEL"}, "lat", 10, 1, PRIOR)
  T.eq(mix.fp, mix.f, "asphalt + gravel: no prior")
  T.eq(mix.surf, "GRAVEL", "the gravel bin")
end)

T.test("grip: no prior on a loose surface; asphalt and an unknown surface keep it (0.4.3 5b)", function()
  local p = fresh()
  T.eq(G.priorOn("ASPHALT"), true, "asphalt")
  T.eq(G.priorOn("COBBLESTONE"), true, "an asphalt-class surface")
  T.eq(G.priorOn(nil), true, "unknown (nil)")
  T.eq(G.priorOn("SOMETHING_NEW"), true, "unknown name")
  for _, surf in ipairs({"DIRT", "GRAVEL", "SAND", "GRASS", "MUD", "SNOW", "ICE"}) do
    T.eq(G.priorOn(surf), false, surf)
    for _, case in ipairs({{"lat", 5}, {"lat", 15}, {"lat", 25}, {"lat", 35}, {"brake", 10, true},
      {"brake", 40, true}, {"brake", 20}, {"accel", 10}}) do
      local dir, v, bp = case[1], case[2], case[3]
      local a, b = G.limit(p, surf, dir, v, 1, PRIOR, bp), G.limit(p, surf, dir, v, 1)
      T.eq(a.fp, b.fp, surf .. " " .. dir .. " " .. v .. ": fp bit for bit")
      T.eq(a.f, b.f, surf .. " " .. dir .. " " .. v .. ": f")
      T.eq(a.k, b.k, surf .. " " .. dir .. " " .. v .. ": k")
      T.eq(a.c, b.c, surf .. " " .. dir .. " " .. v .. ": c")
    end
  end
  for _, surf in ipairs({"ASPHALT", false}) do
    local name = surf or nil
    T.near(G.limit(p, name, "lat", 10, 1, PRIOR).fp * G.K0, 0.6, 1e-12, tostring(name) .. ": lateral prior")
    T.near(G.limit(p, name, "brake", 40, 1, PRIOR, true).fp * G.K0, 0.6, 1e-12, tostring(name) .. ": braking prior")
  end
  -- mixed: one loose wheel takes the bin without the prior; all asphalt keeps it
  local mix = G.minLimit(p, {ASPHALT = true, DIRT = true}, "lat", 10, 1, PRIOR)
  local dirt = G.limit(p, "DIRT", "lat", 10, 1)
  T.eq(mix.fp * mix.k, dirt.fp * dirt.k, "asphalt + dirt: the dirt bin, no prior")
  local hard = G.minLimit(p, {"ASPHALT", "ASPHALT"}, "lat", 10, 1, PRIOR)
  T.near(hard.fp * hard.k, 0.6, 1e-12, "asphalt only: the prior")
  -- a line loss under gripShare on gravel is grip evidence (the plan took no prior there)
  local mu, a = 0.9, 0.5 * 0.9 * GRAV
  local ch, note = G.apply(fresh(), loss(a, {why = "line", surf = "GRAVEL", mu = mu, v = 15, aNeed = a}),
    {prior = PRIOR})
  T.eq(note == "line_low", false, "gravel: not line_low")
  T.eq(#ch > 0, true, "gravel: the bin changes")
  local _, noteA = G.apply(fresh(), loss(a, {why = "line", mu = mu, v = 15, aNeed = a}), {prior = PRIOR})
  T.eq(noteA, "line_low", "asphalt: line_low")
end)

-- (0.4.8 N3 fix) The racing share per surface before the minimum: with dirt and asphalt in contact the
-- ordinary minimum is dirt's 0.399 mu g, and its racing uplift (0.8) must not lift the plan above the asphalt
-- that still limits (0.4.8 N5: the asphalt's racing limit, RACE_PAVED 0.7).
T.test("grip: race minLimit - mixed dirt + asphalt: the racing limit <= the asphalt limit", function()
  local p = fresh()
  for _, case in ipairs({{"lat", 10}, {"lat", 35}, {"brake", 20}, {"brake", 40, true}, {"accel", 10}}) do
    local dir, v, bp = case[1], case[2], case[3]
    local tag = dir .. " " .. v .. (bp and " bp" or "")
    local asph = G.limit(p, "ASPHALT", dir, v, 1, PRIOR, bp)
    asph.surf = "ASPHALT"
    local asphRace = G.raceFp(asph, 1) * asph.k
    local dirt = G.limit(p, "DIRT_DUSTY", dir, v, 1, PRIOR, bp)
    dirt.surf = "DIRT_DUSTY"
    local m0 = G.minLimit(p, {ASPHALT = true, DIRT_DUSTY = true}, dir, v, 1, PRIOR, bp)
    local m1 = G.minLimit(p, {ASPHALT = true, DIRT_DUSTY = true}, dir, v, 1, PRIOR, bp, true)
    T.eq(m0.fp * m0.k <= asph.fp * asph.k, true, tag .. ": the ordinary minimum")
    T.eq(m1.fp * m1.k <= asphRace + 1e-12, true, tag .. ": race <= asphalt's racing limit "
      .. m1.fp * m1.k .. " vs " .. asphRace)
    if dir == "accel" then
      -- (N5) no racing share accelerating: the ordinary minimum
      T.near(m1.fp * m1.k, m0.fp * m0.k, 1e-12, tag .. ": accelerating, the ordinary minimum")
    else
      T.eq(m1.fp * m1.k < G.raceFp(dirt, 1) * dirt.k, true, tag .. ": not dirt's racing uplift")
    end
    T.eq(m1.fp * m1.k >= m0.fp * m0.k, true, tag .. ": never below the ordinary minimum")
  end
  -- dirt alone: the racing share as before (G.raceFp), lim.fp0 the ordinary share
  local d = G.minLimit(p, {"DIRT_DUSTY"}, "lat", 10, 1, PRIOR, nil, true)
  local d0 = G.limit(p, "DIRT_DUSTY", "lat", 10, 1, PRIOR)
  d0.surf = "DIRT_DUSTY"
  T.near(d.fp, G.raceFp(d0, 1), 1e-12, "dirt alone: raceFp")
  T.eq(d.fp0, d0.fp, "fp0 the ordinary share")
  T.eq(d.surf, "DIRT_DUSTY", "surf")
  -- without race bit for bit as before
  local a, b = G.minLimit(p, {"ASPHALT", "DIRT_DUSTY"}, "lat", 10, 1, PRIOR),
    G.minLimit(p, {"ASPHALT", "DIRT_DUSTY"}, "lat", 10, 1, PRIOR, nil, false)
  T.eq(a.fp, b.fp, "race false: the ordinary share")
  T.eq(a.fp0, nil, "no fp0 without race")
end)

-- (0.4.8 N5) The racing pass's share on a paved surface: RACE_PAVED * min(1, k / K0) under the menu cap as a
-- floor (the customer's clean asphalt passes of drive 3: braking p50-p75 0.65-0.71 mu g), so gravel never plans
-- faster than asphalt in absolute terms for the game's mu values (asphalt 1.11-1.35, gravel 0.66-0.71).
T.test("grip: raceFp on asphalt - the RACE_PAVED floor, a learned loss cuts it, gravel never out-plans asphalt", function()
  local p = fresh()
  T.eq(G.RACE_PAVED, 0.7, "RACE_PAVED")
  for _, case in ipairs({{"lat", 10}, {"lat", 35}, {"brake", 20}, {"brake", 40, true}, {"accel", 10}}) do
    local dir, v, bp = case[1], case[2], case[3]
    local tag = dir .. " " .. v .. (bp and " bp" or "")
    for _, surf in ipairs({"ASPHALT", "COBBLESTONE"}) do
      local lim = G.limit(p, surf, dir, v, 1, PRIOR, bp)
      lim.surf = surf
      local fk = G.raceFp(lim, 1) * lim.k
      if dir == "accel" then
        T.eq(G.raceFp(lim, 1), lim.fp, tag .. " " .. surf .. ": the acceleration keeps the ordinary share")
      else
        T.eq(fk >= G.RACE_PAVED * math.min(1, lim.k / G.K0) - 1e-12, true, tag .. " " .. surf .. ": the floor " .. fk)
      end
      T.eq(fk >= lim.fp * lim.k, true, tag .. " " .. surf .. ": never below the ordinary share")
    end
    -- an unknown surface (no contact yet, an unlisted material) keeps the ordinary share
    for _, name in ipairs({false, "RUBBER"}) do
      local u = G.limit(p, name or nil, dir, v, 1, PRIOR, bp)
      u.surf = name or nil
      T.eq(G.raceFp(u, 1), u.fp, tag .. ": unknown " .. tostring(name) .. " keeps the ordinary share")
    end
    -- the absolute order: asphalt's racing limit over gravel's for the game's friction values
    local a = G.limit(p, "ASPHALT", dir, v, 1, PRIOR, bp)
    a.surf = "ASPHALT"
    local g = G.limit(p, "GRAVEL", dir, v, 1, PRIOR, bp)
    g.surf = "GRAVEL"
    for _, mu in ipairs({{1.11, 0.71}, {1.30, 0.66}, {1.0, 0.55}}) do
      T.eq(G.raceFp(a, 1) * a.k * mu[1] >= G.raceFp(g, 1) * g.k * mu[2], true,
        tag .. ": asphalt " .. mu[1] .. " over gravel " .. mu[2])
    end
  end
  -- the menu cap scales it, a learned loss (k under K0) cuts it
  local lim = G.limit(p, "ASPHALT", "lat", 35, 0.5, PRIOR)
  lim.surf = "ASPHALT"
  T.near(G.raceFp(lim, 0.5) * lim.k, G.RACE_PAVED * 0.5, 1e-12, "cap 0.5")
  local low = {k = G.K0 / 2, c = 0, f = G.F_BASE, fp = G.F_BASE, surf = "ASPHALT"}
  T.near(G.raceFp(low, 1) * low.k, G.RACE_PAVED / 2, 1e-12, "k = K0 / 2: half the floor")
end)

T.test("grip: the lateral prior blends linearly from 20 to 30 m/s (no step in speed)", function()
  local p = fresh()
  T.eq(G.PRIOR_LAT_V1, 20, "V1")
  T.eq(G.PRIOR_LAT_V2, 30, "V2")
  local base = G.F_BASE * G.K0
  for _, case in ipairs({{20, 1}, {22.5, 0.75}, {25, 0.5}, {27.5, 0.25}, {29.99, 0.001}, {30, 0}, {31, 0}, {45, 0}}) do
    local v, w = case[1], case[2]
    local lim = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR)
    T.near(G.priorWeight("lat", v), w, 1e-9, "weight at " .. v)
    T.near(lim.fp * lim.k, base + w * (0.6 - base), 1e-9, "planned share at " .. v)
    T.eq(lim.f, 0.7, "f stays the learned share at " .. v)
  end
  T.eq(G.priorWeight("brake", 50, true), 1, "braking into a bend: full")
  T.eq(G.priorWeight("brake", 50), 0, "other braking: none")
  T.eq(G.priorWeight("accel", 10), 0, "accelerating: none")
  -- continuous and non-increasing over a fine speed sweep
  local prev
  for i = 0, 400 do
    local v = 15 + i * 0.05
    local lim = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR)
    local sh = lim.fp * lim.k
    if prev then
      T.ok(sh <= prev + 1e-12, "non-increasing at " .. v)
      T.ok(prev - sh <= (0.6 - base) * 0.05 / 10 + 1e-9, "no step at " .. v)
    end
    prev = sh
  end
end)

T.test("grip: gripShare nil gives today's numbers", function()
  local p = fresh()
  G.apply(p, steady(0.62 * 1.3 * GRAV, {mu = 1.3}))
  G.apply(p, loss(0.3 * GRAV, {dir = "brake", why = "abs", bin = 3, mu = 1}))
  for _, dir in ipairs(G.DIRS) do
    for _, v in ipairs({0, 10, 22.5, 29, 31, 40, 70, 100}) do
      local a, b = G.limit(p, "ASPHALT", dir, v, 1, nil), G.limit(p, "ASPHALT", dir, v, 1)
      T.eq(a.fp, a.f, dir .. " " .. v .. ": fp = f")
      T.eq(a.f, b.f)
      T.eq(a.k, b.k)
      local m = G.minLimit(p, {"ASPHALT", "DIRT"}, dir, v, 0.9)
      T.eq(m.fp, m.f, "minLimit " .. dir .. " " .. v)
    end
  end
end)

T.test("grip: a real slide still cuts a bin under gripShare, a confirmed bin drives by its own f * k", function()
  local p = fresh()
  local out = G.apply(p, loss(0.5 * GRAV, {mu = 1}))
  T.ok(#out > 0, "the slide cut the bin")
  local est = p.surfaces.ASPHALT.lat[2][G.EST]
  T.ok(est < G.K0, "est under K0: " .. est)
  local lim = G.limit(p, "ASPHALT", "lat", 17.5, 1, PRIOR)
  T.near(lim.fp * lim.k, 0.6 * lim.k / G.K0, 1e-12, "the prior scaled by k / K0")
  T.ok(lim.k < G.K0 - 0.02, "the cut bin's k at 17.5 m/s: " .. lim.k)
  T.ok(lim.fp * lim.k < 0.6 - 0.05, "below gripShare: " .. lim.fp * lim.k)
  -- a fully confirmed bin (c = 1): its measured f * k, no prior
  local q = fresh()
  for _ = 1, 10 do G.apply(q, steady(0.5 * GRAV, {mu = 1})) end
  local b = q.surfaces.ASPHALT.lat[2]
  T.near(b[G.C], 1, 1e-9, "c = 1")
  local cl = G.limit(q, "ASPHALT", "lat", 22.5, 1, PRIOR) -- the bin centre (c = 1 there)
  T.eq(cl.fp, cl.f, "confirmed: f")
  -- confirmations raise it as today: c 0.5 with est 0.62 -> f * k 0.527 < 0.6 keeps the prior's 0.6
  local r = fresh()
  for _ = 1, 5 do G.apply(r, steady(0.62 * GRAV, {mu = 1})) end
  local rl = G.limit(r, "ASPHALT", "lat", 17.5, 1, PRIOR)
  T.near(rl.fp * rl.k, 0.6, 1e-12, "half confirmed: still at least the prior")
end)

T.test("grip: a line loss under the style's gripShare (lat, under 30 m/s) is line_low; faster or without it, it counts", function()
  local mu = 1.32
  local a = 0.5 * mu * GRAV -- between LINE_MIN_K (0.399) and gripShare (0.6)
  local function lineLoss(v) return loss(a, {why = "line", mu = mu, v = v, aNeed = a}) end
  -- under PRIOR_LAT_V with the prior: the plan asked under its own share, the steering's lag
  local p = fresh()
  local snap = PR.copy(p)
  local ch, note = G.apply(p, lineLoss(20), {prior = PRIOR})
  T.eq(note, "line_low", "under the prior at 20 m/s")
  T.eq(#ch, 0, "no changes")
  T.deepEq(p, snap, "the profile untouched")
  -- without the prior (a calmer style, the game AI): LINE_MIN_K as before, so it counts
  local ch2, note2 = G.apply(fresh(), lineLoss(20))
  T.eq(note2 == "line_low", false, "no prior: counts")
  T.eq(#ch2 > 0, true, "no prior: the bin changes")
  -- at or over PRIOR_LAT_V the lateral prior does not apply: counts
  local ch3, note3 = G.apply(fresh(), lineLoss(G.PRIOR_LAT_V), {prior = PRIOR})
  T.eq(note3 == "line_low", false, "at 30 m/s: counts")
  T.eq(#ch3 > 0, true, "at 30 m/s: the bin changes")
  -- over the prior's share (0.65 mu g) it is grip evidence even under 30 m/s
  local hi = 0.65 * mu * GRAV
  -- (a0 over the bin's est leaves est as it is: only the note tells it was not skipped)
  local _, note4 = G.apply(fresh(), loss(hi, {why = "line", mu = mu, v = 20, aNeed = hi}), {prior = PRIOR})
  T.eq(note4 == "line_low", false, "over gripShare: not line_low")
  -- a slide sign is evidence whatever the share
  local ch5 = G.apply(fresh(), loss(a, {why = "beta", mu = mu, v = 20, aNeed = a}), {prior = PRIOR})
  T.eq(#ch5 > 0, true, "a slide loss under the prior still cuts")
end)

T.test("grip: an ABS loss at a light braking is skipped (abs_low), from 0.8 of the plan's braking it counts", function()
  local function absLoss(a0, aPlan)
    return loss(a0, {dir = "brake", why = "abs", bin = 3, mu = 1, aPlan = aPlan})
  end
  local p = fresh()
  local out, note = G.apply(p, absLoss(0.3 * GRAV, 0.6 * GRAV))
  T.eq(#out, 0, "nothing changes")
  T.eq(note, "abs_low", "skipped")
  T.eq(p.surfaces.ASPHALT, nil, "no bin created")
  out, note = G.apply(p, absLoss(0.79 * 0.6 * GRAV, 0.6 * GRAV))
  T.eq(note, "abs_low", "just under 0.8 of the plan")
  out, note = G.apply(p, absLoss(0.8 * 0.6 * GRAV, 0.6 * GRAV))
  T.ok(#out > 0 and note == nil, "at 0.8 of the plan: a loss")
  T.ok(p.surfaces.ASPHALT.brake[3][G.EST] < G.K0, "the braking bin cut")
  -- without aPlan (the game AI, older callers) it counts as before
  local q = fresh()
  out, note = G.apply(q, absLoss(0.3 * GRAV, nil))
  T.ok(#out > 0 and note == nil, "no aPlan: a loss")
  -- the game log's case (26.11.): 0.96-4.23 m/s^2 on mu 1.32 with the plan's 0.6 * mu * g
  local r = fresh()
  for _, a0 in ipairs({0.96, 2.5, 4.23}) do
    local _, n = G.apply(r, loss(a0, {dir = "brake", why = "abs", bin = 4, mu = 1.32, aPlan = 0.6 * 1.32 * GRAV}))
    T.eq(n, "abs_low", "skipped at " .. a0)
  end
  -- not the ABS why: a beta braking loss still counts at a light braking ratio
  local s = fresh()
  out = G.apply(s, loss(0.3 * GRAV, {dir = "brake", why = "beta", bin = 3, mu = 1, aPlan = 0.6 * GRAV}))
  T.ok(#out > 0, "a beta braking loss counts")
end)

-- 0.4.3 5b (Codex review 4): line_low only where the plan really used the prior
local function lateralBins(k, cOf)
  local p = fresh()
  local bins = {}
  for i = 1, G.NBINS do bins[i] = {k, k, cOf(i), 5, 0, 0} end
  p.surfaces.ASPHALT = {lat = bins}
  return p
end

T.test("grip: a line loss in a confirmed bin is grip evidence under gripShare; line_low only where the prior lifted the plan", function()
  -- Codex's repro: every lateral bin k 0.5, c 1 -> the plan's 4.905 m/s^2 at 22.5 m/s
  local p = lateralBins(0.5, function() return 1 end)
  local lim = G.limit(p, "ASPHALT", "lat", 22.5, 1, PRIOR)
  T.eq(lim.fp, lim.f, "confirmed: no prior")
  T.near(lim.fp * lim.k * GRAV, 4.905, 1e-9, "the plan's limit")
  local function lineLoss(a0, aNeed, v) return loss(a0, {why = "line", mu = 1, v = v or 22.5, aNeed = aNeed}) end
  local o = lineLoss(4.8, 5.2)
  o.aPath = 5.2 -- Codex's aNeed = aPath (over LINE_MIN_K: the path rule does not act)
  local ch, note = G.apply(p, o, {prior = PRIOR, cap = 1})
  T.eq(note, nil, "not line_low")
  T.ok(#ch > 0, "the bin changes")
  local b = binOf(p, "ASPHALT", "lat", 2)
  T.near(b[G.EST], 0.475, 1e-3, "est 0.500 -> 0.475 (as without the prior)")
  T.near(b[G.C], 0.7, 1e-9, "c 1 -> 0.7")
  local q = lateralBins(0.5, function() return 1 end)
  G.apply(q, o)
  T.deepEq(p, q, "the same as without the prior")
  -- an unconfirmed bin at the same speed: the plan took the prior (0.4 + 0.75 * 0.2 = 0.55): line_low
  local u = fresh()
  local _, nu = G.apply(u, lineLoss(0.5 * GRAV, 0.5 * GRAV), {prior = PRIOR})
  T.eq(nu, "line_low", "unconfirmed: line_low under the planned 0.55")
  local _, nu2 = G.apply(fresh(), lineLoss(0.56 * GRAV, 0.56 * GRAV), {prior = PRIOR})
  T.eq(nu2 == "line_low", false, "unconfirmed: over the planned 0.55 counts")
  -- the menu cap the plan drove by: cap 0.5 plans 0.6 * 0.5 / 0.7 = 0.429 at 15 m/s
  local _, nc = G.apply(fresh(), lineLoss(0.42 * GRAV, 0.42 * GRAV, 15), {prior = PRIOR, cap = 0.5})
  T.eq(nc, "line_low", "cap 0.5: under its planned share")
  local _, nc2 = G.apply(fresh(), lineLoss(0.45 * GRAV, 0.45 * GRAV, 15), {prior = PRIOR, cap = 0.5})
  T.eq(nc2 == "line_low", false, "cap 0.5: over its planned share counts")
  local _, nc3 = G.apply(fresh(), lineLoss(0.45 * GRAV, 0.45 * GRAV, 15), {prior = PRIOR})
  T.eq(nc3, "line_low", "no cap (CAP_MAX): under 0.6")
  -- a learned k below: the prior's 0.6 * 0.3 / 0.57 = 0.316 under LINE_MIN_K: today's floor
  local lo = lateralBins(0.3, function() return 0 end)
  local _, nl = G.apply(lo, lineLoss(0.35 * GRAV, 0.35 * GRAV, 15), {prior = PRIOR})
  T.eq(nl, "line_low", "under LINE_MIN_K: line_low as before")
  local lo2 = lateralBins(0.3, function() return 0 end)
  local _, nl2 = G.apply(lo2, lineLoss(0.41 * GRAV, 0.41 * GRAV, 15), {prior = PRIOR})
  T.eq(nl2 == "line_low", false, "over LINE_MIN_K: counts as before")
  -- from PRIOR_LAT_V2 up: today's LINE_MIN_K
  local _, nv = G.apply(fresh(), lineLoss(0.45 * GRAV, 0.45 * GRAV, 31), {prior = PRIOR})
  T.eq(nv == "line_low", false, "31 m/s: counts")
end)

-- 0.4.3 5b (Codex review 6): the prior fades out over the last 0.1 of c (no step at c -> 1)
local function vLimitOf(p, kc)
  local function a(v) local l = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR) return l.fp * l.k * GRAV end
  local v = 0
  while v < 60 and (v + 0.01) ^ 2 * kc <= a(v + 0.01) do v = v + 0.01 end
  local lo, hi = v, v + 0.01
  for _ = 1, 60 do
    local m = (lo + hi) / 2
    if m * m * kc <= a(m) then lo = m else hi = m end
  end
  return lo
end

T.test("grip: the prior fades out continuously as c reaches 1 (a partly confirmed profile, no step)", function()
  T.eq(G.PRIOR_C_FADE, 0.1, "fade span")
  -- Codex's repro: k 0.3, bins 1-2 c 1, the others c 0.9
  local p = lateralBins(0.3, function(i) return i <= 2 and 1 or 0.9 end)
  local at = G.limit(p, "ASPHALT", "lat", 22.5, 1, PRIOR)
  T.eq(at.fp, at.f, "c = 1 at the bin centre: no prior")
  local prev
  local maxStep = 0
  for i = 0, 2000 do
    local v = 20 + i * 0.0025
    local l = G.limit(p, "ASPHALT", "lat", v, 1, PRIOR)
    local a = l.fp * l.k * GRAV
    if prev then maxStep = math.max(maxStep, math.abs(a - prev)) end
    prev = a
  end
  io.write(string.format("grip prior c fade: lateral %.4f at 22.5, %.4f at 22.5025, max step %.6f m/s^2\n",
    G.limit(p, "ASPHALT", "lat", 22.5, 1, PRIOR).fp * 0.3 * GRAV,
    G.limit(p, "ASPHALT", "lat", 22.5025, 1, PRIOR).fp * 0.3 * GRAV, maxStep))
  T.ok(maxStep < 0.002, "no step in the lateral limit over 20-25 m/s: " .. maxStep)
  -- the k sweep through Codex's 0.0058133 -> 0.0058134: vLimit continuous and non-increasing
  local vPrev, kPrev
  local vs = {}
  for i = -20, 20 do
    local kc = 0.0058133 + i * 0.000002
    local v = vLimitOf(p, kc)
    vs[#vs + 1] = v
    if vPrev then
      T.ok(v <= vPrev + 1e-6, "non-increasing at k " .. kc)
      T.ok(vPrev - v < 0.02, string.format("no step at k %.7f: %.4f -> %.4f", kc, vPrev, v))
    end
    vPrev, kPrev = v, kc
  end
  io.write(string.format("grip prior c fade: vLimit %.3f at k 0.0058133, %.3f at k 0.0058134\n",
    vLimitOf(p, 0.0058133), vLimitOf(p, 0.0058134)))
  -- c 0.9 and below keep the full prior; c 0.95 half of it
  local half = lateralBins(0.3, function() return 0.95 end)
  local full = lateralBins(0.3, function() return 0.9 end)
  local lh, lf = G.limit(half, "ASPHALT", "lat", 10, 1, PRIOR), G.limit(full, "ASPHALT", "lat", 10, 1, PRIOR)
  local f95 = G.F_BASE + G.F_CONF * 0.95
  T.near(lh.fp * lh.k, f95 * 0.3 + 0.5 * (0.6 * 0.3 / G.K0 - f95 * 0.3), 1e-12, "c 0.95: half the prior")
  T.near(lf.fp * lf.k, 0.6 * 0.3 / G.K0, 1e-12, "c 0.9: the full prior")
end)

-- 0.4.7 item 1: the menu's confirmed limits per surface ------------------------------------

T.test("grip: a bin's confirmations are floor(c / C_STEP): two slide credits one, a loss takes them back", function()
  T.eq(G.confirmed({0.3, 0.4, 0.3, 4, 0, 1}), 3, "c 0.3 -> 3")
  T.eq(G.confirmed({0.3, 0.4, 0.29, 4, 0, 1}), 2, "c 0.29 -> 2 (floor)")
  T.eq(G.confirmed({0.3, 0.4, 0.05, 1, 0, 0}), 0, "one slide credit: none yet")
  T.eq(G.confirmed({0.3, 0.4, 0.1, 1, 0, 0}), 1, "two slide credits (0.1): one")
  T.eq(G.confirmed({0.3, 0.4, 0, 4, 0, 1}), 0, "c 0 -> 0")
  T.eq(G.confirmed(G.newBin()), 0, "no data")
  -- 12 steadies at the limit: c 1 -> 10 confirmations; losses cut c and the count with it
  local q = fresh()
  for _ = 1, 12 do G.apply(q, steady(6)) end
  T.eq(G.confirmed(binOf(q, "ASPHALT", "lat", 2)), 10, "c 1: 10")
  for _ = 1, 4 do G.apply(q, loss(3)) end
  local b = binOf(q, "ASPHALT", "lat", 2)
  T.eq(G.confirmed(b), math.floor(b[G.C] / G.C_STEP + 1e-9), "after the losses: what c holds")
  T.ok(G.confirmed(b) < 10, "fewer after the losses: " .. G.confirmed(b))
  -- the bin keeps its 6 fields (no 7th: the 8 kB literal, older mods)
  T.eq(#b, G.BIN_LEN, "6 fields")
end)

T.test("grip: the menu text names the confirmed limits per surface, 'not yet confirmed' without any", function()
  T.eq(G.summaryText(fresh()), "no grip learned yet", "nothing learned")
  local function binsWith(i, b)
    local bins = {}
    for j = 1, G.NBINS do bins[j] = G.newBin() end
    bins[i] = b
    return bins
  end
  -- none confirmed: data but every c 0 (the customer's first gravel profile)
  local none = fresh()
  none.surfaces.DIRT_DUSTY = {brake = binsWith(2, {0.3, 0.365, 0, 7, 0, 2}), accel = binsWith(1, {0.37, 0.37, 0, 1, 0, 2})}
  T.eq(G.summaryText(none), "1 surface learned: DIRT_DUSTY not yet confirmed", "no 0%")
  -- old bins: round(c / C_STEP); new bins: the counter; the most confirmed first
  local p = fresh()
  p.surfaces.DIRT_DUSTY = {lat = binsWith(1, {0.374, 0.57, 0.1, 1, 0, 0})}
  p.surfaces.ASPHALT = {lat = binsWith(2, {0.8, 0.9, 0.4, 20, 0, 3})}
  p.surfaces.GRAVEL = {lat = binsWith(2, {0.2, 0.57, 0, 1, 0, 0})}
  T.eq(G.summaryText(p), "3 surfaces learned: ASPHALT 4 confirmed limits, DIRT_DUSTY 1 confirmed limit, "
    .. "GRAVEL not yet confirmed (best confidence 40%)", "per surface")
  -- many surfaces: four named, the rest counted
  for _, s in ipairs({"SAND", "SNOW", "MUD"}) do p.surfaces[s] = {lat = binsWith(1, {0.2, 0.57, 0, 1, 0, 0})} end
  T.ok(G.summaryText(p):find(", +2 more (best confidence 40%)", 1, true), G.summaryText(p))
  T.eq(PR.surfaceText(none), G.summaryText(none), "profile.surfaceText")
end)

-- 0.4.7 item 4: the slide credit ----------------------------------------------------------

local function credit(extra)
  local o = {kind = "slide_credit", ctl = "ok", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own", mu = 0.65,
    v = 10.5, dur = 3.2, beta_max = 10, line_max = 0.3, v_loss = 0.01, lim_share = 0.9, cs_max = 0.4, tcs_min = 0.6,
    aPath = 2.6, bend = 1}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- The customer's gravel profile (29.11.): lat1 c 0.1, braking and accelerating bins.
local function gravelProfile(c)
  local p = fresh()
  local function bins(list)
    local out = {}
    for i = 1, G.NBINS do out[i] = list[i] or G.newBin() end
    return out
  end
  p.surfaces.DIRT_DUSTY = {lat = bins({{0.374, 0.57, c or 0.1, 1, 0, 0}, {0.285, 0.57, 0, 1, 0, 0}}),
    brake = bins({{0.19, 0.57, 0, 3, 0, 1}, {0.31, 0.365, 0, 2, 0, 2}}),
    accel = bins({{0.373, 0.365, 0, 1, 0, 2}})}
  p.surfaces.DIRT_DUSTY.accel[1][1] = 0.365 -- ok <= est
  return p
end

local function copyOf(t) return json.decode(json.encode(t)) end

T.test("grip: a controlled loose slide at the curve limit adds C_SLIDE to the lateral bin's c only, once per bend",
  function()
  G.resetQuiet()
  local p, run = gravelProfile(), G.newProbeRun()
  local brake, accel = copyOf(p.surfaces.DIRT_DUSTY.brake), copyOf(p.surfaces.DIRT_DUSTY.accel)
  local ch, note = G.apply(p, credit(), {run = run, t = 100})
  T.eq(note, nil, "credited")
  T.eq(#ch, 1, "one change: c")
  T.eq(ch[1].q, "c")
  T.eq(ch[1].why, "slide_credit")
  T.near(ch[1].new, 0.15, 1e-9, "c 0.1 -> 0.15")
  local b = binOf(p, "DIRT_DUSTY", "lat", 1)
  T.deepEq({b[G.OK], b[G.EST]}, {0.374, 0.57}, "ok and est unchanged")
  T.eq(G.confirmed(b), 1, "c 0.15: still one confirmation (two credits make one)")
  T.eq(b[G.N_OWN], 1, "no steady counted")
  -- the same bend: none
  ch, note = G.apply(p, credit(), {run = run, t = 103})
  T.eq(#ch, 0)
  T.eq(note, "credit_bend", "one per bend")
  -- the next bend: again, up to CREDIT_C_MAX and never over it
  for i = 2, 12 do G.apply(p, credit({bend = i}), {run = run, t = 100 + i * 10}) end
  T.near(binOf(p, "DIRT_DUSTY", "lat", 1)[G.C], 0.5, 1e-9, "capped at 0.5")
  ch, note = G.apply(p, credit({bend = 13}), {run = run, t = 300})
  T.eq(note, "credit_cap", "c 0.5: none")
  -- a bin at 0.47: to 0.5, not over
  local q = gravelProfile(0.47)
  G.apply(q, credit(), {run = G.newProbeRun(), t = 1})
  T.near(binOf(q, "DIRT_DUSTY", "lat", 1)[G.C], 0.5, 1e-9, "0.47 -> 0.5")
  -- the braking and accelerating bins never change; nothing searches
  T.deepEq(p.surfaces.DIRT_DUSTY.brake, brake, "braking bins unchanged")
  T.deepEq(p.surfaces.DIRT_DUSTY.accel, accel, "accelerating bins unchanged")
  for key, pre in pairs(run.pre) do T.eq(pre, false, key .. ": no search opened") end
  -- an empty lateral bin: no credit (it keeps inheriting the bin below's est; the review's 7)
  local e = fresh()
  local ech, enote = G.apply(e, credit({bin = 2}), {run = G.newProbeRun(), t = 1})
  T.eq(#ech, 0, "no change")
  T.eq(enote, "credit_empty")
  T.eq(e.surfaces.DIRT_DUSTY, nil, "no bin made")
  -- a bin with only losses (no own steady, ok 0): none either
  local lb = gravelProfile()
  lb.surfaces.DIRT_DUSTY.lat[2] = {0, 0.4, 0, 0, 0, 2}
  local _, lnote = G.apply(lb, credit({bin = 2}), {run = G.newProbeRun(), t = 1})
  T.eq(lnote, "credit_empty", "only losses: empty")
end)

T.test("grip: each slide credit gate blocks it (beta, line, cost, countersteer, recent loss, cap, limit, ...)", function()
  local function blocked(extra, why, label, prep, ctx)
    G.resetQuiet()
    local p, run = gravelProfile(), G.newProbeRun()
    if prep then prep(p, run) end
    local before = copyOf(p.surfaces)
    local ch, note = G.apply(p, credit(extra), ctx or {run = run, t = 100})
    T.eq(#ch, 0, label .. ": no change")
    T.eq(note, "credit_" .. why, label)
    T.deepEq(p.surfaces, before, label .. ": the profile unchanged")
  end
  blocked({beta_max = 13}, "beta", "beta 13 deg")
  blocked({line_max = 0.6}, "line", "line 0.6 m")
  blocked({ctl = "cost"}, "cost", "a cost slide")
  blocked({v_loss = 0.06}, "cost", "a deficit over SLIDE_COST")
  blocked({v_loss = false}, "cost", "an unknown deficit (traffic)")
  blocked({cs_max = 0.9}, "countersteer", "countersteer 0.9")
  blocked({tcs_min = 0.2}, "tcs", "traction control saturated")
  blocked({lim_share = 0.7}, "limit", "the plan not at the curve limit")
  blocked({aPath = 2.0}, "path", "the line asked under LINE_MIN_K * mu * g")
  blocked({air = true}, "air", "in the air")
  blocked({surf = "ASPHALT"}, "surface", "asphalt")
  blocked({src = "game_ai"}, "src", "the game AI")
  blocked({}, "cap", "c 0.5", function(p) p.surfaces.DIRT_DUSTY.lat[1][G.C] = 0.5 end)
  blocked({}, "frozen", "frozen", nil, {run = G.newProbeRun(), t = 100, frozen = true})
  blocked({}, "run", "no run state", nil, {t = 100})
  -- the raw values decide (the review's 10): 12.04 deg / 0.504 m / a share of 0.7996 round to the gate
  local raw = {beta_max = 10, line_max = 0.3, v_loss = 0.01, lim_share = 0.9, cs_max = 0.4, tcs_min = 0.6, aPath = 2.6}
  local function gate(k, v)
    local g = {}
    for kk, vv in pairs(raw) do g[kk] = vv end
    g[k] = v
    return g
  end
  blocked({beta_max = 12.0, gate = gate("beta_max", 12.04)}, "beta", "raw beta 12.04 (logged 12.0)")
  blocked({line_max = 0.5, gate = gate("line_max", 0.504)}, "line", "raw line 0.504 (logged 0.5)")
  blocked({lim_share = 0.8, gate = gate("lim_share", 0.7996)}, "limit", "raw share 0.7996 (logged 0.8)")
  blocked({mixed = true}, "mixed", "not all of it on the loose class")
  blocked({hazard = true}, "hazard", "a hazard end")
  -- a lost slide in the same bin within 60 s (a power one: the accelerating bin took it)
  -- (its loss is path_low: the slide's end record, which learn always tells, starts the quiet time)
  blocked({}, "recent", "slide_lost 30 s before", function(p, run)
    G.apply(p, loss(2, {surf = "DIRT_DUSTY", bin = 1, why = "slide_lost", lost = true, mu = 0.65, aPath = 1.8,
      power = true}), {run = run, t = 70})
    G.apply(p, {kind = "slide", ctl = "lost", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own"}, {run = run, t = 70})
  end)
  blocked({}, "recent", "slide_cost 59 s before", function(p, run)
    G.apply(p, loss(2.5, {surf = "DIRT_DUSTY", bin = 1, why = "slide_cost", mu = 0.65}), {run = run, t = 41})
  end)
  -- 61 s after it: credited; a lost slide in another bin does not block
  G.resetQuiet()
  local p, run = gravelProfile(), G.newProbeRun()
  G.apply(p, loss(2, {surf = "DIRT_DUSTY", bin = 1, why = "slide_lost", lost = true, mu = 0.65, aPath = 1.8,
    power = true}), {run = run, t = 39})
  G.apply(p, {kind = "slide", ctl = "lost", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own"}, {run = run, t = 39})
  G.apply(p, loss(2, {surf = "DIRT_DUSTY", bin = 2, why = "slide_lost", lost = true, mu = 0.65, aPath = 1.8,
    power = true}), {run = run, t = 99})
  G.apply(p, {kind = "slide", ctl = "lost", dir = "lat", bin = 2, surf = "DIRT_DUSTY", src = "own"}, {run = run, t = 99})
  local _, note = G.apply(p, credit(), {run = run, t = 100})
  T.eq(note, nil, "61 s after, another bin's lost slide: credited")
  T.near(binOf(p, "DIRT_DUSTY", "lat", 1)[G.C], 0.15, 1e-9)
end)

T.test("grip: the slide credit's quiet time outlives the run and counts from the lost slide's end", function()
  G.resetQuiet()
  local lost = loss(2, {surf = "DIRT_DUSTY", bin = 1, why = "slide_lost", lost = true, mu = 0.65, aPath = 1.8})
  local lostEnd = {kind = "slide", ctl = "lost", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own"}
  -- a loss in one run, a new run 4 s later (its own t from 0): no credit (the review's 4)
  -- (the loss is path_low, aPath 1.8: the slide's end record starts the quiet time)
  local p = gravelProfile()
  G.apply(p, lost, {run = G.newProbeRun(), t = 100, clock = 500})
  G.apply(p, lostEnd, {run = G.newProbeRun(), t = 100, clock = 500})
  local _, note = G.apply(p, credit(), {run = G.newProbeRun(), t = 4, clock = 504})
  T.eq(note, "credit_recent", "the next run, 4 s after")
  _, note = G.apply(p, credit(), {run = G.newProbeRun(), t = 70, clock = 570})
  T.eq(note, nil, "70 s after: credited")
  -- another profile key is another car: not blocked
  G.resetQuiet()
  local other = gravelProfile()
  other.key = "other|car|1"
  G.apply(p, lost, {run = G.newProbeRun(), t = 1, clock = 1})
  G.apply(p, lostEnd, {run = G.newProbeRun(), t = 1, clock = 1})
  _, note = G.apply(other, credit(), {run = G.newProbeRun(), t = 2, clock = 2})
  T.eq(note, nil, "another car's loss does not block")
  -- from the end: told lost at 0.42 s, the episode's log record (its end) at 62.9 s, a candidate at 67.1 s
  G.resetQuiet()
  local q, run = gravelProfile(), G.newProbeRun()
  G.apply(q, lost, {run = run, t = 0.42})
  G.apply(q, {kind = "slide", ctl = "lost", dir = "lat", bin = 1, surf = "DIRT_DUSTY", src = "own"}, {run = run, t = 62.9})
  _, note = G.apply(q, credit(), {run = run, t = 67.1})
  T.eq(note, "credit_recent", "4.2 s after the lost slide's end")
  _, note = G.apply(q, credit(), {run = run, t = 123})
  T.eq(note, nil, "60.1 s after its end: credited")
  -- a counted lateral loss (a line loss) blocks too
  G.resetQuiet()
  local r = gravelProfile()
  G.apply(r, loss(2, {surf = "DIRT_DUSTY", bin = 1, why = "line", mu = 0.65, aPath = 3, aNeed = 3}), {run = G.newProbeRun(), t = 10})
  _, note = G.apply(r, credit(), {run = G.newProbeRun(), t = 30})
  T.eq(note, "credit_recent", "a counted loss 20 s before")
  G.resetQuiet()
end)

T.test("grip: a rejected lateral loss (path_low, line_low) starts no slide credit quiet time; a counted one does", function()
  -- the re-review's case: a path_low observation started the cooldown
  G.resetQuiet()
  local p = gravelProfile()
  local _, n0 = G.apply(p, loss(2, {surf = "DIRT_DUSTY", bin = 1, why = "beta", mu = 0.65, aPath = 1.8}),
    {run = G.newProbeRun(), t = 10, clock = 10})
  T.eq(n0, "path_low", "rejected as path_low")
  local _, note = G.apply(p, credit(), {run = G.newProbeRun(), t = 14, clock = 14})
  T.eq(note, nil, "credited 4 s after a path_low observation")
  G.resetQuiet()
  local q = gravelProfile()
  _, n0 = G.apply(q, loss(0.5, {surf = "DIRT_DUSTY", bin = 1, why = "line", mu = 0.65, aPath = 3, aNeed = 0.5}),
    {run = G.newProbeRun(), t = 10, clock = 10})
  T.eq(n0, "line_low", "rejected as line_low")
  _, note = G.apply(q, credit(), {run = G.newProbeRun(), t = 14, clock = 14})
  T.eq(note, nil, "credited 4 s after a line_low observation")
  -- the same slip angle loss on a line that asked for grip counts: quiet
  G.resetQuiet()
  local r = gravelProfile()
  G.apply(r, loss(2.5, {surf = "DIRT_DUSTY", bin = 1, why = "beta", mu = 0.65, aPath = 3}),
    {run = G.newProbeRun(), t = 10, clock = 10})
  _, note = G.apply(r, credit(), {run = G.newProbeRun(), t = 14, clock = 14})
  T.eq(note, "credit_recent", "a counted loss 4 s before")
  G.resetQuiet()
end)

T.test("grip: the slide credit's line demand gate reads the raw friction", function()
  -- the re-review's case: mu 1.00049 logged 1.000; aPath between LINE_MIN_K * g at the two
  G.resetQuiet()
  local lo, hi = G.LINE_MIN_K * 1.000 * 9.81, G.LINE_MIN_K * 1.00049 * 9.81
  local aPath = (lo + hi) / 2
  local raw = {beta_max = 10, line_max = 0.3, v_loss = 0.01, lim_share = 0.9, cs_max = 0.4, tcs_min = 0.6,
    aPath = aPath, mu = 1.00049}
  local p = gravelProfile()
  local ch, note = G.apply(p, credit({mu = 1.000, aPath = aPath, gate = raw}), {run = G.newProbeRun(), t = 100})
  T.eq(#ch, 0, "no change")
  T.eq(note, "credit_path", "under LINE_MIN_K * raw mu * g")
  raw.mu = 1.0
  _, note = G.apply(p, credit({mu = 1.000, aPath = aPath, gate = raw}), {run = G.newProbeRun(), t = 100})
  T.eq(note, nil, "the same demand at mu 1.0: credited")
  G.resetQuiet()
end)
