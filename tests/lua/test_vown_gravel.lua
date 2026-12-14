-- The own AI on a loose surface with its profile carried over two runs
-- (docs/v0.4.2-slide-plan.md 5.3; 0.4.2 task 9c): the customer's
-- luxsedan (rear-wheel drive, far more drive than the dirt's rear grip; a
-- spinning rear axle loses its side grip, fake_car spinSlide) on a bendy
-- DIRT route, a cold profile in run 1 and run 1's profile in run 2. Its
-- tail steps out under power out of the bends: a controlled slide (fearless/
-- learn's slide episode, ctl "ok") no longer cuts the learned lateral
-- estimate, so run 2 plans the bends as fast as run 1 learned them. The
-- same route on ASPHALT keeps its time.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")

local env = E.newEnv()
local G = env.require("fearless/grip")
local PR = env.require("fearless/profile")
local LN = env.require("fearless/learn")

local abs, max, rad = math.abs, math.max, math.rad
local HW = 3.5

-- Route points every 5 m from (0, 0) heading north (as test_grip_drive).
local function track(segments)
  local pts = {{x = 0, y = 0, z = 0, hw = HW}}
  local x, y, th, total = 0, 0, math.pi / 2, 0
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / 5))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      pts[#pts + 1] = {x = x, y = y, z = 0, hw = HW}
    end
    total = total + len
  end
  return pts, total
end

local function lit(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do out[#out + 1] = "[" .. lit(k) .. "]=" .. lit(x) end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then return string.format("%q", v)
  elseif t == "number" then return string.format("%.17g", v) end
  return tostring(v)
end

local function newGame(car)
  local game = W.gameLikeGE({car = car})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then
      m._t = game.t
      game.vmsgs[#game.vmsgs + 1] = m
    end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

local function find(game, kind, reason)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do
    if m.kind ~= "learn" and m.kind ~= "learn_obs" and m.kind ~= "profile" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.why) .. ")"
    end
  end
  return table.concat(out, " ")
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

local function fresh() return PR.defaults("test|gravel|0", {model = "test", config = "gravel", hash = "0"}) end

-- A bendy loose-road route: right R 50, left R 40 (120 deg), right R 60.
local BENDY = {{len = 60}, {r = 50, deg = 90, right = true}, {len = 40}, {r = 40, deg = 120}, {len = 40},
  {r = 60, deg = 90, right = true}, {len = 80}}

local LUXSEDAN = {drive = "rear", accelMax = 12, powerAccel = 400, spinSlide = true}

-- One run to the goal with the menu cap 1 (the limit search on). Returns the
-- run's time and measurements and its final profile.
local function drive(surface, profile)
  local car = {surfaceAt = function() return surface end}
  for k, v in pairs(LUXSEDAN) do car[k] = v end
  local game = newGame(car)
  local pts, total = track(BENDY)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s, profile = %s})", "r1",
    "own", lit({seq = 1, pts = pts, goalDist = total}), PR.literal(profile)))
  local m = {maxBeta = 0, maxLat = 0, slides = {}, slideObs = {}, losses = {}, estCuts = {}}
  local t0 = game.t
  while not parked(game) and game.t - t0 < 120 do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    local plan = vown(game).plan()
    if plan and plan.mode == "drive" then
      m.maxBeta = max(m.maxBeta, abs(FC.sideslip(game.car)))
      if plan.lat_err then m.maxLat = max(m.maxLat, abs(plan.lat_err)) end
    end
  end
  m.t = game.t - t0
  local back
  for _, msg in ipairs(game.vmsgs) do
    if msg.kind == "profile" then back = msg.profile end
    if msg.kind == "learn_obs" and msg.what == "slide" then
      m.slides[#m.slides + 1] = msg.ctl
      m.slideObs[#m.slideObs + 1] = msg
    end
    if msg.kind == "learn_obs" and msg.what == "loss" and msg.dir == "lat" then m.losses[#m.losses + 1] = msg.why end
    if msg.kind == "learn" and msg.dir == "lat" and msg.q == "est" and msg.new < msg.old then
      m.estCuts[#m.estCuts + 1] = string.format("bin %s %.3f -> %.3f (%s)", tostring(msg.bin), msg.old, msg.new,
        tostring(msg.why))
    end
  end
  return m, back, game
end

-- The lateral est per bin 1..3 on surf (a bin without data: K0).
local function ests(p, surf)
  local out = {}
  for i = 1, 3 do
    local b = p and p.surfaces and p.surfaces[surf] and p.surfaces[surf].lat and p.surfaces[surf].lat[i]
    out[i] = G.hasData(b) and b[G.EST] or G.K0
  end
  return out
end

local function fmt(m)
  return string.format("%.2f s, max beta %.1f deg, max line error %.2f m, slides [%s], losses [%s], est cuts [%s]",
    m.t, math.deg(m.maxBeta), m.maxLat, table.concat(m.slides, ","), table.concat(m.losses, ","),
    table.concat(m.estCuts, "; "))
end

-- HEAD (d165664, before 9c) with this same test: DIRT run 1 44.02 s, run 2
-- 46.32 s (run 2's power slide out of the R 40 bend was a "countersteer" loss:
-- the bin 1 est fell 0.570 -> 0.456 and run 2 slowed); ASPHALT run 1
-- 35.88 s, run 2 35.62 s. On GRAVEL (mu 0.55) the same car's tail barely
-- steps out (beta ~1 deg, no slide episode), so 9c changes nothing there
-- (46.58 s in run 2 before and after): DIRT is the route's loose case.
local HEAD = {dirt = {44.02, 46.32}, asphalt = {35.88, 35.62}}
-- The ASPHALT reference since 0.4.3 5b: the style's grip prior (gripShare 0.6
-- on an unconfirmed asphalt bin) takes the route's bends ~11 % faster, the
-- intended effect (35.88 / 35.62 s before, as HEAD; main 35.92 / 35.57 s).
-- DIRT takes no prior (a loose surface), so its HEAD premise is unchanged.
local ASPHALT_REF = {31.98, 31.90}

T.test("own AI on DIRT, profile carried: no stop, slides keep the est, run 2 >= 3 % faster than before 9c",
  function()
    local p0 = fresh()
    local m1, p1, g1 = drive(FC.DIRT, p0)
    T.ok(find(g1, "parked", "arrived") and find(g1, "stopping") == nil, "run 1 arrives without a stop: " .. trail(g1))
    T.ok(p1, "run 1: the final profile")
    local m2, p2, g2 = drive(FC.DIRT, p1 or p0)
    io.write(string.format("DIRT run 1 %s (HEAD %.2f)\nDIRT run 2 %s (HEAD %.2f)\n", fmt(m1), HEAD.dirt[1], fmt(m2),
      HEAD.dirt[2]))
    T.ok(find(g2, "parked", "arrived") and find(g2, "stopping") == nil, "run 2 arrives without a stop: " .. trail(g2))
    for _, why in ipairs({"off_road", "lost_control"}) do
      T.eq(find(g1, "stopping", why) or find(g2, "stopping", why), nil, "no " .. why)
    end
    T.ok(m1.t <= HEAD.dirt[1] * 1.02, "run 1 (cold) no slower than before 9c: " .. m1.t)
    T.ok(m2.t <= HEAD.dirt[2] * 0.97, "run 2 at least 3 % faster than before 9c: " .. m2.t)
    T.ok(m2.t < m1.t, "run 2 faster than run 1: " .. m1.t .. " -> " .. m2.t)
    -- The fake car does slide: run 2's power slide is a slide episode, told
    -- by its own facts (learn slideEnd): "ok" within SLIDE_COST and under
    -- SLIDE_NEAR_BETA_DEG, else "cost" (a slide_cost loss, not the safety
    -- cut), never "lost". Whether it is "ok" depends on the tail's timing
    -- under power: with the phase-independent feed-forward (0.4.2 play
    -- test) the same slide comes 1 s earlier, lasts 1.8 s with the TCS
    -- cutting and runs 8 % under the plan, an honest "cost" (run 2 43.55 s,
    -- before it 43.42 s with an "ok" one). The controlled slide's own cases
    -- stay covered where they are built to happen: test_learn ("a controlled
    -- cheap slide ... is no loss") and vlearn's slide episode test.
    -- (q160 faded the rear-axle slip angle out of the steering below 6 m/s: the launch from standing is steered
    -- without that noise (max beta 0.4 -> 0.1 deg in run 1), and the R 50 bend's power slide that run 2 used to start 6 s in (v 11.5 m/s, beta 4 deg)
    -- does not start any more (max beta 0.1 deg, same time 43.1 s). A slide is no longer required here: the
    -- slide classification below is checked for every slide that does happen, the controlled slide's own cases
    -- stay in test_learn and vlearn.)
    for _, m in ipairs({m1, m2}) do
      for _, o in ipairs(m.slideObs) do
        local cost = (o.v_loss or 0) > LN.SLIDE_COST or (o.beta_max or 0) >= LN.SLIDE_NEAR_BETA_DEG
        T.eq(o.ctl, cost and "cost" or "ok", string.format("the slide told by its facts (v_loss %s, beta_max %s)",
          tostring(o.v_loss), tostring(o.beta_max)))
      end
      local nCost = 0
      for _, ctl in ipairs(m.slides) do if ctl == "cost" then nCost = nCost + 1 end end
      local nCostLoss = 0
      for _, why in ipairs(m.losses) do
        if why == "slide_cost" then nCostLoss = nCostLoss + 1 end
        T.ok(why ~= "slide_lost" and why ~= "countersteer" and why ~= "beta",
          "no lost slide (front-end 'yaw' / 'line' losses stay as they were): " .. fmt(m))
      end
      T.eq(nCostLoss, nCost, "a slide_cost loss only for a costly slide: " .. fmt(m))
      T.eq(#m.estCuts, 0, "the lateral est is never cut: " .. fmt(m))
      T.ok(m.maxLat < 1.5, "on the line: " .. fmt(m))
    end
    local e0, e2 = ests(p0, "DIRT"), ests(p2, "DIRT")
    for i = 1, 3 do T.ok(e2[i] >= e0[i] - 1e-9, "bin " .. i .. " est kept: " .. e0[i] .. " -> " .. e2[i]) end
  end)

T.test("own AI on ASPHALT, the same route and profile carry: times within 2 % of the 0.4.3 5b reference", function()
  local m1, p1, g1 = drive(FC.ASPHALT, fresh())
  local m2, _, g2 = drive(FC.ASPHALT, p1 or fresh())
  io.write(string.format("ASPHALT run 1 %s (ref %.2f, HEAD %.2f)\nASPHALT run 2 %s (ref %.2f, HEAD %.2f)\n", fmt(m1),
    ASPHALT_REF[1], HEAD.asphalt[1], fmt(m2), ASPHALT_REF[2], HEAD.asphalt[2]))
  for i, g in ipairs({g1, g2}) do
    T.ok(find(g, "parked", "arrived") and find(g, "stopping") == nil, "run " .. i .. " arrives: " .. trail(g))
  end
  T.ok(abs(m1.t / ASPHALT_REF[1] - 1) <= 0.02, "run 1 within 2 %: " .. m1.t)
  T.ok(abs(m2.t / ASPHALT_REF[2] - 1) <= 0.02, "run 2 within 2 %: " .. m2.t)
  T.eq(#m1.losses + #m2.losses, 0, "no lateral loss: " .. fmt(m1) .. " | " .. fmt(m2))
end)
