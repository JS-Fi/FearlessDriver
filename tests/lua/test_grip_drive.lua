-- The learned grip in the own AI's speed planning (docs/v0.3.5-grip-plan.md
-- 3.5, 5; 8 task 3b) on the fake car: convergence without the limit search
-- (the menu cap 0.99) over repeated laps (the game's friction estimate 0.8 and 1.2 of the real
-- one), a too high estimate cut by the losses, no learning on a gentle
-- route, mixed contact and a surface change, a hill, damage, a light wheel
-- in TCS, and the stopping capability (brake fade, brake heat, also under
-- ABS) with the invariant aBrake(v) <= stopCap at every speed; and the limit
-- search (8 task 4) on a circuit taken at the grip limit: convergence at both
-- scales with the aborts, losses and pauses per bin, an over-cut estimate
-- found again, no search under the menu cap 1.00 or from 50 m/s up.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local R = require("fake_rays")

local env = E.newEnv()
local G = env.require("fearless/grip")
local PR = env.require("fearless/profile")

local abs, max, min, rad, sqrt = math.abs, math.max, math.min, math.rad, math.sqrt
local function num(x) return type(x) == "number" and x == x end
local HW = 3.5
local GRAV = 9.81

-- Route points every 5 m from (0, 0) heading north (as test_vown).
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
  local game = W.gameLikeGE({car = car or {}})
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

-- The game's vehicle Lua without the style's grip prior (fearless/style
-- gripShare, 0.4.3 M): the passive convergence of c and f is measured on
-- the learned share alone (the prior's 0.6 would hide f's rise under it).
local function noPrior(game)
  game.venv.require("fearless/style").fearless.gripShare = nil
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

local function kinds(game, kind)
  local out = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == kind then out[#out + 1] = m end end
  return out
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

local function fresh() return PR.defaults("test|grip|0", {model = "test", config = "grip", hash = "0"}) end

-- cap: the menu's limit cap (default 1.00; under 1.00 the limit search is off).
local function start(game, pts, goal, profile, extra, cap)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = %s, path = %s%s%s})", "r1", "own",
    lit(cap or 1), lit({seq = 1, pts = pts, goalDist = goal}), profile and ", profile = " .. PR.literal(profile) or "",
    extra and ", " .. extra or ""))
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

-- One run to the goal. each(game, st, plan) runs every frame. Returns the
-- run's measurements and its final profile (the last profile message).
local function drive(game, maxS, each)
  local m = {t = 0, maxBeta = 0, maxLat = 0, latLim = 0, curveF = 0, maxAy = 0, rebuilds = 0, frames = 0}
  local t0, prof = game.t, nil
  while not parked(game) and game.t - t0 < maxS do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    local st = vown(game) and vown(game).debugState()
    local plan = vown(game) and vown(game).plan()
    if st and plan and plan.mode == "drive" then
      m.frames = m.frames + 1
      m.maxBeta = max(m.maxBeta, abs(FC.sideslip(game.car)))
      m.maxAy = max(m.maxAy, abs(game.car.ay))
      if plan.lat_err then m.maxLat = max(m.maxLat, abs(plan.lat_err)) end
      if plan.lim == "curve" and st.lim then
        m.latLim = max(m.latLim, st.lim.lat)
        m.curveF = max(m.curveF, st.lim.f)
      end
      if st.prof ~= m.lastProf then m.rebuilds, m.lastProf = m.rebuilds + 1, st.prof end
    end
    if each and st then each(game, st, plan) end
  end
  m.lastProf = nil
  m.t = game.t - t0
  for _, msg in ipairs(game.vmsgs) do
    if msg.kind == "profile" then prof = msg.profile end
  end
  m.losses = 0
  for _, l in ipairs(kinds(game, "learn")) do
    if l.why == "loss" and l.q == "c" then m.losses = m.losses + 1 end
  end
  return m, prof
end

-- A bin's c and est (a bin without data of its own: 0 and K0).
local function binC(p, surf, dir, i)
  local b = p and p.surfaces and p.surfaces[surf] and p.surfaces[surf][dir] and p.surfaces[surf][dir][i]
  if not G.hasData(b) then return 0, G.K0 end
  return b[G.C], b[G.EST]
end

-- A winding test route: four right-handers of R 100 m (bin 2 speeds, 15-30 m/s).
local LAP = {{len = 100}, {r = 100, deg = 90, right = true}, {len = 60}, {r = 100, deg = 90, right = true},
  {len = 60}, {r = 100, deg = 90}, {len = 60}, {r = 100, deg = 90}, {len = 120}}

-- Convergence without the search (plan 5) ---------------------------------------------

-- Laps per scale: with atLimit by the duration share (learn AT_LIMIT_SHARE) the
-- four bends of a lap all count, c rises ~0.4 a lap and reaches 1 on lap 3;
-- the lateral limit settles by lap 4 at both scales. The menu cap 0.99 keeps
-- the limit search (8 task 4) off: these laps test the passive convergence.
local LAPS = 4
local NO_PROBE_CAP = 0.99

for _, scale in ipairs({0.8, 1.2}) do
  T.test("grip drive: laps with the game's mu at " .. scale .. " of the real one -> c and f rise, faster laps, no slide",
    function()
      local p = fresh()
      local laps = {}
      local pts, total = track(LAP)
      for lapN = 1, LAPS do
        local game = noPrior(newGame({frictionCoefScale = scale}))
        start(game, pts, total, p, nil, NO_PROBE_CAP)
        local m, back = drive(game, 150)
        T.ok(find(game, "parked", "arrived"), "lap " .. lapN .. " arrived: " .. trail(game))
        T.ok(back, "lap " .. lapN .. ": the final profile")
        p = back or p
        m.c = binC(p, "ASPHALT", "lat", 2)
        laps[lapN] = m
        io.write(string.format("grip drive mu x%.1f lap %d: %.2f s, c(lat, 15-30) %.1f, curve f %.2f, lateral limit"
          .. " %.2f m/s^2 (max a_y %.2f), losses %d, max beta %.2f deg, max line error %.2f m, rebuilds %d\n",
          scale, lapN, m.t, m.c, m.curveF, m.latLim, m.maxAy, m.losses, math.deg(m.maxBeta), m.maxLat, m.rebuilds))
      end
      local mu = scale -- the game's friction estimate on asphalt (real mu 1)
      local first, last = laps[1], laps[#laps]
      T.ok(last.c > first.c, "the confidence rises: " .. first.c .. " -> " .. last.c)
      T.ok(last.curveF > first.curveF + 0.1, "f rises: " .. first.curveF .. " -> " .. last.curveF)
      T.ok(last.latLim > first.latLim * 1.15, "the lateral limit rises: " .. first.latLim .. " -> " .. last.latLim)
      T.ok(last.latLim <= NO_PROBE_CAP * G.K0 * mu * GRAV * 1.02, "up to f = 0.99 (the cap) times K0 at most: "
        .. last.latLim)
      T.ok(last.t < first.t, "faster laps: " .. first.t .. " -> " .. last.t)
      for i, m in ipairs(laps) do
        T.eq(m.losses, 0, "no grip loss on lap " .. i)
        T.ok(m.maxBeta < rad(3), "no slide on lap " .. i .. ": " .. math.deg(m.maxBeta))
        T.ok(m.maxLat < 1, "on the line on lap " .. i .. ": " .. m.maxLat)
      end
    end)
end

-- A profile whose `dir` bins on `surf` all hold est, c (one own count each:
-- the bins have data).
local function withBins(p, surf, dir, est, c)
  p.surfaces[surf] = p.surfaces[surf] or {}
  local bins = {}
  for i = 1, G.NBINS do bins[i] = {0, est, c, 1, 0, 0} end
  p.surfaces[surf][dir] = bins
  return p
end

-- The run's profile as vlearn learns it in place (also after a damage
-- freeze, when no profile message is sent any more).
local function liveProfile(game, st) game.liveProfile = st.profile or game.liveProfile end

local function stops(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do
    if m.kind == "stopping" or m.kind == "stopped" then out[#out + 1] = tostring(m.reason) end
  end
  return table.concat(out, " ")
end

-- The learn events that raise a value (steady periods), and the loss cuts.
local function rises(game)
  local n = 0
  for _, l in ipairs(kinds(game, "learn")) do
    if num(l.old) and num(l.new) and l.new > l.old then n = n + 1 end
  end
  return n
end

-- The fake car's real lateral ratio to the game's estimate: its axles hold
-- 0.98 * mu * g (fake_car aYmax) and getStaticFrictionCoef() = mu * scale.
local function realLat(scale) return 0.98 / scale end

-- Too high an estimate (plan 5) --------------------------------------------------------

T.test("grip drive: est K_MAX with c 1 on a car that holds less -> the losses cut it to <= 1.05 x real, on the road",
  function()
    local p = withBins(fresh(), "ASPHALT", "lat", G.K_MAX, 1)
    local pts, total = track(LAP)
    local real = realLat(1)
    local m, game
    for lapN = 1, 2 do
      game = newGame({})
      start(game, pts, total, p)
      m = drive(game, 150, liveProfile)
      T.ok(find(game, "parked", "arrived"), "lap " .. lapN .. " arrived: " .. trail(game))
      T.eq(stops(game), "", "no off-road or lost-control stop on lap " .. lapN)
      p = game.liveProfile
      local ests = {}
      for i = 1, G.NBINS do
        local _, e = binC(p, "ASPHALT", "lat", i)
        ests[i] = string.format("%.3f", e)
      end
      io.write(string.format("grip drive est K_MAX lap %d: %.2f s, losses %d, max line error %.2f m, max beta %.2f deg,"
        .. " est by bin %s (real %.3f)\n", lapN, m.t, m.losses, m.maxLat, math.deg(m.maxBeta), table.concat(ests, " "), real))
      if lapN == 1 then
        T.ok(m.losses >= 2 and m.losses <= 10, "a few losses: " .. m.losses)
        -- the bends run at 22-32 m/s: bins 2 and 3 took the losses
        -- Bin 2: est itself. Bin 3: the limit the car drives by, f(c) * est. The
        -- recovery brake (task 4c) spares bin 3 the repeat loss, so its one
        -- loss (LOSS_CUT) leaves est 1.3 * 0.8 = 1.04 = 1.06 x real at c 0.7
        -- (driven 0.91 * 1.04 < real); when c returns to 1 a next loss cuts again.
        local c2, e2 = binC(p, "ASPHALT", "lat", 2)
        T.ok(e2 <= 1.05 * real, "bin 2 est " .. e2 .. " <= 1.05 x real " .. real)
        local c3, e3 = binC(p, "ASPHALT", "lat", 3)
        local driven = math.min(1, G.F_BASE + G.F_CONF * c3) * e3
        T.ok(driven <= 1.05 * real, "bin 3 f(c) * est " .. driven .. " <= 1.05 x real " .. real .. " (c " .. c3 .. ")")
      else
        T.eq(m.losses, 0, "no loss on the second lap")
        T.ok(m.maxLat < 1, "on the line on the second lap: " .. m.maxLat)
      end
    end
  end)

T.test("grip drive: damage 0 -> 1500 mid-run freezes the profile: no rising learn event after it, the losses still cut",
  function()
    local p = withBins(fresh(), "ASPHALT", "lat", G.K_MAX, 1)
    local pts, total = track(LAP)
    local game = newGame({})
    local bs = rawget(game.venv, "beamstate")
    bs.damage = 0
    local hitT
    start(game, pts, total, p)
    drive(game, 150, function(g, st, plan)
      liveProfile(g, st, plan)
      if not hitT and g.t > 3 then bs.damage, hitT = 1500, g.t end
    end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.eq(stops(game), "", "no off-road or lost-control stop")
    local frozen = find(game, "profile_frozen")
    T.ok(frozen and frozen.why == "damage", "profile_frozen (damage): " .. trail(game))
    local up, cuts = 0, 0
    for _, l in ipairs(kinds(game, "learn")) do
      if l._t >= frozen._t then
        if l.new > l.old then up = up + 1 end
        if l.why == "loss" and l.q == "est" and l.new < l.old then cuts = cuts + 1 end
      end
    end
    T.eq(up, 0, "nothing rises once frozen")
    T.ok(cuts >= 1, "the losses still cut est: " .. cuts)
    local _, e2 = binC(game.liveProfile, "ASPHALT", "lat", 2)
    local _, e3 = binC(game.liveProfile, "ASPHALT", "lat", 3)
    io.write(string.format("grip drive damage freeze at %.1f s: %d est cuts after it, est bins 2-3 %.3f %.3f\n",
      hitT, cuts, e2, e3))
  end)

-- Stuck ("jumi", plan 5) ------------------------------------------------------------------

T.test("grip drive: a gentle route (R 1000 m) learns no lateral limit; no_demand in learn_skip", function()
  -- a weak engine (top ~40 m/s): the bends ask ~1.6 of the 3.9 m/s^2 the limit allows
  local pts, total = track({{len = 100}, {r = 1000, deg = 40}, {len = 50}, {r = 1000, deg = 40, right = true}, {len = 100}})
  local game = newGame({powerAccel = 40})
  start(game, pts, total, fresh())
  drive(game, 150, liveProfile)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  local p = game.liveProfile
  for i = 1, G.NBINS do
    local c, e = binC(p, "ASPHALT", "lat", i)
    T.eq(c, 0, "lateral c bin " .. i)
    T.eq(e, G.K0, "lateral est bin " .. i)
  end
  local noDemand = 0
  for _, m in ipairs(kinds(game, "learn_skip")) do noDemand = noDemand + (m.secs.no_demand or 0) end
  T.ok(noDemand > 10, "no_demand seconds in learn_skip: " .. noDemand)
  io.write(string.format("grip drive gentle route: %.1f s no_demand, lateral c and est unchanged\n", noDemand))
end)

-- Disturbances (plan 5) -------------------------------------------------------------------

T.test("grip drive: mixed contact (right wheels on GRAVEL) -> the lateral limit is gravel's", function()
  local p = withBins(fresh(), "GRAVEL", "lat", 0.3, 0)
  local pts, total = track({{len = 200}})
  local game = newGame({wheelMaterial = function(i) return (i == 1 or i == 3) and FC.GRAVEL or FC.ASPHALT end})
  start(game, pts, total, p)
  local n, worst = 0, 0
  -- 0.7 * 0.3 * mu * g: gravel's bin, which takes no style prior (a loose
  -- surface, 0.4.3 5b), is the lowest
  local want = 0.7 * 0.3 * 1 * GRAV
  drive(game, 60, function(g, st, plan)
    if plan and plan.mode == "drive" and st.lim and g.car and FC.speed(g.car) > 5 and FC.speed(g.car) < 19.5 then
      n = n + 1
      worst = max(worst, abs(st.lim.lat - want))
    end
  end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(n > 60, "frames driven: " .. n)
  T.ok(worst < 1e-6, "lat = 0.7 * 0.3 * mu * g = " .. want .. " (off by " .. worst .. ")")
end)

T.test("grip drive: the surface turns to DIRT mid-bend -> the profile is rebuilt within 2 frames, the limit falls",
  function()
    local p = withBins(withBins(fresh(), "ASPHALT", "lat", G.K0, 0), "DIRT", "lat", 0.3, 0)
    local pts, total = track({{len = 100}, {r = 100, deg = 90, right = true}, {len = 100}})
    -- the bend runs from (0, 100) to (100, 200): DIRT from x = 30 on
    local game = newGame({surfaceAt = function(x) return x > 30 and FC.DIRT or FC.ASPHALT end})
    start(game, pts, total, p)
    local dirtF, rebuildF, latBefore, latAfter, frame
    drive(game, 60, function(g, st, plan)
      frame = (frame or 0) + 1
      if plan and plan.mode == "drive" then
        if not dirtF and g.car.material == FC.DIRT then dirtF, latBefore = frame, st.lim.lat end
        if dirtF and not rebuildF and st.prof ~= g.lastProf then rebuildF, latAfter = frame, st.lim.lat end
        g.lastProf = st.prof
      end
    end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.ok(dirtF and rebuildF, "on dirt and rebuilt")
    T.ok(rebuildF - dirtF <= 2, "rebuilt within 2 frames: " .. tostring(rebuildF - dirtF))
    T.ok(latAfter < 0.9 * latBefore, "the lateral limit falls: " .. latBefore .. " -> " .. latAfter)
    io.write(string.format("grip drive surface change: rebuilt %d frames after the change, lat %.2f -> %.2f m/s^2\n",
      rebuildF - dirtF, latBefore, latAfter))
  end)

T.test("grip drive: a 12 % climb learns nothing (slope in learn_skip)", function()
  local function ground(_, y) return 0.12 * max(y - 50, 0) end
  local world = R.newWorld({ground = ground})
  local pts, total = track({{len = 350}})
  for _, q in ipairs(pts) do q.z = ground(q.x, q.y) end
  local game = newGame({world = world})
  start(game, pts, total, fresh())
  local rampT
  drive(game, 60, function(g) if not rampT and g.car.y > 60 then rampT = g.t end end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(rampT, "climbed")
  local slope = 0
  for _, m in ipairs(kinds(game, "learn_skip")) do slope = slope + (m.secs.slope or 0) end
  T.ok(slope > 5, "slope seconds in learn_skip: " .. slope)
  local onRamp = 0
  for _, o in ipairs(kinds(game, "learn_obs")) do
    if o._t > rampT + 1 then onRamp = onRamp + 1 end
  end
  T.eq(onRamp, 0, "no steady period and no loss on the climb")
  io.write(string.format("grip drive 12 %% climb: %.1f s skipped as slope\n", slope))
end)

T.test("grip drive: GRAVEL with accelMax 8 under TCS -> no accel loss, the accel est does not fall", function()
  local pts, total = track({{len = 400}})
  local game = newGame({surfaceAt = function() return FC.GRAVEL end, accelMax = 8, powerAccel = 200})
  start(game, pts, total, fresh())
  local tcsFrames = 0
  drive(game, 90, function(_, _, plan) if plan and plan.tcs and plan.tcs < 0.9 then tcsFrames = tcsFrames + 1 end end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(tcsFrames > 0, "TCS cut the throttle: " .. tcsFrames .. " frames")
  for _, l in ipairs(kinds(game, "learn")) do
    T.ok(not (l.dir == "accel" and (l.why == "loss" or (l.q == "est" and l.new < l.old))),
      "no accel loss or est fall: " .. tostring(l.why) .. " " .. tostring(l.q))
  end
  io.write(string.format("grip drive TCS on gravel: %d frames cut, no accel loss\n", tcsFrames))
end)

-- The stopping capability (plan 3.5) --------------------------------------------------------

T.test("grip drive: brake est K_MAX with c 1 -> aBrake(v) <= stopCap at every speed and in every planned frame",
  function()
    local p = withBins(fresh(), "ASPHALT", "brake", G.K_MAX, 1)
    local pts, total = track(LAP)
    local game = newGame({})
    start(game, pts, total, p)
    local worstSpeed, worstPlan, checked = -math.huge, -math.huge, false
    drive(game, 150, function(g, st, plan)
      if not (plan and plan.mode == "drive" and st.prof and st.lim) then return end
      if not checked then
        checked = true
        for v = 0, 150 do
          local l = vown(g).debugLimits(v)
          worstSpeed = max(worstSpeed, l.brake - l.stop)
        end
      end
      local lo = math.huge
      for _, a in ipairs(st.prof.a) do lo = min(lo, a) end
      worstPlan = max(worstPlan, -lo - st.lim.stop)
    end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.ok(checked, "checked")
    T.ok(worstSpeed <= 1e-9, "debugLimits(v).brake <= .stop for v = 0..150: " .. worstSpeed)
    T.ok(worstPlan <= 1e-6, "the profile never brakes harder than stopCap: " .. worstPlan)
  end)

T.test("grip drive: profile limits with a high a_pre in every brake bin -> aBrake(v) <= stopCap (v0.3.7 plan 3.5)",
  function()
    local p = fresh()
    for i = 1, G.NBINS do
      G.apply(p, {kind = "limit", src = "profile", surf = "ASPHALT", dir = "brake", bin = i, v = G.CENTERS[i],
        mu = 1, a_ok = 14, a_pre = 20})
    end
    T.eq(p.surfaces.ASPHALT.brake[1][3], 1, "the brake bins are measured (c 1)")
    local pts, total = track(LAP)
    local game = newGame({})
    start(game, pts, total, p)
    local worstSpeed, worstPlan, checked = -math.huge, -math.huge, false
    drive(game, 150, function(g, st, plan)
      if not (plan and plan.mode == "drive" and st.prof and st.lim) then return end
      if not checked then
        checked = true
        for v = 0, 150 do
          local l = vown(g).debugLimits(v)
          worstSpeed = max(worstSpeed, l.brake - l.stop)
        end
      end
      local lo = math.huge
      for _, a in ipairs(st.prof.a) do lo = min(lo, a) end
      worstPlan = max(worstPlan, -lo - st.lim.stop)
    end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.ok(checked, "checked")
    T.ok(worstSpeed <= 1e-9, "debugLimits(v).brake <= .stop for v = 0..150: " .. worstSpeed)
    T.ok(worstPlan <= 1e-6, "the profile never brakes harder than stopCap: " .. worstPlan)
  end)

-- A box across the road and both shoulders at y, from x0 to x1.
local function wall(world, y) R.addBox(world, {min = {x = -HW - 4, y = y, z = 0}, max = {x = HW + 4, y = y + 1, z = 1}}) end
local function frontY(car) return car.y + car.p.wheelbase * (1 - car.p.frontWeight) + FC.OVERHANG end

T.test("grip drive: brakeThermalEfficiency 0.5 mid-run -> stopCap halves at once (heat), the radar slows, no contact",
  function()
    local world = R.newWorld()
    local BOX = 900
    wall(world, BOX)
    local pts = track({{len = 1200}})
    local game = newGame({world = world})
    start(game, pts, 1200, fresh(), "evasion = false")
    local base, heatT, capT, radar0, radar1, minGap = nil, nil, nil, nil, nil, math.huge
    drive(game, 120, function(g, st, plan)
      minGap = min(minGap, BOX - frontY(g.car))
      if not (plan and plan.mode == "drive") then return end
      if not heatT and g.car.y > 150 then
        base, radar0, heatT = st.lim.stop, st.radarV, g.t
        g.car.p.brakeThermalEfficiency = 0.5
      elseif heatT and not capT and st.lim.stop <= 0.5 * base + 1e-6 then
        capT, radar1 = g.t, st.radarV
      end
    end)
    T.ok(heatT and capT, "heated and capped")
    T.ok(capT - heatT < 0.5, "stopCap halved within 0.5 s: " .. tostring(capT - heatT))
    local ev = find(game, "stop_cap")
    T.ok(ev and ev.why == "heat", "stop_cap (heat): " .. trail(game))
    T.ok(radar1 and radar0 and radar1 < radar0, "the radar's speed falls: " .. tostring(radar0) .. " -> " .. tostring(radar1))
    T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
    T.ok(minGap > 0, "no contact: " .. minGap)
    io.write(string.format("grip drive heat: stopCap %.2f -> %.2f in %.3f s, radar vMax %.1f -> %.1f m/s, front stopped %.2f m"
      .. " before the box\n", base, 0.5 * base, capT - heatT, radar0, radar1, minGap))
  end)

-- Codex review of 0.3.5: the scan_failed stop's braking (st.stopA, set at the
-- stop's start) stayed in the profile after the stopping capability fell.
T.test("grip drive: scan_failed stop, then brake heat -> the stop's profile and end command stay within stopCap",
  function()
    local pts = track({{len = 3000}})
    local game = newGame({world = R.newWorld()})
    start(game, pts, 3000, fresh(), "evasion = false")
    local failT, heatT, stopA0, worstPlan, worstEnd, rebuilt = nil, nil, nil, -math.huge, -math.huge, false
    drive(game, 120, function(g, st, plan)
      if not failT and FC.speed(g.car) > 8 then
        failT = g.t
        g.car.cast = function() return nil end
      end
      if not (failT and st.mode == "stop_follow" and st.stopA and st.prof and st.lim) then return end
      if not heatT then
        -- at a low speed the stop's 1 m margin is room left over: a little heat (stopCap 5 %
        -- under stopA) still lets the stop fit, so it is no hard stop (st.obsHard)
        heatT, stopA0 = g.t, st.stopA
        g.car.p.brakeThermalEfficiency = 0.95 * stopA0 / st.lim.stop
        return
      end
      if st.lim.stop >= stopA0 - 1e-6 then return end
      rebuilt = rebuilt or st.profG.stop < stopA0 - 1e-6
      if st.profG.stop >= stopA0 - 1e-6 then return end -- not rebuilt for the fall yet
      local lo = math.huge
      for _, a in ipairs(st.prof.a) do lo = min(lo, a) end
      worstPlan = max(worstPlan, -lo - st.profG.stop)
      if st.aPlanPrev then worstEnd = max(worstEnd, -st.aPlanPrev - st.profG.stop) end
    end)
    T.ok(heatT, "stopped for the failed scan with stopA, then heated: " .. trail(game))
    T.ok(rebuilt, "the profile was rebuilt for the lower stopCap")
    T.ok(worstPlan <= 1e-6, "the stop's profile never brakes harder than stopCap: " .. worstPlan)
    T.ok(worstEnd <= 1e-6, "the planned braking (also past the profile's end) stays within stopCap: " .. worstEnd)
    T.ok(find(game, "parked"), "parked: " .. trail(game))
  end)

-- Without ABS: slipLimit cutting a firm commanded brake (stopCapStep's
-- deficit window counts it as a hard braking, control DEFICIT_CUT_*).
local function cutting(st)
  local cmd = st.brkCmd or 0
  return st.noAbs and cmd >= 0.3 and (st.brakeCap or 1) < cmd - 0.05
end

-- A hard stop for a box that appears `d` m ahead once the car runs at `v`:
-- the time from the brake's full application (without ABS also slipLimit's
-- cut of it) to the deficit's stop_cap.
local function deficitRun(car, v, d)
  local world = R.newWorld()
  car.world = world
  local pts = track({{len = 1500}})
  local game = newGame(car)
  start(game, pts, 1500, fresh(), "evasion = false")
  local boxT, brakeT, defT, cap0, cap1
  drive(game, 90, function(g, st, plan)
    if not boxT and FC.speed(g.car) >= v then
      wall(world, frontY(g.car) + d)
      boxT, cap0 = g.t, st.lim.stop
    end
    if boxT and not brakeT and ((st.lastBrk or 0) >= 0.8 or cutting(st)) then brakeT = g.t end
    if brakeT and not defT and st.deficitCap then defT, cap1 = g.t, st.lim.stop end
  end)
  return game, boxT, brakeT, defT, cap0, cap1
end

-- (0.4.5 PF 2: a car without ABS starts at NOABS_STOP_SHARE 0.35 of the base, 2.61 here: brakeMax 1.4 (with the
-- drag ~1.8) is the deficit below its trigger 2.09 that brakeMax 5 was below the old 7.46's 5.97. The slip-limited case: the rear locks at a
-- brake of ~0.45 and the friction estimate is 2.2 x the real one, slipLimit's pumping gives ~4.5 m/s^2 of a
-- start of ~5.7: the deficit window counts while slipLimit cuts the commanded brake.)
for _, case in ipairs({{name = "brakeMax 1.4 without ABS", car = {brakeMax = 1.4, abs = false}, v = 25, d = 40},
  {name = "slip-limited without ABS", car = {abs = false, brakeFront = 0.35, frictionCoefScale = 2.2}, v = 25, d = 40},
  {name = "frictionCoefScale 2 with ABS", car = {frictionCoefScale = 2}, v = 30, d = 35}}) do
  T.test("grip drive: " .. case.name .. " -> the deficit caps stopCap within 0.5 s of the hard braking", function()
    local game, boxT, brakeT, defT, cap0, cap1 = deficitRun(case.car, case.v, case.d)
    T.ok(boxT and brakeT, "the box and the hard braking: " .. trail(game))
    T.ok(defT, "a deficit: " .. trail(game))
    T.ok(defT - brakeT < 0.5, "within 0.5 s: " .. tostring(defT and defT - brakeT))
    -- (the deficit's stop_cap; a car without ABS also tells its lower start, "no_abs")
    local ev
    for _, m in ipairs(kinds(game, "stop_cap")) do if m.why == "deficit" then ev = ev or m end end
    T.ok(ev and ev.why == "deficit", "stop_cap (deficit)")
    T.ok(cap1 < cap0, "stopCap falls: " .. cap0 .. " -> " .. tostring(cap1))
    io.write(string.format("grip drive deficit, %s: %.3f s after the full brake, stopCap %.2f -> %.2f m/s^2\n",
      case.name, defT - brakeT, cap0, cap1))
  end)
end

-- 0.4.5 PF 2 (log _224815_2, run B: confirmed at 83 m at 25.4 m/s, contact):
-- a car without ABS whose rear axle locks at a brake of ~0.45 (brakeFront
-- 0.35) and whose friction estimate is 1.65 x the real one (the game's
-- Junker: stopCap ~12 of a real ~5-6 m/s^2). Its stopCap starts at
-- NOABS_STOP_SHARE of the base (4.3 here), under what slipLimit's pumping
-- gives (~4.5): the profile does not speed up towards a confirmed box it
-- could not stop for, and a stop that no longer fits brakes fully (obs_full).
-- Run B's case needs 25.4^2 / (2 x 4.5) = 72 m plus the reaction of 83 m;
-- the other box appeared at ~110 m at 26-27 m/s (the reach sized with
-- limit() then; with stopCap since PF fix 1 both boxes appear inside the
-- reach, the test below has the box entering it). (PF fix 1: the longer far
-- sweep revisits a point beyond NEAR_M every ~0.24 s instead of ~0.17 s, so
-- run B's box, placed 90 m ahead at 25 m/s, was confirmed at 78 m at 26.6 m/s,
-- past this car's ~4.5 m/s^2; 94 m ahead at 24 m/s gives run B's numbers,
-- 83 m at 26.1 m/s.)
-- (q116) The start is 0.5 now: the weak cars of these box tests have been measured.
local function weakProfile()
  local p = fresh()
  p.brake = {noabs = 0.35}
  return p
end
for _, case in ipairs({{name = "confirmed at <= 85 m at >= 25 m/s (run B)", d = 94, v0 = 24, confirmMax = 85},
  {name = "entering the reach", d = 120}}) do
  T.test("grip drive: no ABS, the rear locking at brake ~0.45, a box " .. case.name .. " -> stopped for, no contact",
    function()
    local world = R.newWorld()
    local car = {world = world, abs = false, brakeFront = 0.35, frictionCoefScale = 1.65}
    local pts = track({{len = 1500}})
    local game = newGame(car)
    start(game, pts, 1500, weakProfile(), "evasion = false")
    local boxY, cap0, confirmGap, confirmV, full, brakeT, brakeV, stopT
    local minGap, maxCap = math.huge, 0
    drive(game, 60, function(g, st, plan)
      if not boxY and FC.speed(g.car) >= (case.v0 or 25) then
        boxY = frontY(g.car) + case.d
        wall(world, boxY)
        cap0 = st.lim.stop
      end
      if not boxY then return end
      local gap = boxY - frontY(g.car)
      if gap < minGap and gap > -2 then minGap = gap end
      if st.obstacle and not confirmGap then confirmGap, confirmV = gap, FC.speed(g.car) end
      maxCap = max(maxCap, st.lim.stop)
      full = full or st.obsFull
      if confirmGap and not brakeT and (st.lastBrk or 0) > 0 then brakeT, brakeV = g.t, FC.speed(g.car) end
      if brakeT and not stopT and FC.speed(g.car) < 1 then stopT = g.t end
    end)
    T.ok(boxY, "the box: " .. trail(game))
    T.ok(cap0 and cap0 < 4.5, "a weak no-ABS car starts at its stored 0.35 of the base: " .. tostring(cap0))
    T.ok(maxCap <= cap0 + 1e-6, "nothing raises it: " .. maxCap)
    local noAbs
    for _, m in ipairs(kinds(game, "stop_cap")) do if m.why == "no_abs" then noAbs = noAbs or m end end
    T.ok(noAbs, "stop_cap (no_abs): the lower start told")
    T.ok(confirmGap, "the box confirmed: " .. trail(game))
    if case.confirmMax then
      T.ok(confirmGap <= case.confirmMax and confirmV >= 25, "run B's numbers: " .. confirmGap .. " m at " .. confirmV)
      -- (PF fix 1b: the obstacle stop's pedal scaled to the capability makes
      -- the stop fit without the full braking; no contact and the stop below)
    end
    T.ok(brakeT and stopT, "braked and stopped: " .. trail(game))
    -- (the stop's mean deceleration: the full braking until the stop fits, then the plan's)
    local real = (brakeV - 1) / (stopT - brakeT)
    T.ok(minGap > 0, "no contact: " .. minGap)
    io.write(string.format("grip drive no-ABS, %s: stopCap %.2f, confirmed %.1f m at %.1f m/s, stop %.2f m/s^2,"
      .. " front stopped %.2f m before the box, obs_full %s\n", case.name, cap0, confirmGap, confirmV, real, minGap,
      tostring(full == true)))
  end)
end

-- 0.4.5 PF fix 4 (Codex's Major: a follower 15.4 m behind with 1 s
-- reaction rear-ended an ABS car's obstacle stop). Fix 4's pedal scale to
-- the friction base was reverted (PF fix 6: a weak ABS car hit the box);
-- the stop's pedal is scaled to stopCap for every car, an ABS car brakes
-- ~25 % above the plan (pedal ~0.91, the front ~6.8 m before the box) - the
-- known limit. What stays: its own stop, no contact.
T.test("grip drive: ABS, a box appearing 58 m ahead at 26 m/s -> its own stop, no contact", function()
  local world = R.newWorld()
  local game = newGame({world = world})
  start(game, track({{len = 1500}}), 1500, fresh(), "evasion = false")
  local boxY, placed, maxBrk, minGap = nil, false, 0, math.huge
  drive(game, 60, function(g, st)
    if not boxY and FC.speed(g.car) >= 25.9 then boxY = frontY(g.car) + 58 end
    if not boxY then return end
    if not placed then wall(world, boxY) placed = true end
    maxBrk = max(maxBrk, g.car.electrics.values.brake or 0)
    minGap = min(minGap, boxY - frontY(g.car))
  end)
  T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.ok(minGap > 0, "no contact: " .. minGap)
  io.write(string.format("grip drive ABS, box 58 m ahead at 26 m/s: max pedal %.2f, front stopped %.2f m before it\n",
    maxBrk, minGap))
end)

-- 0.4.5 PF fix 6 (Codex's Critical on fix 4: a weak ABS car, brakes below
-- its friction, confirmed a box at 58.7 m at 26.2 m/s and hit it at 3.15 m/s
-- with the pedal scaled to the friction base). The pedal is scaled to
-- stopCap for every car again: the stop's demand at 0.8 of stopCap gives
-- the deficit's hard pedal, the deficit is learned and the stop fits.
T.test("grip drive: weak ABS car (brakeMax 6), a box confirmed ~58.7 m ahead at 26.2 m/s -> no contact", function()
  local world = R.newWorld()
  local game = newGame({world = world, brakeMax = 6})
  start(game, track({{len = 1500}}), 1500, fresh(), "evasion = false")
  local boxY, placed, minGap, confirmGap, confirmV = nil, false, math.huge, nil, nil
  drive(game, 60, function(g, st)
    if not boxY and FC.speed(g.car) >= 26.2 then boxY = frontY(g.car) + 60 end
    if not boxY then return end
    if not placed then wall(world, boxY) placed = true end
    local gap = boxY - frontY(g.car)
    if gap < minGap and gap > -2 then minGap = gap end
    if st.obstacle and not confirmGap then confirmGap, confirmV = gap, FC.speed(g.car) end
  end)
  io.write(string.format("grip drive weak ABS: confirmed %.1f m at %.1f m/s, front stopped %.2f m before the box\n",
    confirmGap or -1, confirmV or -1, minGap))
  T.ok(confirmGap and confirmGap <= 60 and confirmGap >= 56 and confirmV >= 25.5,
    "Codex's numbers: confirmed ~58.7 m at ~26.2 m/s: " .. tostring(confirmGap) .. " " .. tostring(confirmV))
  T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.ok(minGap > 0, "no contact: " .. minGap)
end)

-- 0.4.5 PF fix 5 (Codex's Major: a 0.55 s ice patch with the grip estimate
-- still at asphalt cut the run B car's stopCap 4.31 -> 1.4 while slipLimit
-- cut the brake, ~22 s back on dry). A hard stop crosses a 0.55 s ice patch,
-- the box goes, the car speeds up again on dry and a second box is stopped
-- for. "material": the patch is ICE in contact (the estimate falls with it);
-- "hidden": the wheels and the friction estimate still read asphalt. Either
-- no deficit is learned from the patch, or stopCap is back near its start
-- within 3 s of the next hard braking on dry; no contact with either box.
for _, hidden in ipairs({false, true}) do
  local name = hidden and "hidden (the estimate at asphalt)" or "material (ICE in contact)"
  T.test("grip drive: no ABS, run B car, a 0.55 s ice patch in a hard stop, " .. name
    .. " -> stopCap back near its start within 3 s of the next hard braking on dry, no contact", function()
    local world = R.newWorld()
    local patch
    local function onIce(y) return patch and y >= patch[1] and y < patch[2] end
    local car = {world = world, abs = false, brakeFront = 0.35, frictionCoefScale = 1.65,
      surfaceAt = function(_, y) return onIce(y) and FC.ICE or FC.ASPHALT end}
    if hidden then car.wheelMaterial = function() return FC.ASPHALT end end
    local game = newGame(car)
    if hidden then
      local obj = rawget(game.venv, "obj")
      T.ok(obj and obj.getStaticFrictionCoef, "the vehicle obj stub")
      function obj:getStaticFrictionCoef() return 1.65 end
    end
    start(game, track({{len = 2500}}), 2500, weakProfile(), "evasion = false")
    local box1, box2, cap0, hard1, patchEnd, gone, hard2, cap3, capLow, lowT, backT
    local minGap1, minGap2 = math.huge, math.huge
    local function hard(st) return (st.lastBrk or 0) >= 0.8 or cutting(st) end
    drive(game, 120, function(g, st)
      local f, v = frontY(g.car), FC.speed(g.car)
      if not box1 and v >= 25 then
        box1 = {min = {x = -HW - 4, y = f + 70, z = 0}, max = {x = HW + 4, y = f + 71, z = 1}}
        R.addBox(world, box1)
        cap0 = st.lim.stop
      end
      if not box1 then return end
      if not gone then minGap1 = min(minGap1, box1.min.y - f) end
      if not hard1 and hard(st) then
        hard1 = g.t
        local y = g.car.y + 3
        patch = {y, y + 0.55 * v}
      end
      if patch and not patchEnd and g.car.y >= patch[2] then patchEnd = g.t end
      if patchEnd and not gone and g.t >= patchEnd + 0.3 then
        for i, b in ipairs(world.boxes) do if b == box1 then table.remove(world.boxes, i) break end end
        gone = g.t
      end
      if gone and not hard2 then capLow = min(capLow or math.huge, st.lim.stop) end
      if patchEnd and not lowT and st.lim.stop < 0.9 * cap0 then lowT = g.t end
      if lowT and not backT and st.lim.stop >= 0.9 * cap0 then backT = g.t end
      if gone and not box2 and g.t >= gone + 5 and v >= 20 then
        box2 = f + 600
        wall(world, box2)
      end
      if box2 then minGap2 = min(minGap2, box2 - f) end
      if box2 and not hard2 and hard(st) then hard2 = g.t end
      if hard2 and not cap3 and g.t >= hard2 + 3 then cap3 = st.lim.stop end
    end)
    local defs = {}
    for _, m in ipairs(kinds(game, "stop_cap")) do
      if m.why == "deficit" then defs[#defs + 1] = string.format("%.2f@%.2f", m.new, m._t) end
    end
    io.write(string.format("grip drive ice patch, %s: stopCap %.2f, hard %.2f, patch end %.2f, low %.2f after it,"
      .. " back at 0.9 of it %s (low from %s), hard 2 %s, 3 s later %s; deficits %s; gaps %.2f / %.2f\n", name,
      cap0 or -1, hard1 or -1, patchEnd or -1, capLow or -1, tostring(backT), tostring(lowT), tostring(hard2),
      tostring(cap3), table.concat(defs, " "), minGap1, minGap2))
    T.ok(hard1 and patchEnd and gone, "the hard stop crossed the patch: " .. trail(game))
    T.ok(minGap1 > 0, "no contact with the first box: " .. minGap1)
    -- (the hard stop goes on on dry after the patch: its brakes meet the plan)
    T.ok(not lowT or (backT and backT - patchEnd < 3), "no deficit from the patch, or back within 3 s on dry: "
      .. tostring(lowT) .. " -> " .. tostring(backT))
    T.ok(box2 and hard2 and cap3, "the second hard braking on dry: " .. trail(game))
    T.ok(cap3 >= 0.9 * cap0, string.format("stopCap back near its start: %.2f of %.2f", cap3 or -1, cap0))
    T.ok(minGap2 > 0, "no contact with the second box: " .. minGap2)
  end)
end

-- 0.4.5 PF fix 8 (Codex's Major on fix 5: a window at 6.04 m/s^2 started
-- the fast recovery and raised stopCap to 7.46 while the next valid window
-- measured 5.67, under the radar's 0.8 x 7.46 = 5.97). An ABS car learns a
-- deficit with brakeMax B1, its brakes come back (B2: the stop meets 0.8 of
-- the start value, the fast recovery), then weaken again (B3: under 0.8 of
-- the restored stopCap): that window cancels the recovery's claim and is
-- learned, stopCap at most its deceleration / 0.8. No contact.
T.test("grip drive: ABS, a deficit, brakes back (fast recovery), then a hard stop under 0.8 x the restored stopCap"
  .. " -> learned, stopCap <= its deceleration / 0.8, no contact", function()
  local B = {4, 6.6, 6} -- brakeMax per stop (the box 60 m ahead at 25 m/s)
  local world = R.newWorld()
  local game = newGame({world = world, brakeMax = B[1]})
  start(game, track({{len = 3000}}), 3000, fresh(), "evasion = false")
  local phase, box, cap0, capHigh, minGap = 1, nil, nil, 0, math.huge
  local h3, capAfter, stopT, gaps = nil, nil, nil, {}
  local function hard(st) return (st.lastBrk or 0) >= 0.8 end
  drive(game, 240, function(g, st)
    local f, v = frontY(g.car), FC.speed(g.car)
    -- (q159: a lost confirmed obstacle keeps its stop as a ghost for OBS_GHOST_S; this test's box simply goes
    -- while the car brakes for it. Without this override the car stands at the ghost and, when it ends, parks
    -- "arrived" (see test_vown "drives on when the ghost ends"), so the third stop never happens.)
    vown(g).debugVeh().OBS_GHOST_S = 0
    cap0 = cap0 or st.lim.stop
    if phase == 4 then
      if not capAfter and g.t >= stopT + 1 then capAfter = st.lim.stop end
      return
    end
    if not box and v >= 25 then
      box = {min = {x = -HW - 4, y = f + 60, z = 0}, max = {x = HW + 4, y = f + 61, z = 1}}
      R.addBox(world, box)
      stopT = nil
    end
    if not box then return end
    minGap = min(minGap, box.min.y - f)
    if phase == 2 then capHigh = max(capHigh, st.lim.stop) end
    if phase == 3 and hard(st) then
      h3 = h3 or {t0 = g.t, v0 = v}
      h3.t1, h3.v1 = g.t, v
    end
    -- (the box goes before the car parks for it, a park ends the drive: at
    -- 12 m/s; the first once the deficit is learned, brakes at 4 cannot stop
    -- in 60 m)
    if (phase == 1 and st.deficitCap) or (phase > 1 and v < 12 and minGap < 50) then
      if phase > 1 then gaps[#gaps + 1] = string.format("%.1f", minGap) end
      for i, b in ipairs(world.boxes) do if b == box then table.remove(world.boxes, i) break end end
      box, stopT = nil, g.t
      phase = phase + 1
      g.car.p.brakeMax = B[phase] or B[3]
      minGap = math.huge
    end
  end)
  local a3 = h3 and h3.t1 > h3.t0 and (h3.v0 - h3.v1) / (h3.t1 - h3.t0) or nil
  local defs = {}
  for _, m in ipairs(kinds(game, "stop_cap")) do
    if m.why == "deficit" then defs[#defs + 1] = string.format("%.2f@%.2f", m.new, m._t) end
  end
  io.write(string.format("grip drive fast recovery refuted: stopCap %.2f, phase %d, high %.2f, hard 3 %.2f m/s^2,"
    .. " stopCap after %s; deficits %s; gaps %s\n", cap0 or -1, phase, capHigh, a3 or -1,
    tostring(capAfter), table.concat(defs, " "), table.concat(gaps, " ")))
  T.ok(phase >= 4, "three stops: " .. trail(game))
  -- (within the second stop: the slow recovery waits RECOVER_AFTER_S)
  T.ok(capHigh >= 0.95 * cap0, "the brakes back: the fast recovery to the start value " .. capHigh)
  T.ok(a3 and a3 < 0.8 * cap0, "the third hard stop under 0.8 x the restored stopCap: " .. tostring(a3))
  T.ok(capAfter and capAfter <= a3 / 0.8 + 1e-6, string.format("stopCap %.2f <= %.2f / 0.8 after the weak window",
    capAfter or -1, a3 or -1))
  for _, x in ipairs(gaps) do T.ok(tonumber(x) > 0, "no contact: " .. table.concat(gaps, " ")) end
end)

-- (q111) The measured share of a car without ABS (control noAbsStep). n boxes
-- appear 45 m ahead at 25 m/s and go once the car is down to 12 m/s or 4 m from them; then, with
-- last, a box `last` m ahead stays. Returns the caps after each braking, the
-- final profile, the smallest gap to the last box and the first frame's share.
local function noAbsRun(car, n, profile, last)
  local world = R.newWorld()
  car.world = world
  local game = newGame(car)
  start(game, track({{len = 4000}}), 4000, profile, "evasion = false")
  local caps, box, done, lastY, gap, share0, goneT, top = {}, nil, 0, nil, math.huge, nil, nil, 0
  local _, prof = drive(game, 200, function(g, st)
    local f, v = frontY(g.car), FC.speed(g.car)
    if st.nab and share0 == nil then share0 = st.nab.share or false end
    top = max(top, st.noAbs and v > 5 and st.lim and st.lim.stop or 0)
    if goneT and (st.lastBrk or 0) > 0 then goneT = g.t end -- (the braking's end + control NOABS.GAP_S)
    if goneT and g.t >= goneT + 1.1 then caps[done], goneT = st.lim.stop, nil end
    if lastY then
      gap = min(gap, lastY - f)
    elseif not box and v >= 25 and not goneT then
      if done < n then
        box = {min = {x = -HW - 4, y = f + 45, z = 0}, max = {x = HW + 4, y = f + 46, z = 1}}
        R.addBox(world, box)
      elseif last then
        lastY = f + last
        wall(world, lastY)
      end
    elseif box and (v < 12 or box.min.y - f < 4) then
      for i, b in ipairs(world.boxes) do if b == box then table.remove(world.boxes, i) break end end
      box, done, goneT = nil, done + 1, g.t
    end
  end)
  local ups = {}
  for _, m in ipairs(kinds(game, "stop_cap")) do if m.why == "noabs_up" then ups[#ups + 1] = m end end
  return {caps = caps, prof = prof, gap = gap, share0 = share0, ups = ups, game = game, top = top}
end

T.test("grip drive: no ABS, brakes of 0.8 of the base (q111) -> the cap rises after three brakings, stored, loaded",
  function()
  local base = 0.8 * 0.95 * GRAV
  local r = noAbsRun({abs = false, brakeMax = 0.8 * base}, 3, fresh(), 120)
  io.write(string.format("grip drive no-ABS measured: caps %s, gap %.2f, stored %s\n", table.concat(r.caps, " "), r.gap,
    tostring(r.prof and r.prof.brake and r.prof.brake.noabs)))
  T.ok(#r.caps == 3, "three brakings: " .. trail(r.game))
  T.near(r.caps[1], 0.5 * base, 1e-6, "one braking changes nothing")
  T.near(r.caps[2], 0.5 * base, 1e-6, "two neither")
  T.ok(r.caps[3] > 0.6 * base and r.caps[3] < 0.8 * base, "raised, under what the car does: " .. r.caps[3] / base)
  T.ok(r.ups[1] and r.ups[1].share and r.ups[1].new > r.ups[1].old, "stop_cap noabs_up with the share")
  T.ok(r.gap > 0, "the box 120 m ahead stopped for with the raised cap: " .. r.gap)
  local share = PR.noAbsShare(r.prof)
  T.ok(share and share > 0.6, "stored: " .. tostring(share))
  local r2 = noAbsRun({abs = false, brakeMax = 0.8 * base}, 0, r.prof, 120)
  T.near(r2.share0, share, 1e-9, "the next run starts with it")
  T.near(r2.top, share * base, 1e-6, "and plans with it")
  T.ok(r2.gap > 0, "and stops for the box: " .. r2.gap)
  -- the brakes weakened since: the deficit lowers the stored share
  local r3 = noAbsRun({abs = false, brakeMax = 3}, 1, r.prof)
  T.ok(PR.noAbsShare(r3.prof) < share - 0.05, "a deficit lowers the stored share: " .. tostring(PR.noAbsShare(r3.prof)))
end)

T.test("grip drive: no ABS, the rear-locking car (0.37 of the base, q111, q116) -> down from its first braking,"
  .. " the box 120 m ahead is stopped for", function()
  local r = noAbsRun({abs = false, brakeFront = 0.35, frictionCoefScale = 1.65}, 4, fresh(), 120)
  io.write(string.format("grip drive no-ABS weak: caps %s, top %.2f, gap %.2f\n", table.concat(r.caps, " "), r.top, r.gap))
  T.ok(#r.caps == 4, "four brakings: " .. trail(r.game))
  T.ok(r.top <= 6.2, "never above its start: " .. r.top)
  for i, cap in ipairs(r.caps) do T.ok(cap <= 4.8, "about the ~4.5 m/s^2 it can do after braking " .. i .. ": " .. cap) end
  T.ok((PR.noAbsShare(r.prof) or 1) < 0.4, "stored: " .. tostring(PR.noAbsShare(r.prof)))
  T.ok(r.gap > 0, "no contact: " .. r.gap)
end)

-- The learner alone: one braking of `s` s at deceleration a (m/s^2) from 30 m/s
-- on a base of 10, then 1.2 s off the brake. Returns the share when it rose.
local CT = env.require("fearless/control")
local function brakeOnce(n, a, o)
  o = o or {}
  local u, up = 30, nil
  for i = 1, 270 do
    local on = i <= (o.n or 150) and not (o.pump and i % o.pump > 33)
    if on then u = u - a * 0.01 end
    local x = {dt = 0.01, u = u, brk = on and (o.brk or 0.9) or 0, cut = on and o.cut == true, gs = o.gs or 0, base = 10,
      cap = (n.share or CT.NOABS_STOP_SHARE) * 10, ok = o.ok ~= false, bad = o.hit == i, slip = o.slip}
    up = CT.noAbsStep(n, x) or up
  end
  return up
end

T.test("control noAbsStep (q111): the median of three brakings, freaks, part pedals, limits", function()
  local n = CT.newNoAbs()
  T.eq(brakeOnce(n, 8), nil, "one") T.eq(brakeOnce(n, 8), nil, "two")
  T.near(brakeOnce(n, 8), 0.68, 1e-6, "three: 0.85 x 0.8")
  for _ = 1, 4 do T.eq(brakeOnce(n, 8), nil, "the same again: no rise") end
  n = CT.newNoAbs()
  T.near(brakeOnce(n, 3.7), 0.35, 1e-9, "(q116) the first full braking of a weak car lowers the start")
  for _, a in ipairs({3.7, 12, 3.7, 3.7}) do T.eq(brakeOnce(n, a), nil, "a single freak changes nothing") end
  n = CT.newNoAbs()
  for _ = 1, 5 do T.eq(brakeOnce(n, 5.1, {brk = 0.4}), nil, "part pedals alone raise nothing") end
  T.near(brakeOnce(n, 3.7, {brk = 0.4, cut = true}), 0.35, 1e-9, "the pumped full stop bounds them")
  -- (q116) the guard's 0.33 s pulses
  n = CT.newNoAbs()
  for _ = 1, 2 do T.eq(brakeOnce(n, 10, {n = 33}), nil, "a pulse") end
  T.near(brakeOnce(n, 10, {n = 33}), 0.85, 1e-6, "three pulses raise it")
  T.eq(brakeOnce(n, 4, {n = 33}), nil, "a weak pulse does not lower it")
  T.eq(brakeOnce(n, 4), nil, "nor one weak braking against the median")
  n = CT.newNoAbs()
  T.eq(brakeOnce(n, 4, {pump = 50}), nil, "nor several short pulses close together")
  n = CT.newNoAbs()
  for _ = 1, 4 do T.eq(brakeOnce(n, 2, {slip = math.rad(9)}), nil, "a slide lowers nothing") end
  n = CT.newNoAbs()
  brakeOnce(n, 8, {brk = 0.5}) brakeOnce(n, 8, {brk = 0.5})
  T.near(brakeOnce(n, 9), 0.68, 1e-6, "part pedals count beside a full one")
  n = CT.newNoAbs()
  for _ = 1, 3 do brakeOnce(n, 12) end
  T.near(n.share, 0.85, 1e-9, "at most 0.85")
  for _, o in ipairs({{hit = 140}, {ok = false}, {gs = 1.2}, {slip = math.rad(-9)}}) do
    n = CT.newNoAbs()
    for _ = 1, 4 do T.eq(brakeOnce(n, 8, o), nil, "damage, no settled contact, steep, a slide: never") end
  end
  n = CT.newNoAbs()
  for _ = 1, 4 do T.eq(brakeOnce(n, 15), nil, "an impact's deceleration: never") end
  n = CT.newNoAbs(0.7)
  T.near(CT.noAbsLower(n, 0.5), 0.5, 1e-9, "a deficit lowers it")
  T.near(CT.noAbsLower(n, 0.2), 0.35, 1e-9, "down to the start value")
  T.eq(CT.newNoAbs(0.9).share, nil, "a stored share out of range is not taken")
end)

T.test("profile brake.noabs (q111): range, bad fields dropped alone", function()
  local p = fresh()
  T.eq(PR.validate(p).brake, nil, "none by default")
  PR.noAbsRecord(p, 0.2)
  T.eq(p.brake, nil, "out of range not recorded")
  PR.noAbsRecord(p, 0.6)
  T.near(PR.noAbsShare(PR.validate(p)), 0.6, 1e-9, "kept")
  p.brake.noabs = 2
  T.eq(PR.noAbsShare(PR.validate(p)), nil, "out of range dropped")
  p.brake = 5
  T.ok(PR.validate(p) and PR.validate(p).brake == nil, "not a table: dropped alone")
end)

-- 0.4.5 PF fix 1 (Codex's Critical on PF 2a: a no-ABS car at stopCap 2.61
-- confirmed a box at 237 m at 37 m/s, its stop needs 262 m): the scan's
-- length is sized with at most stopCap, so a box that enters the scan's
-- reach (here 600 m ahead, the car at the radar's speed) is confirmed at
-- least the stop with stopCap ahead and stopped for. The 2.61 car: brakeMax
-- 2.4 without ABS, its full brake ~2.6-3.0 m/s^2 with the drag (it meets
-- its start value, no deficit to learn); the run B car as above.
-- (PF fix 1b: the brakeMax 2.0 car brakes 2.15-2.6 m/s^2 against stopCap
-- 2.61, above the deficit's trigger: the obstacle's reach and speed plan
-- with OBS_STOP_SHARE of stopCap.)
for _, case in ipairs({{name = "stopCap 2.61 (brakeMax 2.4)", car = {abs = false, brakeMax = 2.4}},
  {name = "stopCap 2.61 (brakeMax 2.0, 0.8-1.0 of it)", car = {abs = false, brakeMax = 2.0}},
  {name = "run B (brakeFront 0.35, est 1.65 x)", car = {abs = false, brakeFront = 0.35, frictionCoefScale = 1.65}}}) do
  T.test("grip drive: no ABS, " .. case.name .. ", a box entering the scan's reach -> confirmed at >= the stop"
    .. " with stopCap, stopped for, no contact", function()
    local world = R.newWorld()
    local car = case.car
    car.world = world
    local game = newGame(car)
    start(game, track({{len = 1500}}), 1500, weakProfile(), "evasion = false")
    local boxY, cap, confirmGap, confirmV
    local minGap = math.huge
    drive(game, 90, function(g, st)
      if not boxY and FC.speed(g.car) >= 15 then
        boxY = frontY(g.car) + 600
        wall(world, boxY)
      end
      if not boxY then return end
      local gap = boxY - frontY(g.car)
      if gap < minGap and gap > -2 then minGap = gap end
      if st.obstacle and not confirmGap then confirmGap, confirmV, cap = gap, FC.speed(g.car), st.lim.stop end
    end)
    T.ok(confirmGap, "the box confirmed: " .. trail(game))
    local need = confirmV * confirmV / (2 * cap)
    T.ok(confirmGap >= need, string.format("confirmed %.1f m at %.1f m/s >= the stop with stopCap %.2f: %.1f m",
      confirmGap, confirmV, cap, need))
    T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
    T.ok(minGap > 0, "no contact: " .. minGap)
    io.write(string.format("grip drive no-ABS reach, %s: confirmed %.1f m at %.1f m/s (stop %.1f m with %.2f),"
      .. " front stopped %.2f m before the box\n", case.name, confirmGap, confirmV, need, cap, minGap))
  end)
end

-- Plan 5 says brakeMax 14 -> 7; on the fake car 7 m/s^2 is above the deficit's
-- trigger (0.8 * stopCap 7.46 = 5.97), so the deficit is tested with 5 above
-- and 7 here as the stop it must still make.
T.test("grip drive: brakeMax 7 -> a distant box seen by the radar is stopped for without contact", function()
  local world = R.newWorld()
  local BOX = 700
  wall(world, BOX)
  local pts = track({{len = 1000}})
  local game = newGame({world = world, brakeMax = 7})
  start(game, pts, 1000, fresh(), "evasion = false")
  local minGap = math.huge
  drive(game, 120, function(g) minGap = min(minGap, BOX - frontY(g.car)) end)
  T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.ok(minGap > 0, "no contact: " .. minGap)
  io.write(string.format("grip drive brakeMax 7: the front stopped %.2f m before the box\n", minGap))
end)

-- The limit search (docs/v0.3.5-grip-plan.md 3.4, 5; 8 task 4) ------------------------------

-- A circuit that takes its bends at the grip limit: per lap a straight of 150 m,
-- a right-hander of R 70 m (bin 2: 18-26 m/s from K0 to the real limit), a
-- straight of 250 m (time to reach the next bend's speed) and a left-hander of
-- R 170 m (bin 3 once the estimate nears the real limit: 27-40 m/s). Right then
-- left: a staircase that never crosses itself, northward 390 m a lap, so the
-- car's y counts the laps. The LAP route above is power-limited (its bends stay
-- under the limit once est nears it) and never reaches bin 3.
local PROBE_LAP = {{len = 150}, {r = 70, deg = 90, right = true}, {len = 250}, {r = 170, deg = 90}}
local PROBE_LAP_Y = 150 + 70 + 170
local EPISODE_S = 3 -- s: an abort and the losses told after it in one bend are one slide episode

-- The lateral bins start at ok = est = k, c 1 (task 3's end state: the search may begin).
local function searchProfile(k)
  local p = withBins(fresh(), "ASPHALT", "lat", k, 1)
  for i = 1, G.NBINS do p.surfaces.ASPHALT.lat[i][G.OK] = k end
  return p
end

-- `laps` laps of PROBE_LAP in one run (the run's search state and its pauses
-- hold across the laps). Returns per-lap rows {t, e2, e3, probe, abort, loss},
-- the game, the final profile and the run's measurements.
local function searchRun(scale, laps, p, cap, car, each)
  local segs = {}
  for _ = 1, laps do for _, sg in ipairs(PROBE_LAP) do segs[#segs + 1] = sg end end
  segs[#segs + 1] = {len = 150}
  local pts, total = track(segs)
  local cfg = {frictionCoefScale = scale}
  for k, x in pairs(car or {}) do cfg[k] = x end
  local game = newGame(cfg)
  -- the centre line (0.3.6 line "centre"): the full road's line runs the
  -- bends at the bound, within PROBE_MARGIN of the edge, where the search
  -- does not probe; these tests measure the search itself
  start(game, pts, total, p, 'line = "centre"', cap)
  local lapT, notDriveProbe = {0}, 0
  local m = drive(game, 60 * laps, function(g, st, plan)
    liveProfile(g, st, plan)
    if plan and plan.mode ~= "drive" and plan.probe == 1 then notDriveProbe = notDriveProbe + 1 end
    if #lapT <= laps and g.car.y >= #lapT * PROBE_LAP_Y then lapT[#lapT + 1] = g.t end
    if each then each(g, st, plan) end
  end)
  m.notDriveProbe = notDriveProbe
  local rows = {}
  for i = 1, #lapT - 1 do rows[i] = {t = lapT[i + 1] - lapT[i], t0 = lapT[i], t1 = lapT[i + 1], probe = 0, abort = 0, loss = 0} end
  local function row(t)
    for _, r in ipairs(rows) do if t <= r.t1 then return r end end
    return nil
  end
  -- est of bins 2-3 at each lap's end: the last learn change before it
  local est = {[2] = p.surfaces.ASPHALT.lat[2][G.EST], [3] = p.surfaces.ASPHALT.lat[3][G.EST]}
  local li = 1
  local changes = kinds(game, "learn")
  for _, r in ipairs(rows) do
    while changes[li] and changes[li]._t <= r.t1 do
      local l = changes[li]
      if l.surf == "ASPHALT" and l.dir == "lat" and l.q == "est" and est[l.bin] then est[l.bin] = l.new end
      li = li + 1
    end
    r.e2, r.e3 = est[2], est[3]
  end
  for _, l in ipairs(changes) do
    local r = row(l._t)
    if r and l.why == "probe" then r.probe = r.probe + 1 end
  end
  for _, o in ipairs(kinds(game, "learn_obs")) do
    local r = row(o._t)
    if r and o.what == "probe_abort" then r.abort = r.abort + 1 end
    if r and o.what == "loss" and o.dir == "lat" then r.loss = r.loss + 1 end
  end
  return rows, game, game.liveProfile, m
end

-- The lateral aborts and losses per bin, grouped into slide episodes: an event
-- within EPISODE_S of the bin's previous one belongs to its episode (a lateral
-- loss that goes on is told again every LOSS_REPEAT_S, 8 task 3; an abort whose
-- bend still slid is one episode with its losses).
local function episodes(game)
  local byBin = {}
  for _, o in ipairs(kinds(game, "learn_obs")) do
    if (o.what == "probe_abort" or (o.what == "loss" and o.dir == "lat")) and o.surf == "ASPHALT" then
      local list = byBin[o.bin] or {}
      byBin[o.bin] = list
      local last = list[#list]
      if last and o._t - last.tEnd <= EPISODE_S then
        last.tEnd, last.n = o._t, last.n + 1
        last.what = last.what .. "+" .. o.what
      else
        list[#list + 1] = {t = o._t, tEnd = o._t, n = 1, what = o.what}
      end
    end
  end
  return byBin
end

local function probeSecs(game)
  local n = 0
  for _, ms in ipairs(kinds(game, "learn_skip")) do n = n + (ms.secs.probe_pause or 0) end
  return n
end

-- Laps per scale: from K0 the bins need ~8 search steps at 0.8 (K0 0.57 ->
-- real 1.225), fewer at 1.2 (-> 0.817); a bend's search step is at most 1.1 x
-- the limit it drove by, and the bins' interpolation (bin 2's bends at
-- 24-26 m/s lean on bin 3) slows it, so 12 laps (~300 s) at 0.8 and 10 at 1.2.
-- What the fake car shows: on the smoothed line it holds ~0.95 of its real
-- lateral ratio (the bends' curvature varies, and the exit's throttle at the
-- limit costs lateral grip), so the search ends with an abort once est passes
-- ~0.95-1.0 x real. With the abort at 0.5 m of line error alone the recovery
-- came too late at bin 2's R 70 m (~25 m/s): the line error grew to 1.5-1.9 m
-- and repeated losses followed at x1.0-1.2. learn's saturation abort (8 task
-- 4c: from 0.2 m while u * r stays 3 % under the demand) and vown's recovery
-- brake hold every abort's bend under ~0.9 m at x0.8-1.2 (the five-scale
-- sweep). DoD 5: slide episodes (an abort and the losses within EPISODE_S
-- after it, one bend) <= 1 per bin per 60 s, and each episode's line error
-- under 1.5 m (>= 1 m to the road edge), bins 2 and 3 alike.
for _, case in ipairs({{scale = 0.8, laps = 12}, {scale = 1.0, laps = 10}, {scale = 1.2, laps = 10}}) do
  T.test("grip drive: the limit search at the game's mu x " .. case.scale .. " -> est within 0.86-1.05 x real,"
    .. " one slide episode per bin per 60 s under 1.5 m, the pause holds, on the road, faster laps", function()
    local scale, real = case.scale, realLat(case.scale)
    local stop0, rebuilds, abortT, lat = nil, {}, {}, {}
    local rows, game, p, m = searchRun(scale, case.laps, searchProfile(G.K0), nil, nil, function(g, st, plan)
      if plan and plan.lat_err then lat[#lat + 1] = {t = g.t, e = abs(plan.lat_err)} end
      if plan and plan.mode == "drive" and st.lim and not stop0 then
        stop0 = {}
        for v = 0, 60 do stop0[v] = vown(g).debugLimits(v).stop end
      end
      if st.prof ~= g.lastProf then rebuilds[#rebuilds + 1], g.lastProf = g.t, st.prof end
      -- the limits by the searched profile, once a sim second while driving (the run's last is kept)
      if plan and plan.mode == "drive" and st.lim and g.frame % 60 == 0 then
        g.lastStop = {}
        for v = 0, 60 do g.lastStop[v] = vown(g).debugLimits(v) end
      end
    end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.eq(stops(game), "", "no off-road or lost-control stop")
    T.eq(#rows, case.laps, "every lap driven")
    T.eq(m.notDriveProbe, 0, "plan.probe only while driving")
    for i, r in ipairs(rows) do
      io.write(string.format("grip search mu x%.1f lap %d: %.2f s, est bin 2 %.3f bin 3 %.3f (real %.3f), probe %d,"
        .. " abort %d, loss %d\n", scale, i, r.t, r.e2, r.e3, real, r.probe, r.abort, r.loss))
    end
    -- the final estimate: not over 1.05 x real, not left under real / 1.1 * 0.95
    for i = 2, 3 do
      local _, e = binC(p, "ASPHALT", "lat", i)
      T.ok(e <= 1.05 * real, "bin " .. i .. " est " .. e .. " <= 1.05 x real " .. real)
      T.ok(e >= real / (1 + G.PROBE_STEP) * 0.95, "bin " .. i .. " est " .. e .. " >= real / 1.1 * 0.95")
    end
    T.ok(rows[#rows].t < rows[2].t, "faster laps: lap 2 " .. rows[2].t .. " -> " .. rows[#rows].t)
    -- the search only ever raised the lateral bins 1-3
    local lastProbe = {}
    for _, l in ipairs(kinds(game, "learn")) do
      if l.why == "probe" then
        T.ok(l.dir == "lat" and l.bin <= G.PROBE_MAX_BIN, "a search in lat bin <= 3: " .. l.dir .. " " .. l.bin)
        lastProbe[l.bin] = l
      elseif l.why == "probe_abort" and l.q == "est" then
        -- est back to the search's pre: the est before the bin's last search
        T.ok(lastProbe[l.bin] and abs(l.new - lastProbe[l.bin].old) < 1e-6,
          "the abort takes est back to " .. tostring(lastProbe[l.bin] and lastProbe[l.bin].old) .. ": " .. l.new)
        abortT[#abortT + 1] = l._t
      end
    end
    -- the falling estimate rebuilds the speed profile within 2 frames
    for _, t in ipairs(abortT) do
      local ok = false
      for _, rt in ipairs(rebuilds) do if rt >= t - 1e-9 and rt <= t + 2 / 60 + 1e-6 then ok = true end end
      T.ok(ok, "a rebuild within 2 frames of the abort at " .. t)
    end
    -- one slide episode per bin per 60 s; after an abort or a loss no search in that bin for 60 s
    local probes = {}
    for _, l in ipairs(kinds(game, "learn")) do if l.why == "probe" then probes[#probes + 1] = l end end
    local nEp = 0
    for bin, list in pairs(episodes(game)) do
      for i, ep in ipairs(list) do
        nEp = nEp + 1
        -- the episode's largest line error: from 1 s before it to EPISODE_S after its last event
        local maxE = 0
        for _, x in ipairs(lat) do if x.t >= ep.t - 1 and x.t <= ep.tEnd + EPISODE_S then maxE = max(maxE, x.e) end end
        io.write(string.format("grip search mu x%.1f bin %d episode at %.1f s: %s, line error up to %.2f m\n", scale,
          bin, ep.t, ep.what, maxE))
        if i > 1 then T.ok(ep.t - list[i - 1].t >= 60, "bin " .. bin .. ": episodes >= 60 s apart") end
        T.ok(maxE < 1.5, "bin " .. bin .. ": the episode's line error " .. maxE .. " < 1.5 m (>= 1 m to the edge)")
        for _, l in ipairs(probes) do
          T.ok(not (l.bin == bin and l._t > ep.t and l._t < ep.tEnd + G.PROBE_PAUSE_S - 1e-6),
            "bin " .. bin .. ": no search " .. (l._t - ep.tEnd) .. " s after its abort or loss")
        end
      end
    end
    io.write(string.format("grip search mu x%.1f: %d episodes, %.1f s of search bends held back by the pause, %d rebuilds\n",
      scale, nEp, probeSecs(game), #rebuilds))
    -- the search moves the lateral bins only: the stopping capability is where it began
    T.ok(stop0 and game.lastStop, "stopCap read")
    for v = 0, 60 do
      local l = game.lastStop[v]
      T.ok(l.stop <= stop0[v] + 1e-9, "stopCap at " .. v .. " m/s not raised: " .. stop0[v] .. " -> " .. l.stop)
      T.ok(l.brake <= l.stop + 1e-9, "debugLimits(" .. v .. ").brake <= .stop")
    end
  end)
end

T.test("grip drive: lateral est = ok = 0.82 x real, c 1 (cut too far) -> the search takes it back up, on the road",
  function()
    local real = realLat(1)
    local rows, game, p = searchRun(1, 3, searchProfile(0.82 * real))
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.eq(stops(game), "", "no off-road or lost-control stop")
    for i, r in ipairs(rows) do
      io.write(string.format("grip search over-cut lap %d: %.2f s, est bin 2 %.3f bin 3 %.3f (real %.3f), probe %d,"
        .. " abort %d, loss %d\n", i, r.t, r.e2, r.e3, real, r.probe, r.abort, r.loss))
    end
    for i = 2, 3 do
      local _, e = binC(p, "ASPHALT", "lat", i)
      T.ok(e >= real / (1 + G.PROBE_STEP) * 0.95, "bin " .. i .. " est " .. e .. " back over real / 1.1 * 0.95")
      T.ok(e <= 1.05 * real, "bin " .. i .. " est " .. e .. " <= 1.05 x real")
    end
  end)

-- vown's recovery (8 task 4c) on its own: an R 170 m bend at est = ok =
-- real, c 1, under the menu cap 0.95 (the plan at 0.95 x real, the fake car's
-- own limit; no search under a cap, so no generic trigger) never lifts; a
-- line loss told in the bend (vlearn's lastLoss stubbed, once) lifts from the
-- next frame with the recovery brake (throttle 0, brake >= RECOVER_BRAKE 0.1,
-- plan.recover 1) and holds while the demand is at RECOVER_DEMAND of the
-- limit: the brake takes the car under it in ~0.45 s (39 m/s, ~2.5 % of
-- speed), the line error is under 0.3 m, so it ends there, and by RECOVER_S
-- (1.5 s) at the latest; the throttle comes back and the run arrives.
-- On the centre line (0.3.6 line "centre", as searchRun's tests: this one
-- measures the recovery, written for the centre line): the full road's line through the bend with the
-- 8.2 tracking holds the car on it (lat_err ~0.02 m, not ~0.19 m outside),
-- so the demand share starts at 0.924 instead of 0.930 and the brake takes
-- it under RECOVER_DEMAND after 0.28 s (a clean crossing, 37.5 m/s): the
-- recovery acts the same, only the margin above the share is the line's.
T.test("grip drive: a line loss in a bend at the limit -> the recovery lifts and brakes, then ends by RECOVER_S",
  function()
    local real = realLat(1)
    local pts, total = track({{len = 150}, {r = 170, deg = 90}, {len = 200}})
    local game = newGame()
    start(game, pts, total, searchProfile(real), 'line = "centre"', 0.95)
    local vl = rawget(game.venv, "fearless_vlearn")
    local lastLoss, told = vl.lastLoss, nil
    local rec, before, liftThr, liftBrk, after = {}, 0, 0, 1, 0
    drive(game, 60, function(g, st, plan)
      if not plan or plan.mode ~= "drive" then return end
      local ev = rawget(g.venv, "electrics").values
      local thr, brk = ev.throttle or 0, ev.brake or 0
      if plan.recover == 1 then
        -- a write takes effect in the next frame: the lift's first frame still shows the last pedals
        if rec.t0 then liftThr, liftBrk = max(liftThr, thr), min(liftBrk, brk) else rec.t0 = g.t end
        rec.t1 = g.t
      elseif rec.t1 then
        after = max(after, thr)
      end
      if plan.probe == 1 then before = before + 1 end
      if not told then
        if plan.recover == 1 then before = before + 1 end
        -- in the bend at the limit, with throttle: tell one line loss
        if plan.lim == "curve" and thr > 0.05 and g.car.y > 150 + 30 then
          told = g.t
          vl.lastLoss = function(runId)
            local n = lastLoss(runId)
            if n then return n, "loss", "line", told end
            return 0, "loss", "line", told
          end
        end
      end
    end)
    vl.lastLoss = lastLoss
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.eq(stops(game), "", "no off-road or lost-control stop")
    T.eq(before, 0, "no search and no lift before the loss")
    T.ok(told and rec.t0, "the loss was told and the car lifted")
    T.ok(rec.t0 - told <= 2 / 60 + 1e-6, "the lift starts within 2 frames: " .. tostring(rec.t0 and rec.t0 - told))
    T.eq(liftThr, 0, "throttle 0 while recovering")
    T.ok(liftBrk >= 0.1 - 1e-6, "the recovery brake (>= 0.1) while recovering: " .. liftBrk)
    local dur = rec.t1 - rec.t0
    T.ok(dur > 0.3, "the lift holds while at the limit: " .. dur .. " s")
    T.ok(dur <= 1.5 + 2 / 60 + 1e-6, "the lift ends by RECOVER_S at the limit: " .. dur .. " s")
    T.ok(after > 0.05, "the throttle comes back after the lift: " .. after)
    io.write(string.format("grip recovery: lift %.2f s from %.2f s after the loss, brake >= %.2f, throttle after %.2f\n",
      dur, rec.t0 - told, liftBrk, after))
  end)

T.test("grip drive: a menu cap 0.90 -> no limit search (no probe event, plan.probe 0)", function()
  local probeF = 0
  local rows, game = searchRun(1, 2, searchProfile(G.K0), 0.9, nil, function(_, _, plan)
    if plan and plan.probe == 1 then probeF = probeF + 1 end
  end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(#rows, 2, "two laps")
  T.eq(probeF, 0, "plan.probe never 1")
  for _, l in ipairs(kinds(game, "learn")) do T.ok(l.why ~= "probe", "no probe event") end
end)

T.test("grip drive: a bend at 50+ m/s (bins 4-5) never searches; their est stays <= bin 3's", function()
  -- the fast car: an R 450 m bend at ~55 m/s with est 0.75 x real (the curve
  -- limit binds: at 0.9 x real the path window's reach limits ~62 m/s first)
  local real = realLat(1)
  local k = 0.75 * real
  local pts, total = track({{len = 1200}, {r = 450, deg = 60}, {len = 300}})
  local game = newGame(FC.FAST)
  start(game, pts, total, searchProfile(k))
  local fast, fastProbe = 0, 0
  drive(game, 120, function(g, st, plan)
    liveProfile(g, st, plan)
    if plan and plan.mode == "drive" and FC.speed(g.car) >= 50 and plan.lim == "curve" then
      fast = fast + 1
      if plan.probe == 1 then fastProbe = fastProbe + 1 end
    end
  end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(stops(game), "", "no off-road or lost-control stop")
  T.ok(fast > 60, "over 1 s in the bend at >= 50 m/s, curve-limited: " .. fast .. " frames")
  T.eq(fastProbe, 0, "plan.probe 0 at >= 50 m/s")
  for _, l in ipairs(kinds(game, "learn")) do
    T.ok(not (l.why == "probe" and l.bin >= 4), "no search in bin " .. tostring(l.bin))
  end
  local p = game.liveProfile
  local _, e3 = binC(p, "ASPHALT", "lat", 3)
  local _, e4 = binC(p, "ASPHALT", "lat", 4)
  local _, e5 = binC(p, "ASPHALT", "lat", 5)
  T.ok(e4 <= e3 + 1e-9 and e5 <= e3 + 1e-9, "bins 4-5 " .. e4 .. " " .. e5 .. " <= bin 3 " .. e3)
  io.write(string.format("grip search 50+: %d frames curve-limited at >= 50 m/s, est bins 3-5 %.3f %.3f %.3f\n",
    fast, e3, e4, e5))
end)

return {}
