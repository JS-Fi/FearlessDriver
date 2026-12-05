-- The scan's timing and budget of 0.3.4 (docs/v0.3.4-topspeed-plan.md 3.2-3.4,
-- 5): the revisit bound tRev at several frame rates on fearless_vobstacle
-- with a stub car and caster, the ray budget that shortens the reach, the
-- frame time estimate, the own AI's radar vMax (stale data never raises it)
-- and, on the GE harness, an obstacle 1.2 km ahead at 111 m/s and the budget
-- at 20 fps with the fast car.
local T = require("testlib")
local E = require("env")
local FC = require("fake_car")
local R = require("fake_rays")
local W = require("fake_world")
local O = require("fearless/obstacle")
local P = require("fearless/path")
local EV = require("fearless/evade")

local H = require("ge_drive")
local main, vown, geState, newGame, step, stepUntil, events, trail, startOwn, screenHas =
  H.main, H.vown, H.geState, H.newGame, H.step, H.stepUntil, H.events, H.trail, H.startOwn, H.screenHas

local abs, max, min, floor, cos, sin = math.abs, math.max, math.min, math.floor, math.cos, math.sin

local A_HARD = 0.8 * 0.95 * 9.81 -- vown's emergency() on asphalt
-- the own AI's radar vMax plans with control OBS_STOP_SHARE of it (0.4.5 PF fix 1b)
local A_RADAR = require("fearless/control").OBS_STOP_SHARE * A_HARD
local BUDGET = 200                -- vobstacle SCAN_BUDGET
local GAP = 5                     -- vown OBSTACLE_GAP

local function vec3(x, y, z) return {x = x, y = y, z = z} end

-- A straight road along +x from x0 for len m (points every 5 m).
local function road(x0, len)
  local pts = {}
  for i = 0, floor(len / 5) do pts[#pts + 1] = {x = x0 + 5 * i, y = 0, z = 0, hw = 3.5} end
  return P.build(pts)
end

-- fearless_vobstacle in a vehicle env with a stub car (front 2 m ahead of
-- its position, along +x at speed v) and a caster that records the chord
-- rays (surface rays point straight down) of the current frame.
local function newScan()
  local car = {x = 0, v = 0}
  local frame = {rays = 0, chords = {}}
  local o = {}
  function o:getFrontPosition() return vec3(car.x + 2, 0, 0) end
  function o:getPosition() return vec3(car.x, 0, 0) end
  function o:getDirectionVector() return vec3(1, 0, 0) end
  function o:getVelocity() return vec3(car.v, 0, 0) end
  function o:getInitialWidth() return 1.9 end
  function o:getInitialLength() return 4.5 end
  function o:castRayStatic(origin, dir, len)
    if dir.z ~= -1 then
      frame.rays = frame.rays + 1
      frame.chords[#frame.chords + 1] = {origin.x, origin.x + dir.x * len}
      return len
    end
    return 2 -- the surface ray finds the road at navZ (a miss would cast no chords, 0.4.3)
  end
  local env = E.newEnv({obj = o, vec3 = vec3})
  local M = E.loadExtension(env, E.VEHICLE_DIR, "fearless_vobstacle")
  local msgs = {}
  local c = {live = true, simDt = 1 / 60, realDt = 1 / 60,
    send = function(kind, _, fields) msgs[#msgs + 1] = {kind = kind, f = fields} end,
    sendError = function() end}
  return M, c, car, frame, msgs
end

local function scanMsg(msgs)
  for i = #msgs, 1, -1 do
    if msgs[i].kind == "scan" then return msgs[i].f end
  end
  return nil
end

-- Drives the stub car for `seconds` at fps (speed(t) m/s) and checks every 5 m
-- road point inside the frame's reach: scanned again within limits().tRev,
-- first scanned within tRev of the frame it entered the reach. newWindow(t,
-- frame) -> true replaces the window (it starts 20-37 m behind the car, so
-- the window's s differs from the old one). Returns the measurements.
local function sweepRun(fps, seconds, speed, newWindow)
  local M, c, car, frame = newScan()
  local dt = 1 / fps
  c.simDt, c.realDt = dt, dt
  car.v = speed(0)
  local x0 = -20
  M.begin("r", road(x0, 3000), {})
  local last, enter = {}, {}
  local out = {gap = 0, tRev = 0, rays = 0, reach = 0, cap = math.huge, frames = 0, windows = 0, bad = nil}
  local n = floor(seconds * fps + 0.5)
  for i = 1, n do
    local t = i * dt
    car.v = speed(t)
    car.x = car.x + car.v * dt
    if newWindow and newWindow(t, i) then
      x0 = car.x - 20 - 17 * ((i * 7) % 11) / 11
      M.setPath("r", road(x0, 3000))
      out.windows = out.windows + 1
    end
    frame.rays, frame.chords = 0, {}
    M.tick("r", c, A_HARD)
    -- frame time estimate from 1/30 s to the real one: the first second may cut slices
    if i == fps then out.cutWarm = M.debugState().stats.sliceCut end
    local lim = M.limits("r")
    local now = M.debugState().clock
    local front = car.x + 2
    local reach = O.reach(car.v, A_HARD, lim.tConfirm, lim.reach)
    out.rays, out.frames = max(out.rays, frame.rays), out.frames + 1
    out.tRev, out.reach, out.cap = max(out.tRev, lim.tRev), max(out.reach, reach), min(out.cap, lim.reach)
    for g = 5 * math.ceil(front / 5), front + reach, 5 do
      if not enter[g] then enter[g] = now end
      local hit = false
      for _, ch in ipairs(frame.chords) do
        if g >= ch[1] - 1e-6 and g <= ch[2] + 1e-6 then hit = true break end
      end
      local ref = last[g] or enter[g]
      local gap = now - ref
      if hit then
        out.gap = max(out.gap, gap)
        last[g] = now
        gap = 0
      end
      if gap > lim.tRev + 1e-9 and not out.bad then
        out.bad = string.format("point %.0f m (%.0f m ahead) waited %.3f s > tRev %.3f s at t %.2f",
          g, g - front, gap, lim.tRev, t)
      end
    end
  end
  out.lim = M.limits("r")
  out.state = M.debugState()
  return out
end

local function constant(v) return function() return v end end
local function accelerating(t) return min(111, 60 + 10 * t) end
local function every(period)
  local nextT = period
  return function(t)
    if t + 1e-9 >= nextT then nextT = nextT + period return true end
    return false
  end
end
-- Irregular window times: 0.13-0.71 s apart.
local function irregular()
  local nextT, k = 0.2, 0
  return function(t)
    if t + 1e-9 < nextT then return false end
    k = k + 1
    nextT = nextT + 0.13 + 0.58 * ((k * 37) % 17) / 17
    return true
  end
end

for _, fps in ipairs({24, 50, 60, 68}) do
  T.test("radar: at " .. fps .. " fps every road point in the reach is scanned again within tRev", function()
    local cases = {
      {name = "111 m/s, windows every 0.5 s", speed = constant(111), win = every(0.5)},
      {name = "60->111 m/s, windows every 0.5 s", speed = accelerating, win = every(0.5)},
      {name = "111 m/s, irregular windows", speed = constant(111), win = irregular()},
      {name = "60->111 m/s, irregular windows", speed = accelerating, win = irregular()},
    }
    for _, cs in ipairs(cases) do
      local r = sweepRun(fps, 6, cs.speed, cs.win)
      local bound = max(2 / fps, 0.25 + 1 / fps)
      print(string.format("radar %d fps, %s: revisit max %.3f s (tRev %.3f s, bound %.3f s), rays/frame max %d,"
        .. " reach max %.0f m, cap min %.0f m, %d windows, t_rev_max %.3f s", fps, cs.name, r.gap, r.lim.tRev,
        bound, r.rays, r.reach, r.cap, r.windows, r.state.stats.tRevMax or -1))
      T.eq(r.bad, nil, cs.name)
      T.ok(r.gap <= r.lim.tRev + 1e-9, cs.name .. ": revisit " .. r.gap)
      T.near(r.lim.tRev, bound, 1e-9, "tRev = max(2 dt, 1 / FAR_HZ + dt)")
      T.ok(r.rays <= BUDGET, cs.name .. ": rays per frame " .. r.rays)
      T.ok(r.windows >= 8, "windows replaced: " .. r.windows)
      T.eq(r.state.stats.sliceCut - r.cutWarm, 0, "no slice cut at a steady frame rate after the first second")
      T.ok(r.state.stats.tRevMax <= r.lim.tRev + 1e-9, "the measured sweep is within the bound")
      T.near(r.state.tr.window, O.confirmWindow(r.lim.tRev), 1e-12, "tracker window")
      T.near(r.state.tr.expire, max(1, O.confirmTime(r.lim.tRev)), 1e-12, "tracker expiry")
    end
  end)
end

-- docs/v0.3.4-topspeed-plan.md 3.3: a window change just before the sweep
-- reaches the far end must not restart it (the old cursor reset left the
-- far end unscanned for another sweep).
T.test("radar: a window change just before the far end does not stretch the revisit interval", function()
  for _, fps in ipairs({24, 60}) do
    local M, c, car, frame = newScan()
    c.simDt, c.realDt = 1 / fps, 1 / fps
    car.v = 111
    M.begin("r", road(-20, 3000), {})
    local last, gapMax, cuts = {}, 0, 0
    for i = 1, 5 * fps do
      car.x = car.x + 111 / fps
      local st = M.debugState()
      local farLen = O.reach(111, A_HARD, O.confirmTime(st.tRev), st.reachCap) - 60
      if i > fps and st.cursor < farLen and st.cursor + farLen * 4 * 1.05 / fps >= farLen then
        M.setPath("r", road(car.x - 20 - (i % 7), 3000))
        cuts = cuts + 1
      end
      frame.rays, frame.chords = 0, {}
      M.tick("r", c, A_HARD)
      local now, front = M.debugState().clock, car.x + 2
      local reach = O.reach(111, A_HARD, M.limits("r").tConfirm, M.limits("r").reach)
      for g = 5 * math.ceil(front / 5), front + reach, 5 do
        for _, ch in ipairs(frame.chords) do
          if g >= ch[1] - 1e-6 and g <= ch[2] + 1e-6 then
            if last[g] then gapMax = max(gapMax, now - last[g]) end
            last[g] = now
            break
          end
        end
      end
    end
    local tRev = M.limits("r").tRev
    print(string.format("radar %d fps: %d window changes one frame before the sweep's end, revisit max %.3f s"
      .. " (tRev %.3f s)", fps, cuts, gapMax, tRev))
    T.ok(cuts >= 10, "changes at the sweep's end: " .. cuts)
    T.ok(gapMax <= tRev + 1e-9, "revisit " .. gapMax .. " <= " .. tRev)
  end
end)

-- The reach cap and the radar vMax for frame rate fps at speed v (the
-- module's steady state after 2 s).
local function steady(fps, v)
  local M, c, car = newScan()
  c.simDt, c.realDt = 1 / fps, 1 / fps
  car.v = v
  M.begin("r", road(-20, 3000), {})
  for _ = 1, 2 * fps do
    car.x = car.x + v / fps
    M.tick("r", c, A_HARD)
  end
  local lim = M.limits("r")
  return lim, O.maxSpeed(A_HARD, lim.tConfirm, GAP, lim.reach), M
end

T.test("radar: the ray budget shortens the reach and the radar vMax at low frame rates", function()
  local need = O.reach(111, A_HARD, O.confirmTime(0.25 + 1 / 60))
  local rows = {}
  for _, fps in ipairs({15, 20, 24, 50, 60, 68}) do
    local lim, vMax = steady(fps, 111)
    rows[#rows + 1] = string.format("%d fps: cap %.0f m, tConfirm %.3f s, vMax %.1f m/s", fps, lim.reach,
      lim.tConfirm, vMax)
    if fps <= 24 then
      T.ok(lim.reach < O.reach(111, A_HARD, lim.tConfirm), fps .. " fps: the cap is below the braking need")
      T.ok(vMax < 111, fps .. " fps: the radar vMax falls below 111 m/s: " .. vMax)
    end
    if fps >= 60 then T.ok(vMax >= 111, fps .. " fps: 111 m/s allowed: " .. vMax) end
  end
  print("radar budget at 111 m/s on asphalt (braking need " .. floor(need + 0.5) .. " m): "
    .. table.concat(rows, "; "))
  local l15, v15 = steady(15, 111)
  local l60, v60 = steady(60, 111)
  T.ok(l15.reach < l60.reach and v15 < v60, "a lower frame rate: a shorter reach and a lower vMax")
  -- statistics: budget_frames counts the frames the cap bound
  local _, _, M = steady(20, 111)
  local msgs = {}
  M.finish("r", {send = function(kind, _, f) msgs[#msgs + 1] = {kind = kind, f = f} end})
  local scan = scanMsg(msgs)
  T.ok(scan and scan.budget_frames == 40, "every 20 fps frame is budget bound: " .. tostring(scan and scan.budget_frames))
  T.ok(scan.reach_cap_min and scan.reach_cap_min < 500, "reach_cap_min " .. tostring(scan.reach_cap_min))
  T.eq(scan.reach_max, scan.reach_cap_min, "the reach is the cap")
  T.ok(scan.t_rev_max and scan.t_rev_max <= 0.3 + 1e-6, "t_rev_max " .. tostring(scan.t_rev_max))
  T.ok(scan.far_rays_s and scan.far_rays_s > 0, "far_rays_s")
  T.eq(scan.slice_cut, 0)
end)

-- Codex review of 0.3.4: the estimate must follow a sustained frame rate fall
-- within a few frames (the reach, tConfirm and the radar vMax with it), yet
-- not move for one hitch.
T.test("radar: one 0.1 s hitch keeps the radar vMax; a sustained 20 fps lowers it and covers the revisits within 0.25 s", function()
  local M, c, car, frame = newScan()
  car.v = 111
  M.begin("r", road(-20, 9000), {})
  -- Road points (5 m grid) in the frame's reach: the clock of the latest
  -- chord over each, or of its entering the reach (it may leave as the reach
  -- shrinks). gap: the longest wait of a point in the reach, scanned or not.
  local last, inReach = {}, {}
  local function tick(dt)
    c.simDt, c.realDt = dt, dt
    car.x = car.x + car.v * dt
    frame.rays, frame.chords = 0, {}
    M.tick("r", c, A_HARD)
    local lim, now, gap = M.limits("r"), M.debugState().clock, 0
    local front = car.x + 2
    local reach = O.reach(car.v, A_HARD, lim.tConfirm, lim.reach)
    local now5 = {}
    for g = 5 * math.ceil(front / 5), front + reach, 5 do
      now5[g] = true
      if not inReach[g] then last[g] = now end
      local hit = false
      for _, ch in ipairs(frame.chords) do
        if g >= ch[1] - 1e-6 and g <= ch[2] + 1e-6 then hit = true break end
      end
      gap = max(gap, now - last[g])
      if hit then last[g] = now end
    end
    inReach = now5
    return lim, O.maxSpeed(A_HARD, lim.tConfirm, GAP, lim.reach), frame.rays, gap
  end
  for _ = 1, 120 do tick(1 / 60) end
  local _, before = tick(1 / 60)
  local _, _, hitchRays = tick(0.1)
  local worst = 0
  for _ = 1, 90 do
    local _, v = tick(1 / 60)
    worst = max(worst, before - v)
  end
  print(string.format("radar hitch: vMax %.1f m/s, after a 0.1 s frame at most %.2f m/s lower, the hitch frame %d rays,"
    .. " %d slice cut(s)", before, worst, hitchRays, M.debugState().stats.sliceCut))
  T.ok(worst <= 0.5, "a single hitch lowers the radar vMax by at most RADAR_DOWN: " .. worst)
  T.ok(hitchRays <= BUDGET, "the hitch frame stays within the budget: " .. hitchRays)
  T.ok(M.debugState().stats.sliceCut >= 1, "the hitch frame's slice was cut and counted")
  local target, vTarget = steady(20, 111)
  local t, reached, bad, gapMax = 0, nil, nil, 0
  while t < 2 do
    local lim, v, rays, gap = tick(1 / 20)
    t = t + 1 / 20
    T.ok(rays <= BUDGET, "rays per frame at 20 fps: " .. rays)
    if not reached and v <= vTarget + 0.5 and lim.tRev >= target.tRev - 1e-9 then reached = t end
    if t > 0.25 + 1e-9 then
      gapMax = max(gapMax, gap)
      if not bad and (gap > lim.tRev + 1e-9 or v > vTarget + 0.5) then
        bad = string.format("t %.2f: revisit %.3f s, tRev %.3f s, vMax %.1f m/s", t, gap, lim.tRev, v)
      end
    end
  end
  print(string.format("radar 60 -> 20 fps: vMax %.1f -> %.1f m/s (the steady 20 fps one) after %.2f s, revisits after 0.25 s"
    .. " at most %.3f s (tRev %.3f s)", before, vTarget, reached or -1, gapMax, target.tRev))
  T.ok(reached and reached <= 0.25, "the 20 fps tRev and radar vMax within 0.25 s: " .. tostring(reached))
  T.eq(bad, nil, "from 0.25 s on: revisits within tRev, the vMax within the 20 fps one")
end)

T.test("radar: limits() is nil without a run or with scanning off; failed after a scan error", function()
  local M, c = newScan()
  T.eq(M.limits("r"), nil, "no run")
  M.begin("r", road(-20, 500), {enabled = false})
  T.eq(M.limits("r"), nil, "off by option")
  M.begin("r", road(-20, 500), {})
  local lim = M.limits("r")
  T.ok(lim and lim.scanned == false and lim.failed == false, "before any frame: not scanned")
  T.near(lim.tRev, 0.25 + 1 / 30, 1e-12, "the default frame time 1/30 s")
  M.tick("r", c, A_HARD)
  T.eq(M.limits("r").scanned, true, "scanned in a live frame")
  T.eq(M.limits("other"), nil, "another run")
  M.tick("r", {live = false, simDt = 0, realDt = 1 / 60}, A_HARD)
  T.eq(M.limits("r").scanned, true, "a paused frame keeps it")
  M.debugState().cast = function() error("boom") end
  M.tick("r", c, A_HARD)
  lim = M.limits("r")
  T.ok(lim.failed and not lim.scanned, "failed, not scanned")
end)

-- docs/v0.3.4-topspeed-plan.md 3.4: stale data never raises the speed.
T.test("radar: a live frame without a scan does not raise the own AI's radar vMax", function()
  local game = newGame({segments = {{len = 2000}}})
  startOwn(game)
  for _ = 1, 60 do step(game) end
  local ob = rawget(game.venv, "fearless_vobstacle")
  local st = vown(game).debugState()
  local v0 = st.radarV
  T.ok(v0 and v0 > 0, "a radar vMax: " .. tostring(v0))
  local real = ob.limits
  local scanned = false
  ob.limits = function(id)
    local lim = real(id)
    if lim then lim.reach, lim.scanned = O.REACH_MAX, scanned end
    return lim
  end
  for _ = 1, 30 do
    step(game)
    T.ok(vown(game).debugState().radarV <= v0, "not raised by a stale frame")
  end
  scanned = true
  step(game)
  local v1 = vown(game).debugState().radarV
  T.ok(v1 > v0 + 2, "a scanned frame raises it: " .. v0 .. " -> " .. v1)
  -- falls are taken even from a stale frame
  scanned = false
  ob.limits = function(id)
    local lim = real(id)
    if lim then lim.reach, lim.scanned = 200, false end
    return lim
  end
  step(game)
  T.near(vown(game).debugState().radarV, O.maxSpeed(A_RADAR, real(main(game).getState().run_id).tConfirm, GAP, 200),
    1e-6, "a fall applies at once")
  ob.limits = real
end)

T.test("radar: one 0.1 s frame at 60 fps leaves the own AI's radar vMax (no profile rebuild for it)", function()
  local game = newGame({segments = {{len = 4000}}, car = FC.FAST})
  local hitch = false
  game.frameDt = function()
    if hitch then hitch = false return 0.1 end
    return W.FRAME_DT
  end
  startOwn(game)
  T.ok(stepUntil(game, function(g) return FC.speed(g.car) > 80 end, 60 * 30), "at speed: " .. trail(game))
  local v0 = vown(game).debugState().radarV
  hitch = true
  local changed = 0
  for _ = 1, 90 do
    step(game)
    if vown(game).debugState().radarV ~= v0 then changed = changed + 1 end
  end
  T.eq(geState(game), "driving", "still driving: " .. trail(game))
  T.eq(changed, 0, "the radar vMax stays " .. v0)
end)

-- The car's body (fake_car.lua: FC.OVERHANG beyond each axle).
local function carQuad(car)
  local p = car.p
  local front = p.wheelbase * (1 - p.frontWeight) + FC.OVERHANG
  local rear = p.wheelbase * p.frontWeight + FC.OVERHANG
  return EV.corners(car.x, car.y, cos(car.th), sin(car.th), front, rear, (p.track + 0.25) / 2)
end

local function frontY(car)
  return car.y + sin(car.th) * (car.p.wheelbase * (1 - car.p.frontWeight) + FC.OVERHANG)
end

-- DoD (a) of task 3: an obstacle 1 200 m ahead at 111 m/s.
T.test("radar: FC.FAST at 111 m/s, a box across the road 1.2 km ahead -> stops and parks without contact", function()
  local BOX_Y = 1300
  local world = R.newWorld()
  R.addBox(world, {min = {x = -5, y = BOX_Y, z = 0}, max = {x = 5, y = BOX_Y + 1, z = 1}})
  local game = newGame({segments = {{len = 4000}},
    car = {powerAccel = FC.FAST.powerAccel, drag = FC.FAST.drag, speed = 111, world = world}})
  startOwn(game)
  local minGap, vAt1200, vConf, peakDecel, vPrev, hardFrames, planA = math.huge, nil, nil, 0, FC.speed(game.car), 0, 0
  stepUntil(game, function(g)
    local car = g.car
    local y = -math.huge
    for _, q in ipairs(carQuad(car)) do y = max(y, q.y) end
    minGap = min(minGap, BOX_Y - y)
    local v = FC.speed(car)
    if not vAt1200 and BOX_Y - frontY(car) <= 1200 then vAt1200 = v end
    if v > 30 then
      local d = (vPrev - v) / W.FRAME_DT
      peakDecel = max(peakDecel, d)
      if d > A_HARD then hardFrames = hardFrames + 1 end
      local st = vown(g) and vown(g).debugState()
      if st and st.obsStopS and not vConf then vConf = vPrev end
      if st and st.obsStopS and st.prof then
        for _, a in ipairs(st.prof.a) do planA = min(planA, a) end
      end
    end
    vPrev = v
    return geState(g) == "parked" or geState(g) == "manual"
  end, 60 * 60)
  local conf
  for _, e in ipairs(events(game, "obstacle")) do
    if e.rec.phase == "confirmed" then conf = conf or e end
  end
  local stopGap = BOX_Y - frontY(game.car)
  print(string.format("radar 1.2 km: %.1f m/s at 1 200 m, %.1f m/s when confirmed %.0f m ahead, peak deceleration over 30 m/s %.2f m/s^2 (%d frames over"
    .. " the emergency %.2f, the plan's hardest %.2f),"
    .. " min corner gap %.2f m, the front stopped %.2f m before the box", vAt1200 or -1, vConf or -1, conf and conf.rec.d or -1,
    peakDecel, hardFrames, A_HARD, planA, minGap, stopGap))
  -- the reach is sized with the normal braking (clamped by the cap), so the
  -- stop may start before 1 200 m: the speed counts where it was confirmed
  T.ok(vConf and vConf >= 110, "at >= 110 m/s when confirmed: " .. tostring(vConf))
  T.ok(conf and conf.rec.d >= 1150, "confirmed about 1 200 m ahead: " .. tostring(conf and conf.rec.d))
  T.eq(geState(game), "parked", "parked: " .. trail(game))
  local parked
  for _, m in ipairs(game.msgs) do
    if m.kind == "parked" then parked = m.reason end
  end
  T.eq(parked, "obstacle", "parked for the obstacle: " .. trail(game))
  T.ok(minGap > 0, "no contact: " .. minGap)
  T.ok(conf and conf.rec.d > 800, "confirmed far ahead")
  T.ok(screenHas(game, "obstacle on the road"), "notice: " .. trail(game))
end)

-- A scan that fails while FC.FAST drives at `speed` m/s (a box across the
-- road at boxY, or none): failAt(game, st, lim) -> true breaks the ray cast.
-- Returns the measurements; the stop must stay within what the scan had
-- seen (docs/v0.3.4-topspeed-plan.md 3.4).
local function failRun(speed, boxY, failAt)
  local world = R.newWorld()
  if boxY then R.addBox(world, {min = {x = -5, y = boxY, z = 0}, max = {x = 5, y = boxY + 1, z = 1}}) end
  local game = newGame({segments = {{len = 6000}},
    car = {powerAccel = FC.FAST.powerAccel, drag = FC.FAST.drag, speed = speed, world = world}})
  startOwn(game)
  local ob = rawget(game.venv, "fearless_vobstacle")
  local runId = main(game).getState().run_id
  local out = {minGap = math.huge}
  local lastReach
  stepUntil(game, function(g)
    local car = g.car
    if boxY then
      local y = -math.huge
      for _, q in ipairs(carQuad(car)) do y = max(y, q.y) end
      out.minGap = min(out.minGap, boxY - y)
    end
    local lim = ob.limits(runId)
    if not out.failY then
      if lim and lim.scanned then lastReach = lim.reach end
      local st = vown(g) and vown(g).debugState()
      if st and failAt(g, st, lim) then
        out.failY, out.v, out.reach, out.boxD = frontY(car), FC.speed(car), lastReach, boxY and boxY - frontY(car)
        g.car.cast = function() return nil end
      end
    end
    return geState(g) == "parked" or geState(g) == "manual"
  end, 60 * 120)
  out.travel = out.failY and frontY(game.car) - out.failY
  return game, out
end

local function stoppingReason(game)
  for _, m in ipairs(game.msgs) do
    if m.kind == "stopping" then return m.reason end
  end
  return nil
end

-- Codex review of 0.3.4: the confirmed obstacle's stop must outlive the scan
-- (it was dropped, and the scan_failed stop braked half as hard as normal).
T.test("radar: the scan fails at ~48 m/s with a box confirmed ~300 m ahead -> stops before it without contact", function()
  local BOX_Y = 1500
  local game, out = failRun(47.7, BOX_Y, function(g, st)
    return st.obsStopS ~= nil and BOX_Y - frontY(g.car) <= 300
  end)
  print(string.format("radar scan failure with a box: %.1f m/s, the box %.0f m ahead, the front stopped %.1f m"
    .. " before it (min corner gap %.2f m)", out.v or -1, out.boxD or -1, BOX_Y - frontY(game.car), out.minGap))
  T.ok(out.failY and out.v > 40, "failed at speed: " .. tostring(out.v))
  T.ok(out.boxD and out.boxD > 250, "the box well ahead: " .. tostring(out.boxD))
  T.eq(geState(game), "parked", "parked: " .. trail(game))
  T.eq(stoppingReason(game), "scan_failed", "the stop's reason: " .. trail(game))
  T.ok(screenHas(game, "obstacle scan failed, stopping"), "the notice: " .. trail(game))
  T.ok(out.minGap > 0, "no contact: " .. out.minGap)
  T.ok(BOX_Y - frontY(game.car) >= GAP - 1, "stopped about the gap before the box: " .. (BOX_Y - frontY(game.car)))
end)

T.test("radar: the scan fails at 111 m/s on an empty road -> stops within the last scanned reach", function()
  local game, out = failRun(111, nil, function(g) return g.car.y > 800 and FC.speed(g.car) >= 110 end)
  print(string.format("radar scan failure at %.1f m/s: stopped %.0f m on, the last scanned reach %.0f m",
    out.v or -1, out.travel or -1, out.reach or -1))
  T.ok(out.failY and out.v >= 110, "failed at speed: " .. tostring(out.v))
  T.eq(geState(game), "parked", "parked: " .. trail(game))
  T.eq(stoppingReason(game), "scan_failed", "the stop's reason: " .. trail(game))
  T.ok(out.reach and out.travel <= out.reach - GAP + 1, "about the gap within the reach: " .. tostring(out.travel) .. " m of "
    .. tostring(out.reach))
end)

-- DoD (c) of task 3 on the GE harness: at 20 fps the budget's reach binds the
-- fast car's speed.
T.test("radar: FC.FAST at 20 fps on a long straight -> plan.lim reach and the speed within the radar vMax", function()
  local game = newGame({segments = {{len = 5000}}, car = FC.FAST})
  game.frameDt = function() return 1 / 20 end
  startOwn(game)
  local ob = rawget(game.venv, "fearless_vobstacle")
  local runId = main(game).getState().run_id
  local over, vTop, capTop, reachFrames = -math.huge, 0, nil, 0
  stepUntil(game, function(g)
    local v, lim = FC.speed(g.car), ob.limits(runId)
    if lim then
      local cap = O.maxSpeed(A_RADAR, lim.tConfirm, GAP, lim.reach)
      over = max(over, v - cap)
      if v > vTop then vTop, capTop = v, cap end
    end
    local plan = vown(g) and vown(g).plan()
    if plan and plan.mode == "drive" and plan.lim == "reach" then reachFrames = reachFrames + 1 end
    return g.car.y > 3500 or geState(g) ~= "driving"
  end, 20 * 120)
  print(string.format("radar 20 fps, FC.FAST: top %.1f m/s, radar vMax there %.1f m/s, over by at most %.2f m/s,"
    .. " %d frames plan.lim reach", vTop, capTop or -1, over, reachFrames))
  T.eq(geState(game), "driving", "still driving: " .. trail(game))
  T.ok(capTop and capTop < 100, "the budget lowers the radar vMax: " .. tostring(capTop))
  T.ok(over <= 0.5, "within the radar vMax: " .. over)
  T.ok(vTop >= capTop - 3, "the radar vMax binds: " .. vTop)
  T.ok(reachFrames > 20, "plan.lim reach: " .. reachFrames)
end)
