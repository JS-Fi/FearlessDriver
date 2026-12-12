-- fearless_vlearn: the car side of the grip-learning observations
-- (docs/v0.3.5-grip-plan.md 3.2-3.4, 8 task 2). The only place that reads the
-- game for fearless/learn: the wheels' contact material and load, the slope,
-- the damage and the gearbox. The back-ends call it from their tick with what
-- only they know (fearless_vown: demand, limit, slide, line error, ABS;
-- fearless_vgame: nothing) and it sends what learn completes:
--   learn_obs  {what = "steady" | "loss" | "probe_abort" | "slide" |
--              "slide_credit", ...}: one observation (c.send owns `kind`;
--              slide_credit: an ok loose slide's gate values, 0.4.7)
--   learn_skip {secs = {reason = s}, src}: the skipped seconds every SKIP_EVERY_S
--              (sim time) and at the end of the run; probe_pause = the seconds
--              of steady periods whose limit search a bin's pause held back;
--              credit_<why> = the count of slide credits not given and why,
--              bridge_empty = of bridged loose steadies on a bin without data
--   learn      {surf, dir, bin, q, old, new, why, src}: one change of the
--              run's profile (fearless/grip, 8 task 3; plan 4; why "probe" /
--              "probe_abort" for the limit search, 8 task 4; "path_low" /
--              "power_slide" for an own lateral loss where the line asked
--              little lateral grip, 0.4.3 A1a: the loss's learn_obs carries
--              aPath and power)
-- The back-ends pass the run's profile (r.profile, changed in place: the
-- task 1 profile message carries it to GE) and r.profileFrozen (damage: only
-- losses act). The game's friction estimate (getStaticFrictionCoef) goes
-- with every observation, so its ratio k = a / (mu * g) uses its own mu.
-- The run's limit-search state (fearless/grip newProbeRun: the est before an
-- open search, the pauses) and its sim time (the sum of the steps) live here,
-- reset with the run; vown tells whether its bend may search (info.probeOk)
-- and reads back whether the lateral bin under the car searches (plan.probe)
-- and the run's last own lateral grip loss or search abort (M.lastLoss: its
-- recovery, 8 task 4c). fearless_vprofile reads this frame's acceleration,
-- loss sign and contact back (M.now, docs/v0.3.7-profiling-plan.md 3.3).
-- The steering's start values (8 task 5, plan 3.7): the own AI's info.steer
-- {g0, k, kStep, g0Step, g0Measured} goes into profile.steer
-- (fearless/profile): the K of the surface carrying the most load and its
-- steady seconds in each frame whose sample the K learning took (kStep), g0
-- once the sweep measured it or the run's G0 refinement ran G0_LEARN_S. Not
-- from the game AI (no steering learned there), not into a frozen profile.
-- The pedal model in shadow mode and the traction control episodes (8 task
-- 5b, plan 3.6; fearless/shadow): every own AI frame gives fearless/shadow
-- the electrics' pedals, the gear, the driven wheels' slip and the slope
-- read here with what vown knows (info.ff {a, thr, brk}: the speed loop's
-- requested acceleration and its feedforward; tcs, slide, beta, locking);
-- it sends its events as they are:
--   tcs         {surf, gear, v0, v1, dur, slipMax, slipMean, aMean, tcsMin}:
--               one traction control episode
--   pedal_model {gears = {{gear, r0, cd, B, p = {{v0, v, p, n}}, nOff, nCoast,
--               nBrake, nThr, vMin, vMax}}, tcsN, tcsShort, tcsShortS}: at the end
-- and plan gets gear, ffT / ffB (vown's feedforward) and mT / mB (the model's
-- for the same request; nil without the model). The model is the run's
-- alone (not in the profile) and an error in it stops only it.
-- Nothing here writes an input; the limits change only through the profile.
local L = require("fearless/learn")
local C = require("fearless/control")
local GRIP = require("fearless/grip")
local PR = require("fearless/profile")
local SH = require("fearless/shadow")
local STYLE = require("fearless/style")

local M = {}

local SKIP_EVERY_S = 60     -- learn_skip interval (sim seconds)
local RUBBER_ID = 4         -- contactMaterialID of tyre on tyre: the other id is the ground (input.lua)
local DEFAULT_REAR = -1.4   -- m, the rear axle along the forward axis when the wheels cannot tell
local G0_LEARN_S = 5        -- s of the run's G0 refinement before its G0 is recorded (no sweep)

local abs, asin, max, min, sqrt, atan2 = math.abs, math.asin, math.max, math.min, math.sqrt, math.atan2

local function G(name) return rawget(_G, name) end
local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- the vehicle's sim clock (fearless/grip's slide credit quiet time): c.simT,
-- fearless_vdrive's clock that runs between the runs too (0.4.7: a pause of
-- 65 s between two runs counts); without it the sum of the run steps
local clock = 0
local st = nil     -- the run's learn state: {runId, s, skipT, t, probe, rear, failed, lossN, lossKind, lossWhy, lossT, g0T}
local names = nil  -- material id -> name (particles.getMaterialsParticlesTable(), once per VM)

local function electric(key)
  local ok, v = pcall(function() return G("electrics").values[key] end)
  if ok then return v end
  return nil
end

local function vec(name)
  local ok, x, y, z = pcall(function()
    local o = G("obj")
    local v = o[name](o)
    return v.x, v.y, v.z
  end)
  if ok and num(x) and num(y) and num(z) then return x, y, z end
  return nil
end

local function materialName(id)
  if not num(id) then return nil end
  if not names then
    local ok, t = pcall(function() return G("particles").getMaterialsParticlesTable() end)
    if not ok or type(t) ~= "table" then return nil end
    names = {}
    for k, v in pairs(t) do
      if type(v) == "table" and type(v.name) == "string" then names[k] = v.name end
    end
  end
  return names[id]
end

-- The wheels' contact (L.contact) or nil.
local function contact()
  local list = {}
  local ok = pcall(function()
    for _, wd in pairs(G("wheels").wheels) do
      local m1, m2 = wd.contactMaterialID1, wd.contactMaterialID2
      if m1 == RUBBER_ID then m1 = m2 end
      list[#list + 1] = {mat = materialName(m1), load = wd.downForceRaw}
    end
  end)
  if not ok or #list == 0 then return nil end
  return L.contact(list)
end

-- The driven wheels' largest slip (m/s), or nil (as fearless_vown's traction control).
local function drivenSlip()
  local slip, n = 0, 0
  local ok = pcall(function()
    for _, wd in pairs(G("wheels").wheels) do
      if wd.isPropulsed and not wd.isBroken then
        slip, n = max(slip, abs(wd.lastSlip or 0)), n + 1
      end
    end
  end)
  if ok and n > 0 and num(slip) then return slip end
  return nil
end

-- The rear axle's offset along the forward axis (m, < 0) from the wheel
-- nodes (as fearless_vown's geometry and ai.lua's calculateWheelBase).
local function rearOffset()
  local fx, fy, fz = vec("getDirectionVector")
  if not fx then return DEFAULT_REAR end
  local along = {}
  pcall(function()
    local o = G("obj")
    for _, wd in pairs(G("wheels").wheels) do
      local p = o:getNodePosition(wd.node1)
      along[#along + 1] = p.x * fx + p.y * fy + p.z * fz
    end
  end)
  if #along < 2 then return DEFAULT_REAR end
  local avg = 0
  for _, a in ipairs(along) do avg = avg + a / #along end
  local sum, n = 0, 0
  for _, a in ipairs(along) do
    if a <= avg then sum, n = sum + a, n + 1 end
  end
  return n > 0 and sum / n or DEFAULT_REAR
end

-- u (forward), w (right) and r, the pitch and the bank (rad), or nil.
local function motion()
  local vx, vy = vec("getVelocity")
  local fx, fy, fz = vec("getDirectionVector")
  if not (vx and fx) then return nil end
  local l = sqrt(fx * fx + fy * fy)
  if l < 1e-6 then return nil end
  local okR, r = pcall(function() return G("obj"):getYawAngularVelocity() end)
  local m = {u = (vx * fx + vy * fy) / l, w = (vx * fy - vy * fx) / l, r = okR and num(r) and r or 0}
  local n3 = sqrt(fx * fx + fy * fy + fz * fz)
  m.pitch = asin(max(-1, min(1, fz / n3)))
  local ux, uy, uz = vec("getDirectionVectorUp")
  if ux then
    -- right = forward x up; its z is the bank
    local rx, ry, rz = fy * uz - fz * uy, fz * ux - fx * uz, fx * uy - fy * ux
    local rn = sqrt(rx * rx + ry * ry + rz * rz)
    if rn > 1e-6 then m.roll = asin(max(-1, min(1, rz / rn))) end
  end
  return m
end

-- The game's static friction estimate on the current surface, or nil.
local function frictionMu()
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  if ok and num(mu) and mu > 0 then return mu end
  return nil
end

local function send(c, kind, fields) c.send(kind, st.runId, fields) end

-- One observation into the run's profile; every change is a learn event.
local function learnInto(c, o, profile, frozen)
  if type(profile) ~= "table" then return end
  -- prior and cap: the style's grip share and the menu cap the plan drives by (line_low's
  -- floor is the plan's lateral share where the prior lifted it, fearless/grip)
  local changes, note = GRIP.apply(profile, o, {frozen = frozen == true, run = st.probe, t = st.t, clock = clock,
    prior = STYLE.fearless.gripShare, cap = st.cap})
  for _, ch in ipairs(changes) do send(c, "learn", ch) end
  if note == "probe_pause" then
    st.s.skip.probe_pause = (st.s.skip.probe_pause or 0) + (num(o.dur) and o.dur or 0)
  elseif note == "abs_low" then
    -- an ABS loss at a light braking (fearless/grip): skipped, counted (not s)
    st.s.skip.abs_low = (st.s.skip.abs_low or 0) + 1
  elseif type(note) == "string" and (note:sub(1, 7) == "credit_" or note == "bridge_empty") then
    -- a slide credit's candidate that gave none, or a bridged loose steady on a
    -- bin without its own evidence (0.4.7): counted by its reason (not s)
    st.s.skip[note] = (st.s.skip[note] or 0) + 1
  end
end

-- (q103 phase 2) The bend overshoot's windows (docs/briefs/q103_level.md): vown's info.over = f for every frame whose
-- plan was built with the overshoot's scale (info.overId its id), the ending frame included. A window is the span of
-- those frames on the learning clock (st.s.t). What is dropped before GRIP.apply (counted, told with skip bend_over):
--   * a lateral loss (slide_cost / slide_lost, a beta / line / yaw ... loss, a probe abort) whose own event STARTED
--     inside a window, whenever it is told (a slide born in it is told as late as its tail ends);
--   * the steady periods of a window that had such a loss or an overshoot-born slide, from the first sign to the end of
--     the window or of that slide (the recovery's samples are no evidence of the grip).
-- A brake / accel loss, a lateral loss that started outside the windows (the next bend at normal grip) and the steady of
-- a clean overshoot bend are learned as today.
local OVER_KEEP_S = 120   -- windows older than this are forgotten
local OVER_EPS = 0.002     -- s: the observations' times are rounded to ms (learn.lua round(t, 3))

-- Opens or extends the window of this frame's episode (nil over: only forgets the old ones) and follows the slide
-- episodes born in it. Called after the frame's L.step, before its observations are told.
local function overFrame(over, id, dt)
  local T = st.s.t
  local w = st.overWins
  if not w then
    if not over then return end
    w = {}
    st.overWins = w
  end
  local cur = w[#w]
  if over and cur and cur.id == id then
    cur.t1 = T
  elseif over then
    cur = {id = id, f = over, t0 = T - dt, t1 = T}
    w[#w + 1] = cur
  end
  while w[1] and T - math.max(w[1].t1, w[1].badT1 or 0) > OVER_KEEP_S do table.remove(w, 1) end
  -- a slide episode born inside a window (its first sign in it): its loss, told later, and the steady of its
  -- recovery belong to the window. Followed to the frame it ends.
  for _, win in ipairs(w) do
    local e = win.slideE
    if e then
      win.badT1 = T
      if st.s.slide ~= e then win.slideE = nil end
    end
  end
  local e = st.s.slide
  if e and over and cur and cur.id == id and e.t0 >= cur.t0 - OVER_EPS and e.t0 < cur.t1 - OVER_EPS and not cur.slideE then
    cur.slideE = e
    cur.badT0 = math.min(cur.badT0 or e.t0, e.t0)
    cur.badT1 = T
  end
end

-- The window a lateral loss told now started in (nil: none, learned as today).
local function overLoss(o)
  if o.src == "profile" then return nil end
  if not (o.kind == "probe_abort" or (o.kind == "loss" and o.dir == "lat")) then return nil end
  local t = num(o.t0) and o.t0 or st.s.t
  for i = #(st.overWins or {}), 1, -1 do
    local w = st.overWins[i]
    if t >= w.t0 - OVER_EPS and t <= w.t1 + OVER_EPS then return w, t end
  end
  return nil
end

-- Whether a steady period told now falls in a window's bad stretch.
local function overSteady(o)
  if o.kind ~= "steady" or o.src == "profile" then return nil end
  -- (the period [t1 - dur, t1]: one that only overlaps the bad stretch is dropped whole)
  local t = num(o.t1) and o.t1 or st.s.t
  local tA = t - (num(o.dur) and o.dur or 0)
  for i = #(st.overWins or {}), 1, -1 do
    local w = st.overWins[i]
    if w.badT0 and t >= w.badT0 - OVER_EPS and tA <= math.max(w.t1, w.badT1 or 0) + OVER_EPS then return w end
  end
  return nil
end

local function tell(c, list, profile, frozen)
  -- the losses first: a loss marks its window's bad stretch for the steady periods told in the same frame
  local wins = {}
  for i, o in ipairs(list) do
    local w, t = overLoss(o)
    if w then
      wins[i] = w
      w.badT0 = math.min(w.badT0 or t, t)
      w.badT1 = math.max(w.badT1 or t, st.s.t)
    end
  end
  for i, o in ipairs(list) do
    local f = {}
    for k, v in pairs(o) do
      if k ~= "gate" then f[k] = v end -- a slide credit's raw gate values stay out of the log
    end
    f.what, f.kind = o.kind, nil
    local win = wins[i] or overSteady(o)
    -- a slide born in a bend overshoot's window raises no est (its c credit is as before, q138)
    if o.kind == "slide_credit" and overLoss({kind = "loss", dir = "lat", src = o.src, t0 = o.t0}) then
      o.noRaise, f.noRaise = true, "bend_over"
    end
    if win then f.skip, f.over = "bend_over", win.f end
    send(c, "learn_obs", f)
    if win then
      -- a loss while the bend asked over the learned value is no evidence of the grip, nor is the recovery's steady:
      -- not learned, counted
      st.s.skip.bend_over = (st.s.skip.bend_over or 0) + 1
    elseif o.src ~= "profile" then
      -- a profiling move's own observations are told, not applied: fearless/maneuver's
      -- limit / floor results apply once per move (docs/v0.3.7-profiling-plan.md 3.5)
      learnInto(c, o, profile, frozen)
    end
    if o.src == "own" and (o.kind == "probe_abort" or (o.kind == "loss" and o.dir == "lat")) then
      st.lossN, st.lossKind, st.lossWhy, st.lossT = (st.lossN or 0) + 1, o.kind, o.why, st.t
    end
  end
end

-- The own AI's steering into the run's (unfrozen) profile; cont: this frame's contact.
local function recordSteer(profile, s, cont, dt)
  if type(s) ~= "table" then return end
  if s.g0Step then st.g0T = (st.g0T or 0) + dt end
  if s.g0Measured == true or (st.g0T or 0) >= G0_LEARN_S then PR.steerRecordG0(profile, s.g0) end
  local surf = cont and cont.surf
  if s.kStep and surf and surf ~= L.UNKNOWN then PR.steerRecordK(profile, surf, s.k, dt) end
end

local function sendAll(c, list)
  for _, e in ipairs(list) do send(c, e.kind, e.fields) end
end

-- The own AI's frame into the pedal model (fearless/shadow): obs as for
-- learn, ff vown's {a, thr, brk}. An error stops the model alone, told once.
local function shadowStep(c, m, obs, ff, dt)
  if st.shadowFailed then return end
  local ok, err = pcall(function()
    st.shadow = st.shadow or SH.new()
    local thr, brk = electric("throttle"), electric("brake")
    local surf = obs.contact and obs.contact.surf
    sendAll(c, SH.step(st.shadow, {u = m.u, pitch = m.pitch, gear = obs.gear, shifting = obs.shifting, abs = obs.abs,
      thr = num(thr) and thr or nil, brk = num(brk) and brk or nil, tcs = obs.tcs, slip = drivenSlip(),
      slide = obs.slide, beta = obs.beta, surf = surf ~= L.UNKNOWN and surf or nil}, dt))
    local p = {gear = st.shadow.gear}
    if type(ff) == "table" then
      local mT, mB = SH.feedforward(st.shadow, ff.a, max(m.u, 0))
      p.ffT, p.ffB = num(ff.thr) and ff.thr or nil, num(ff.brk) and ff.brk or nil
      p.ffA, p.ffI = num(ff.a) and ff.a or nil, num(ff.I) and ff.I or nil
      p.mT, p.mB = mT, mB
    end
    st.shadowPlan = p
  end)
  if not ok then
    st.shadowFailed, st.shadowPlan = true, nil
    c.sendError("shadow", err, st.runId)
  end
end

local function sendSkip(c, src)
  local secs = L.takeSkip(st.s)
  if secs then send(c, "learn_skip", {secs = secs, src = src}) end
end

local function stepRun(runId, c, info)
  if not st or st.runId ~= runId then st = {runId = runId, s = L.new(), skipT = 0, t = 0, probe = GRIP.newProbeRun()} end
  if st.failed then return end
  local dt = info.dt
  if dt == nil then dt = c.simDt end
  if not num(dt) or dt <= 0 then return end -- paused, or a stop's first frame (dt 0)
  st.t, clock = st.t + dt, num(c.simT) and c.simT or clock + dt
  local m = motion()
  if not m then return end
  -- "profile" (a profiling move, vown drives): own's sensors, no search, no shadow,
  -- no steering record (docs/v0.3.7-profiling-plan.md 3.5)
  local src = (info.src == "own" or info.src == "profile") and info.src or "game_ai"
  local cont = contact()
  st.contact = cont
  local obs = {u = m.u, r = m.r, pitch = m.pitch, roll = m.roll, src = src, contact = cont,
    mu = frictionMu(), gear = electric("gearIndex"), shifting = electric("isShifting") == true,
    steer = num(electric("steering_input")) and electric("steering_input") or nil}
  local okD, dmg = pcall(function() return G("beamstate").damage end)
  if okD and num(dmg) then obs.damage = dmg end
  local absOn, hasABS, brakeInput = electric("absActive"), electric("hasABS"), electric("brake_input")
  local absActive = absOn == true or (num(absOn) and absOn > 0)
  obs.absSys = src == "own" and absActive and (hasABS == true or (num(hasABS) and hasABS > 0))
    and num(brakeInput) and brakeInput > 0
  obs.abs = absActive or info.locking == true
  if src ~= "game_ai" then
    obs.beta, obs.slide, obs.tcs, obs.latErr = info.beta, info.slide, info.tcs, info.latErr
    obs.latLimited, obs.rNeed, obs.demand, obs.limit = info.latLimited, info.rNeed, info.demand, info.limit
    obs.jumpAge = info.jumpAge -- s since the driving path jumped sideways (learn JUMP_HOLD_S)
    obs.pathLat = info.pathLat -- the line's own lateral demand ahead (learn aPath, 0.4.3 A1a)
    obs.lineK = info.lineK -- the line's signed curvature at the car (learn's bridge and bend, 0.4.7)
    -- the slide episode's speed deficit and the run's stop reason (0.4.2 9c)
    obs.vPlan, obs.lim, obs.stop = info.vPlan, info.lim, info.stop
    if src == "own" then obs.probeOk = info.probeOk == true end
  else
    -- the game AI: the rear axle's slip angle from the body's motion
    if not st.rear then st.rear = rearOffset() end
    obs.beta = m.u > 0.5 and atan2(C.lateralAt(m.w, m.r, st.rear), m.u) or 0
  end
  local profile = type(info.profile) == "table" and info.profile or nil
  st.profile, st.frozen = profile, info.frozen == true
  st.cap = num(info.cap) and info.cap or nil
  if src == "own" and profile and not st.frozen then recordSteer(profile, info.steer, cont, dt) end
  local surf, bin = cont and cont.surf, L.bin(max(m.u, 0))
  obs.probing = src == "own" and GRIP.probing(profile, st.probe, surf, bin)
  local list = L.step(st.s, obs, dt)
  overFrame(src == "own" and num(info.over) and info.over > 0 and info.over or nil, info.overId, dt)
  tell(c, list, profile, st.frozen)
  if src == "own" then shadowStep(c, m, obs, info.ff, dt) end
  -- plan.probe: the bin under the car searches (after this frame's abort) in a bend that may
  st.probeNow = src == "own" and obs.probeOk == true and GRIP.probing(profile, st.probe, surf, bin)
  -- the lateral limit here (plan.kl / plan.c): read only, nothing drives by it yet
  local lim = GRIP.limit(profile, st.s.cur and st.s.cur.surf, "lat", max(m.u, 0))
  st.kl, st.c = lim.k, lim.c
  st.src = src
  st.skipT = st.skipT + dt
  if st.skipT >= SKIP_EVERY_S then
    st.skipT = 0
    sendSkip(c, src)
  end
end

-- One frame of a run. info.src: "own", "game_ai" or "profile"; info.dt: the step (default
-- c.simDt; 0 skips it); info.profile / info.frozen: the run's profile and
-- whether damage froze it (nil profile: nothing is learned); info.cap: the menu cap the
-- plan drives by (nil: fearless/grip's CAP_MAX); the own AI adds beta,
-- slide, tcs, latErr, latLimited, rNeed, locking, demand, limit, jumpAge, vPlan, lim,
-- stop, pathLat and lineK (L.step's obs)
-- steer (recordSteer) and ff (shadowStep).
function M.step(runId, c, info)
  local ok, err = pcall(stepRun, runId, c, type(info) == "table" and info or {})
  if not ok and st then
    st.failed = true -- told once, then quiet for the run
    c.sendError("learn", err, runId)
  end
end

-- The end of the run: the open and pending observations and the last skip
-- seconds. info: {profile, frozen} as for step (default: the last step's) and
-- why, the run's end reason (an open slide episode is lost when it lost the car).
function M.finish(runId, c, info)
  if not st or st.runId ~= runId then return end
  if type(c) == "table" and num(c.simT) then clock = c.simT end
  if not st.failed then
    local ok, err = pcall(function()
      local profile, frozen = st.profile, st.frozen
      if type(info) == "table" then profile, frozen = info.profile, info.frozen == true end
      tell(c, L.finish(st.s, type(info) == "table" and info.why or nil), profile, frozen)
      sendSkip(c, st.src or "game_ai")
    end)
    if not ok then c.sendError("learn", err, runId) end
  end
  if st.shadow and not st.shadowFailed then
    local ok, err = pcall(function() sendAll(c, SH.finish(st.shadow)) end)
    if not ok then c.sendError("shadow", err, runId) end
  end
  st = nil
end

-- The sample's learn fields into plan (a table): surf, share (2 decimals), lrn,
-- kl (the lateral k on this surface at this speed, 3 decimals), c (its
-- confidence, 2 decimals) and, for the own AI, probe (1: the lateral bin
-- here searches and the bend may search, else 0), gear and the pedal
-- feedforwards ffT / ffB / mT / mB (2 decimals; shadowStep).
function M.addPlan(plan)
  if type(plan) ~= "table" or not st or not st.s.cur then return plan end
  local cur = st.s.cur
  plan.surf, plan.lrn = cur.surf, cur.lrn
  plan.share = num(cur.share) and math.floor(cur.share * 100 + 0.5) / 100 or nil
  if num(st.kl) then plan.kl = math.floor(st.kl * 1000 + 0.5) / 1000 end
  if num(st.c) then plan.c = math.floor(st.c * 100 + 0.5) / 100 end
  if st.src == "own" then plan.probe = st.probeNow and 1 or 0 end
  local sp = st.src == "own" and st.shadowPlan
  if sp then
    plan.gear = sp.gear
    for _, k in ipairs({"ffT", "ffB", "mT", "mB"}) do
      if num(sp[k]) then plan[k] = math.floor(sp[k] * 100 + 0.5) / 100 end
    end
  end
  return plan
end

-- The learn fields alone (fearless_vgame's sample plan), or nil without a run.
function M.plan()
  if not st or not st.s.cur then return nil end
  return M.addPlan({})
end

-- The surfaces in contact at the last step (the safety limit's minimum,
-- plan 3.2): a list of material names, false for a wheel load on an
-- unknown material, each carrying at least L.CONTACT_MIN_SHARE of the load;
-- and the surface carrying the most load. nil without a run's contact.
local function surfacesOf(cont)
  if type(cont) ~= "table" or not num(cont.total) or cont.total <= 0 then return nil end
  local list = {}
  for name, load in pairs(cont.loads) do
    if load >= L.CONTACT_MIN_SHARE * cont.total then list[#list + 1] = name ~= L.UNKNOWN and name or false end
  end
  return list, cont.surf
end

function M.contactSurfaces(runId)
  return surfacesOf(st and (runId == nil or st.runId == runId) and st.contact or nil)
end

-- The same read from the wheels now, without a run (fearless_vwatch: the
-- shadow's wish grip while the player drives), or nil.
function M.contactNow()
  return surfacesOf(contact())
end

-- The run's last own lateral grip loss or limit-search abort: its count in
-- the run (it changes with each one), kind ("loss" | "probe_abort"), why
-- (fearless/learn's sign: "beta", "countersteer", "yaw", "line", "sat"; the own AI's
-- slide episodes "slide_cost", "slide_lost") and sim time
-- (the run's step sum); nil before the first or for another run.
function M.lastLoss(runId)
  if not st or st.runId ~= runId or not st.lossN then return nil end
  return st.lossN, st.lossKind, st.lossWhy, st.lossT
end

-- This frame's read-out for the profiling moves (fearless_vprofile, docs/
-- v0.3.7-profiling-plan.md 3.3): {ax (nil until learn's history has one), ay,
-- sign (learn's grip-loss sign this frame or nil), surf (the material carrying
-- the most load), share (its load share)}; nil without the run or a step.
function M.now(runId)
  if not st or st.runId ~= runId or type(st.s.now) ~= "table" then return nil end
  local n, cont = st.s.now, type(st.contact) == "table" and st.contact or nil
  return {ax = n.ax, ay = n.ay, sign = n.sign, surf = cont and cont.surf or nil, share = cont and cont.share or nil}
end

function M.debugState() return st end

return M
