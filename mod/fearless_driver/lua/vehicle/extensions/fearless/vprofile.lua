-- fearless_vprofile: one profiling move per run, a fearless_vdrive back-end
-- (driver "profile"; docs/v0.3.7-profiling-plan.md 3.1, 3.5, 10.1; the
-- contract is in vgame.lua). The move (fearless/maneuver: M1, M2a, M2b or
-- M3, start opts.plan) is driven by fearless_vown with the same controls as
-- a drive ("FILTER_AI", source "fearless") and all its safeties: vown gets an
-- artificial path (a straight or a circle of many laps from the start pose)
-- and the move's target in opts.maneuver, a table updated here in place
-- every frame ({v, a} or pedals {throttle, brake}; M1's open steering step).
--   * start: the plan's path from the car's pose (local frame x forward, y
--     left), the centre line, no evasion; opts.g0 (a later move: G0 already
--     measured) skips vown's standstill sweep. proof, beginStop and reload
--     are vown's.
--   * tick: vown's tick first (fearless_vlearn's loss sign is then this
--     frame's), its action ends the move (void) and passes through; once vown
--     drives, every frame's sample (fearless/maneuver sample: vown's
--     read-out M.maneuverState, vlearn.now, the electrics' realised inputs,
--     fearless_vgear's shifting) goes to maneuver.step. The move's own
--     aborts: damage (r.profileFrozen), area (the car farther than the
--     footprint's halfWidth + AREA_SLACK from it), stuck (TIMEOUT_S +
--     STUCK_S); each one stops the run with that reason.
--   * The move done (stopped): its observations go into the run's profile
--     (fearless/grip apply, a `learn` message per change), M1's G0 (when
--     its check passed, else a `steer_check` message) and K, M3's K from
--     vown with the seconds its K learning counted; a `maneuver` message
--     {move (the kind), why, void, gate, n, steer, brakeA, g0 (M1: the G0 it
--     measured against, which later moves pass as opts.g0)}; then "park", "profiled".
--     A move that ends otherwise sends the same message with void = true.
-- M.result() is the last move's {result, observations, changes} (tests).
local MAN = require("fearless/maneuver")
local GRIP = require("fearless/grip")
local PR = require("fearless/profile")

local M = {}
M.dependencies = {"fearless_vown", "fearless_vlearn"}
M.FAIL_REASON = "input_blocked" -- fearless_vown's (it proves the start)

local PATH_STEP = 2         -- m between the path's points
local BACK = 10             -- m of path behind the car (it starts on the path)
local STRAIGHT_EXTRA = 100  -- m of straight past M1's footprint
local M3_EXTRA = 200        -- m of circle past the timeout's travel
local STOP_A = 2            -- m/s^2: the move's stop (at most the stopping capability)
local DEC_MIN = 0.5         -- m/s: a phase's lower target by more than this ramps down (setTarget)
local AREA_SLACK = 5        -- m past the footprint's halfWidth before the move aborts
local STUCK_S = 30          -- s past maneuver.TIMEOUT_S
local M1_K_S = 3            -- s: the weight of M1's K in the profile's steer
local KINDS = {m1 = true, m2a = true, m2b = true, m3 = true}

local abs, max, min, sqrt, sin, cos, floor = math.abs, math.max, math.min, math.sqrt, math.sin, math.cos, math.floor
local GRAVITY = 9.81 -- m/s^2 (fearless/learn GRAVITY)

local function G(name) return rawget(_G, name) end
local function VOWN() return G("fearless_vown") end
local function LRN() return G("fearless_vlearn") end
local function VG() return G("fearless_vgear") end
local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local st = nil  -- the run's move: {runId, plan, man, run, fp, t, x0, y0, fx, fy, ...}
local last = nil -- the last move's {result, observations, changes}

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

local function frictionMu()
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  if ok and num(mu) then return mu end
  return nil
end

local function planOf(opts) return type(opts) == "table" and type(opts.plan) == "table" and opts.plan or nil end

-- The move's path in the start pose's local frame (x forward, y left).
local function localPath(plan)
  local pts = {}
  local function add(x, y) pts[#pts + 1] = {x = x, y = y} end
  if plan.kind == "m3" then
    local r, side = plan.r, plan.side == -1 and -1 or 1
    local v0 = num(plan.v0) and plan.v0 or 0
    local len = MAN.TIMEOUT_S * (v0 + MAN.M3_RAMP * MAN.TIMEOUT_S / 2) + M3_EXTRA
    for s = -BACK, len, PATH_STEP do
      local phi = s / r
      add(r * sin(phi), side * (r - r * cos(phi)))
    end
    return pts
  end
  local len
  if plan.kind == "m1" then
    local ext = 0
    for _, p in ipairs(MAN.footprint(plan).samples) do ext = max(ext, p.x) end
    len = ext + STRAIGHT_EXTRA
  else
    len = plan.L
  end
  for s = -BACK, len + PATH_STEP / 2, PATH_STEP do add(min(s, len), 0) end
  return pts
end

function M.check(_, opts)
  local plan = planOf(opts)
  if not plan or not KINDS[plan.kind] then return "no_plan" end
  return nil
end

function M.start(r, nodes, opts, c)
  st, last = nil, nil
  local plan = planOf(opts)
  local x, y, z = vec("getPosition")
  local dx, dy = vec("getDirectionVector")
  if not (plan and x and dx) then return false, "no_kinematics" end
  local l = sqrt(dx * dx + dy * dy)
  if l < 1e-6 then return false, "no_kinematics" end
  local fx, fy = dx / l, dy / l
  -- the move's frame from the body's lateral centre (fearless_vown M.centreLat),
  -- which vown holds on the move's line: from the ref node the line would start
  -- that far beside the car, a lat_err step in the move's first samples
  local cl = VOWN() and VOWN().centreLat and VOWN().centreLat() or 0
  if cl ~= 0 then x, y = x - fy * cl, y + fx * cl end
  local pts = {}
  for _, p in ipairs(localPath(plan)) do
    -- left = (-fy, fx)
    pts[#pts + 1] = {x = x + p.x * fx - p.y * fy, y = y + p.x * fy + p.y * fx, z = z}
  end
  local man = {v = 0} -- until the move starts: vown holds the car
  local ok, why = VOWN().start(r, nodes, {path = {seq = 1, pts = pts}, maneuver = man, g0 = opts.g0, line = "centre",
    evasion = false, obstacles = opts.obstacles, cap = opts.cap, countersteer = opts.countersteer}, c)
  if not ok then return false, why end
  st = {runId = r.id, plan = plan, man = man, t = 0, x0 = x, y0 = y, fx = fx, fy = fy, kS = 0, surfs = {}, cl = cl}
  if plan.kind == "m3" and num(plan.mu) and num(plan.r) and VG() and VG().startFor then
    -- plan 3.8: start in the gear that runs the ramp's top speed without an upshift
    local vTop = sqrt(plan.mu * GRAVITY * plan.r)
    local g = VG().startFor(r.id, vTop)
    if g then c.send("gear_start", r.id, {gear = g, v = floor(vTop * 10 + 0.5) / 10}) end
  end
  return true
end

function M.proof(r, c) return VOWN().proof(r, c) end
function M.reload(r, c) return VOWN().reload(r, c) end

-- The surface that carried the move (most samples).
local function mainSurf()
  local best, n = nil, 0
  for s, k in pairs(st.surfs) do
    if k > n or (k == n and tostring(s) < tostring(best)) then best, n = s, k end
  end
  return best
end

-- The move's end message (once): void unless it finished.
local function report(c, res, n)
  if st.reported then return end
  st.reported = true
  c.send("maneuver", st.runId, {move = st.plan.kind, why = res and res.why or st.why or "ended",
    void = not res or res.void == true, gate = res and res.gate, n = n or 0, steer = res and res.steer,
    brakeA = res and res.brakeA, g0 = st.plan.kind == "m1" and st.plan.g0 or nil, surf = mainSurf()})
end

-- The move ended before it finished (vown's action, a stop, the run's end).
local function void(c, why)
  if st.run and not st.run.done then MAN.abort(st.run, why) end
  st.why = st.why or why
  local res = st.run and MAN.result(st.run) or nil
  if not st.done then
    last = {result = res, observations = {}, changes = {}}
    report(c, res, 0)
  end
end

function M.beginStop(r, reason, c)
  if st and st.runId == r.id then void(c, reason) end
  return VOWN().beginStop(r, reason, c)
end

function M.stopped(r, c)
  if st and st.runId == r.id then void(c, "ended") end
  VOWN().stopped(r, c)
  if st and st.runId == r.id then st = nil end
end

-- The car's distance from the move's footprint (the start pose's frame) over its allowance.
local function outOfArea(x, y)
  local fp = st.fp
  local dx, dy = x - st.x0, y - st.y0
  local lx, ly = dx * st.fx + dy * st.fy, -dx * st.fy + dy * st.fx
  local best, bestI = math.huge, nil
  for i, p in ipairs(fp.samples) do
    local d = (p.x - lx) ^ 2 + (p.y - ly) ^ 2
    if d < best then best, bestI = d, i end
  end
  if not bestI then return false end
  local allow = fp.halfWidth + AREA_SLACK
  if bestI == #fp.samples and st.plan.kind ~= "m3" then allow = max(allow, fp.margin) end
  return sqrt(best) > allow
end

-- This frame's sample for fearless/maneuver.
local function sample(ms)
  local now = LRN() and LRN().now and LRN().now(st.runId) or {}
  local vx, vy = vec("getVelocity")
  local x, y = vec("getPosition")
  local dx, dy = vec("getDirectionVector")
  local u = 0
  if vx and dx then
    local l = sqrt(dx * dx + dy * dy)
    if l > 1e-6 then u = (vx * dx + vy * dy) / l end
    -- the centre, as the move's frame (M.start)
    if l > 1e-6 and x and st.cl ~= 0 then x, y = x - dy / l * st.cl, y + dx / l * st.cl end
  end
  local absA = electric("absActive")
  local vg = VG()
  local shifting = (vg and vg.shifting and vg.shifting(st.runId)) or electric("isShifting") == true
  if now.surf then st.surfs[now.surf] = (st.surfs[now.surf] or 0) + 1 end
  return {t = st.t, u = u, ax = now.ax, ay = now.ay, lossSign = now.sign, surf = now.surf, share = now.share,
    steer = electric("steering_input"), throttle = electric("throttle_input"), brake = electric("brake_input"),
    beta = ms.betaR, latErr = ms.latErr, mu = frictionMu(), shifting = shifting == true,
    abs = absA == true or (num(absA) and absA > 0) or ms.locking == true, tcsActive = ms.tcs, recoverActive = ms.recover},
    x, y
end

-- The move's target into vown's opts.maneuver (the same table, in place).
local function setTarget(tg, u, ms)
  local man = st.man
  man.v, man.a, man.throttle, man.brake, man.steer = nil, nil, nil, nil, nil
  if tg.phase == "stop" then
    if not st.stopV0 then st.stopV0, st.stopT = max(u, 0), st.t end
    local a = min(STOP_A, num(ms.stop) and ms.stop > 0 and ms.stop or STOP_A)
    man.v, man.a = max(0, st.stopV0 - a * (st.t - st.stopT)), -a
  elseif tg.throttle or tg.brake then
    man.throttle, man.brake = tg.throttle, tg.brake
  else
    man.v = tg.v
    if st.plan.kind == "m3" and tg.phase == "ramp" then man.a = MAN.M3_RAMP end
    -- a lower target (M1's slow) is reached at the plan's braking, as its
    -- footprint plans it: the speed loop alone would overshoot the area
    if tg.phase ~= st.decPhase then
      st.decPhase, st.decV0, st.decT = tg.phase, max(u, 0), st.t
    end
    if num(tg.v) and tg.v < st.decV0 - DEC_MIN then
      local a = min(num(st.plan.aBrake) and st.plan.aBrake or STOP_A, num(ms.stop) and ms.stop > 0 and ms.stop or STOP_A)
      local v = st.decV0 - a * (st.t - st.decT)
      if v > tg.v then man.v, man.a = v, -a end
    end
  end
  if st.plan.kind == "m1" then man.steer = tg.steer end
end

-- The move finished: its results into the run's profile.
local function finish(r, c, ms)
  st.done = true
  local res = MAN.result(st.run)
  local obs = MAN.observations(res)
  local changes = {}
  local profile = type(r.profile) == "table" and r.profile or nil
  if profile and not res.void then
    for _, o in ipairs(obs) do
      for _, ch in ipairs(GRIP.apply(profile, o, {frozen = false})) do
        changes[#changes + 1] = ch
        c.send("learn", r.id, ch)
      end
    end
    local surf = mainSurf()
    if res.kind == "m1" and res.steer then
      if res.steer.g0Ok then
        PR.steerRecordG0(profile, st.plan.g0)
      else
        c.send("steer_check", r.id, {g0 = st.plan.g0, ratio = res.steer.g0Ratio})
      end
      if surf and num(res.steer.K) then PR.steerRecordK(profile, surf, res.steer.K, M1_K_S) end
    elseif res.kind == "m3" and surf and st.kS > 0 then
      PR.steerRecordK(profile, surf, ms.K, st.kS)
    end
  end
  last = {result = res, observations = obs, changes = changes}
  report(c, res, #obs)
end

function M.tick(r, c)
  local a, why = VOWN().tick(r, c)
  if not st or st.runId ~= r.id then return a, why end
  if a then
    if not st.done then void(c, why) end
    return a, why
  end
  if st.done or r.state == "stopping" then return nil end
  local ms = VOWN().maneuverState()
  if not ms or ms.mode ~= "drive" then return nil end
  if not st.run then
    -- the move starts once vown drives: M1 measures against vown's standstill G0.
    -- GE checked M1's space for G0 in [plan.g0Min, plan.g0Max] (fearless/room's
    -- ladder): another G0 steers a path that was not checked, so M1 is
    -- skipped (the next profiling starts from the G0 the runs learned). A plan
    -- without the range (not from fearless/room) is not checked.
    if st.plan.kind == "m1" then
      local g0Min, g0Max = st.plan.g0Min, st.plan.g0Max
      local checked = num(g0Min) and num(g0Max)
      if checked and not (num(ms.G0) and ms.G0 >= g0Min - 1e-9 and ms.G0 <= g0Max + 1e-9) then
        void(c, "g0_low")
        return "stop", "g0_low"
      end
      st.plan.g0 = ms.G0
    end
    st.run, st.fp = MAN.start(st.plan), MAN.footprint(st.plan)
  else
    local dt = c.simDt
    if not (num(dt) and dt > 0) then return nil end
    st.t = st.t + dt
    if ms.kStep then st.kS = st.kS + dt end
  end
  local smp, x, y = sample(ms)
  if r.profileFrozen then
    void(c, "damage")
    return "stop", "damage"
  end
  if x and outOfArea(x, y) then
    void(c, "area")
    return "stop", "area"
  end
  if st.t > MAN.TIMEOUT_S + STUCK_S then
    void(c, "stuck")
    return "stop", "stuck"
  end
  local tg = MAN.step(st.run, smp)
  st.phase = tg.phase
  if tg.done then
    finish(r, c, ms)
    return "park", "profiled"
  end
  setTarget(tg, smp.u, ms)
  return nil
end

-- For the log (vown's plan fields with the move's kind and phase) and the tests.
function M.plan()
  local p = VOWN() and VOWN().plan() or nil
  if type(p) ~= "table" then return nil end
  local out = {}
  for k, v in pairs(p) do out[k] = v end
  if st then out.man, out.man_phase = st.plan.kind, st.phase end
  return out
end

function M.result() return last end
function M.debugState() return st end

return M
