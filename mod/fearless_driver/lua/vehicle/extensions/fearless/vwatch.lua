-- fearless_vwatch: the shadow log of manual driving ("watch", 0.4.4 P5a).
-- While the player drives by hand (no run, ai.mode "disabled", no foreign
-- input lock), the car tracks the other cars and logs what the own AI would
-- see and decide about passing ("would try", fearless/watch) on GE's route
-- window, so the player's own overtakes become test cases. fearless_vdrive
-- calls it:
--   start(id, opts, c, simT)  a watch begins: id = GE's watch id, opts.profile = the
--                           car's profile literal (fearless/profile validate; the
--                           wish profile's grip, nil = the defaults)
--   setPath(id, seq, pts, goal, lanes, rhd, junctions, simT, c)   a window (GE's
--                           setPath arguments; fearless/watch path)
--   tick(c, simT)           one frame (c = fearless_vdrive's ctx: simDt, send)
--   stop(why, c, msg, simT) the watch ends ("run": a run starts, "off", "reset",
--                           "reload", "error", "new", "vehicle": GE's player car
--                           changed); no window for STALE_S only pauses it
--                           (w_pause {why = "window"}: the GPS route or traffic gone)
--                           until the next window, which resumes it with a fresh
--                           log timer, verdict key and sight scan. A window for an
--                           id the car does not know (e.g. after a vehicle Lua
--                           reload) answers once w_stop {why = "unknown"}: GE then
--                           starts a new watch.
--   state()                 the watch's state (tests)
-- Observation only: it reads fearless_vtraffic (the same tracker the own
-- driver uses, keyed by the watch id: a run's begin replaces it), the car's
-- body (fearless_vown body, stateless) and static rays (obj:castRayStatic). It
-- never requires fearless_vinput and never writes an input, an electric or
-- ai.mode.
-- Messages (kind, run_id nil; GE logs them with run_id = false, log only); every
-- one carries t, the vdrive clock (simT, the samples' and w_pass's: one clock):
--   w_start {watch}, w_stop {watch, why, msg}, w_pause {watch, why}
--   w_pass  on a verdict change and every LOG_S s while a lead exists: t (the
--           vdrive clock = the samples'), watch, seq, s, lat (rear axle on the
--           window's path), hw, div (the divider, right-positive from the raw
--           route), across (the body's margin to it, < 0 across: fearless/reserve
--           margin), v, lead {id, ds, d, v, class}, verdict (fearless/watch), sub,
--           mode, dPass, tPass, need, needSpawn, np (reserve needLog: the need's
--           parts tIn, tOut, tC, s1, vE, vMin; 0.4.7 pass-047 2), vWish, vL, gap, ids, sight, by,
--           bold, floor, hardMin, boldDiv (only when by is "bold", fearless/reserve
--           sightOk's bold sight, 0.4.5 PC 3: bold = true, floor = needSpawn -
--           style.boldSightSlack, hardMin = reserve boldNeed's hard minimum at its
--           braking min(stopA, BOLD_A) less the descent's pull, boldDiv = the
--           divider's crossing; all m from the rear axle as the sight;
--           fearless_vown's pass start logs the same; a "sight" verdict: boldWhy, the
--           bold condition that failed, fearless/reserve boldWhy "free" | "pic" |
--           "floor" | "hardMin" | "div", with floor, hardMin, boldDiv; 0.4.8 fix I), stopA (m/s^2: the braking
--           the verdict planned with, fearless_vown stopCap as live: the
--           surface's emergency braking less the brakes' heat; 0.4.5 PC fix 4),
--           blk (the sight's blocker): kind "crest" when the result in force was
--           cut by reserve's path-surface check (no ray cast: {kind, d (the nearest
--           blocked target from where the scan began), at (the crest's steepest sample
--           along the path), h (the line of sight's height above it, < 0 under it)},
--           fearless/reserve sightBlock), else kind "ray": the last blocked sight ray
--           {kind, d (horizontal eye-target), hit, len (ray), tz (target z), hz (the
--           hit's z)} (0.4.5 PC 4), onc (the conflicting car),
--           oncs ({id, s, v, d} of the oncoming cars, nearest first, <= ONC_MAX; d
--           the car's lateral offset in the tracker's frame, 0.4.7 pass-047 5), dOwn
--           (the own car's d in the same frame: the side gap at a meeting is read from
--           dOwn and the oncs d), bound / dRet (the horizon "sret" branch: the
--           return's distance and passReach), vt / vlat (a "validate" verdict: the
--           meeting time and the grown lateral margin, fearless/pass validate's rej),
--           picAge, fit {hw, room, need}, slack (s: the oncoming lane's time slack of
--           the reservation check, fearless/watch slack; < 0 failed by; a few checks a
--           record, refined over a lead's records), dDiv (the pass
--           line's divider crossing ahead of the front), surf (the surface whose limit the
--           wish took, fearless/grip minLimit over fearless_vlearn contactNow: nil = the
--           default) and grip (the wish's lateral factor at v, fp * k / K0 * mu: the
--           game's friction coefficient, getStaticFrictionCoef, 1 without one)
--   w_power {v, a, n} the car's full-throttle envelope (fearless_vown powerWatch: the
--           manual driving's full-throttle frames teach it as the run's "power"
--           record; 0.4.7 pass-047 4): every counted bin's centre, value and samples
--   w_traffic, w_tr_car  fearless_vtraffic's traffic / tr_car records; t = the vdrive
--           clock, tr_t = the tracker's own clock (restarts at 0 on a resume)
local M = {}

local W = require("fearless/watch")
local RS = require("fearless/reserve")
local P = require("fearless/path")
local STYLE = require("fearless/style")
local PROFILE = require("fearless/profile")

M.STALE_S = 2     -- s of the car's clock without a window: the watch pauses
M.LOG_S = 0.5     -- s between w_pass records while a lead exists
M.ONC_MAX = 5
M.RAY_TOL = 0.05  -- m: fearless_vown RAY_TOL

local sqrt, floor, max, huge = math.sqrt, math.floor, math.max, math.huge

local w = nil -- the watch: {id, seq, path, pathT, profile, vc, sightS, sight, blk, crest, key, logT, paused}
local clock = nil -- the vdrive clock (simT) last given: every message's t
local unknownId = nil -- the last unknown watch id answered with w_stop

local function G(name) return rawget(_G, name) end
local function VT() return G("fearless_vtraffic") end
local function LRN() return G("fearless_vlearn") end
local function OWN() return G("fearless_vown") end
local function finite(x) return type(x) == "number" and x == x and x > -huge and x < huge end
local function r2(x) return finite(x) and floor(x * 100 + 0.5) / 100 or nil end

local function send(c, kind, fields)
  fields = fields or {}
  fields.watch = fields.watch or (w and w.id)
  if fields.t == nil then fields.t = r2(clock) end
  if type(c) == "table" and type(c.send) == "function" then pcall(c.send, kind, nil, fields) end
end

function M.state() return w end

function M.stop(why, c, msg, simT)
  if finite(simT) then clock = simT end
  if not w then return end
  local id = w.id
  w = nil
  local vt = VT()
  if vt then pcall(vt.finish, id) end
  send(c, "w_stop", {watch = id, why = type(why) == "string" and why or "stop",
    msg = msg ~= nil and tostring(msg):sub(1, 200) or nil})
end

function M.start(id, opts, c, simT)
  if finite(simT) then clock = simT end
  if type(id) ~= "string" then return end
  if w and w.id == id then return end
  if w then M.stop("new", c) end
  local p = type(opts) == "table" and opts.profile ~= nil and PROFILE.validate(opts.profile) or nil
  w = {id = id, seq = -huge, profile = p, key = "lead", logT = -huge}
  -- fearless_vtraffic's host: its records go out as w_* (its own send adds the id as run_id: dropped)
  w.vc = {simDt = 0, send = function(kind, _, f)
    f = type(f) == "table" and f or {}
    f.watch, f.tr_t, f.t = id, f.t, r2(clock)
    if type(c) == "table" and type(c.send) == "function" then return c.send("w_" .. tostring(kind), nil, f) end
  end}
  send(c, "w_start", {watch = id, profile = p ~= nil})
end

function M.setPath(id, seq, pts, _, lanes, rhd, junctions, simT, c)
  if finite(simT) then clock = simT end
  if type(id) == "string" and (not w or w.id ~= id) and id ~= unknownId then
    -- GE's watch is gone here (a reload): GE starts a new one
    unknownId = id
    send(c, "w_stop", {watch = id, why = "unknown"})
  end
  if not w or w.id ~= id or not finite(seq) or seq <= w.seq then return end
  local path = W.path(pts, lanes, rhd, junctions)
  if not path then return end
  if w.paused then
    -- a resume: the watch's timers, verdict key and sight scan start afresh
    w.paused, w.logT, w.key, w.sightS, w.sight, w.blk, w.crest, w.hint = nil, -huge, "lead", nil, nil, nil, nil, nil
  end
  w.seq, w.path, w.pathT = seq, path, simT
  local vt = VT()
  if vt then
    if vt.state(id) then vt.setCentre(id, path.srcPts, rhd) else vt.begin(id, path.srcPts, {rhd = rhd == true}) end
  end
  w.c = c
end

-- A static ray (fearless/reserve sightStep's rayFn) as fearless_vown's
-- VEH.ray; a blocked one is kept as w.blk (the log's blocker).
local function ray(ax, ay, az, bx, by, bz)
  local o, mk = G("obj"), G("vec3")
  if not (o and mk) then return true end
  local dx, dy, dz = bx - ax, by - ay, bz - az
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  if len < 1e-6 then return false end
  M.rp, M.rd = M.rp or mk(0, 0, 0), M.rd or mk(0, 0, 0)
  local rp, rd = M.rp, M.rd
  rp.x, rp.y, rp.z = ax, ay, az
  rd.x, rd.y, rd.z = dx / len, dy / len, dz / len
  local ok, hit = pcall(o.castRayStatic, o, rp, rd, len)
  local blocked = not (ok and finite(hit)) or hit < len - M.RAY_TOL
  if blocked and w then
    local h = ok and finite(hit) and hit or nil
    w.blk = {kind = "ray", d = r2(sqrt(dx * dx + dy * dy)), hit = r2(h), len = r2(len), tz = r2(bz),
      hz = h and r2(az + dz * h / len) or nil}
  end
  return blocked
end

local function oncoming(T)
  local list = {}
  for _, tr in pairs(T.tracks) do
    if tr.class == "oncoming" and finite(tr.ds) then list[#list + 1] = tr end
  end
  table.sort(list, function(a, b) return a.ds < b.ds end)
  local out = {}
  for i = 1, math.min(#list, M.ONC_MAX) do
    local tr = list[i]
    out[i] = {id = tr.id, s = r2(tr.ds), v = r2(tr.speed), d = tr.pr and r2(tr.pr.d) or nil}
  end
  return out
end

local COPY = {"sub", "mode", "dPass", "tPass", "need", "needSpawn", "np", "vWish", "vL", "gap", "ids", "by", "onc", "fit",
  "dDiv", "bold", "floor", "hardMin", "boldDiv", "boldWhy", "bound", "dRet", "vt", "vlat", "gapId", "gapWhy", "gaps", "dFront",
  "dRear", "nb", "gapRef", "queue"}

-- The grip the own AI's profile would plan with now (fearless_vown gripCtx):
-- the surfaces in contact and the game's friction coefficient.
local function gripNow()
  local lrn, surfs, main = LRN(), nil, nil
  if lrn and lrn.contactNow then
    local ok, a, b = pcall(lrn.contactNow)
    if ok then surfs, main = a, b end
  end
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  return surfs, main, ok and finite(mu) and mu > 0 and mu or 1
end

function M.tick(c, simT)
  if not w then return end
  if finite(simT) then clock = simT end
  -- the car's full-throttle envelope learns from the manual driving too
  -- (fearless_vown powerWatch; 0.4.7 pass-047 4): w_power {v, a, n} as the
  -- run's "power" record when a bin newly counts or moved
  local own0 = OWN()
  if own0 and own0.powerWatch then
    local ok, f = pcall(own0.powerWatch, type(c) == "table" and finite(c.simDt) and c.simDt or 0)
    if ok and type(f) == "table" then send(c, "w_power", f) end
  end
  if not w.path then return end
  if finite(simT) and finite(w.pathT) and simT - w.pathT > M.STALE_S then
    -- the GPS route or traffic gone: pause (the tracker ends; the next
    -- window begins it again under the same id)
    local vt = VT()
    if vt then pcall(vt.finish, w.id) end
    w.path, w.pathT, w.blk, w.crest, w.paused = nil, nil, nil, nil, true
    send(c, "w_pause", {why = "window"})
    return
  end
  local own, vt = OWN(), VT()
  local b = own and own.body and own.body() or nil
  if not (b and vt) then return end
  local k, d = b.k, b.dims
  -- the watch's own timers (log, verdict key, sight scan) run on the vdrive
  -- clock; the verdict keeps the tracker's clock (its tracks' times)
  local clk = finite(simT) and simT or 0
  clock = clk
  local off = (d.front - d.rear) / 2
  w.vc.simDt = type(c) == "table" and finite(c.simDt) and c.simDt or 0
  local T, fresh = vt.tick(w.id, w.vc, {x = k.rx + k.fx * off, y = k.ry + k.fy * off, z = k.z,
    halfLen = (d.front + d.rear) / 2, mode = "full"})
  if type(T) ~= "table" then return end
  local path, now = w.path, T.clock
  local style = type(T.style) == "table" and T.style or STYLE.fearless
  local pw = P.project(path, k.rx, k.ry, w.hint, k.z)
  w.hint = pw.i
  local lead = W.lead(T, style)
  -- the sight is scanned while the watch runs, lead or not (style.sightRays a frame, more at speed: fearless/reserve
  -- sightStep), and taken only while a lead is there: a lead that appears between two others at speed finds the
  -- result in force instead of a scan begun with it (0.4.8 fix L: at 46-86 m/s and a car every 2-4 s the next lead
  -- came before the sweep was done, sight nil and a "sight" verdict)
  w.sightS = w.sightS or RS.sightNew()
  local sight = RS.sightStep(w.sightS, path, {s = pw.s, front = d.front}, style.trackRange or 400, ray, style, clk,
    {rhd = path.rhd})
  if lead then
    w.sight = sight
    -- (the crest check casts no ray: its blocker comes from the result in force)
    local b = RS.sightBlock(w.sightS)
    w.crest = b and b.why == "crest" and {kind = "crest", d = r2(b.d), at = r2(b.at), h = r2(b.h)} or nil
  else
    w.sight, w.crest = nil, nil
  end
  if not fresh then return end
  local v = max(k.u or 0, 0)
  local picAge = finite(T.okT) and finite(T.clock) and T.clock - T.okT or nil
  local vd, lim, stopA
  if lead then
    local surfs, main, mu = gripNow()
    local prof
    -- (the pass's acceleration as the live plan's, fearless_vown passAccel: the car's measured envelope)
    local accel = own.passAccel
    prof, lim = W.wish(path, pw.s, v, w.profile, nil, style.gripShare, surfs, mu, accel)
    lim.surf = lim.surf or main
    -- (the braking live passes would plan with: fearless_vown stopCap, 0.4.5 PC fix 4)
    stopA = own.stopCap and own.stopCap() or nil
    vd = W.verdict(T, path, prof, {s = pw.s, v = v, lat = pw.lat, dims = d}, style, now,
      {rhd = path.rhd, hwCar = P.pointAt(path, pw.s).hw, sight = w.sight, picAge = picAge, picBad = T.readBad == true,
        grip = {profile = w.profile, prior = style.gripShare, surfs = surfs, mu = mu, accel = accel}, stopA = stopA})
  else
    vd = {verdict = "lead"}
  end
  local key = vd.verdict .. ":" .. tostring(lead and lead.id)
  if key == w.key and not (lead and clk - w.logT >= M.LOG_S - 1e-9) then return end
  w.key, w.logT = key, clk
  local div, across = W.across(path, pw.s, pw.lat, d.halfWidth, path.rhd)
  local f = {t = r2(simT), seq = w.seq, s = r2(pw.s), lat = r2(pw.lat), hw = r2(P.pointAt(path, pw.s).hw),
    div = r2(div), across = r2(across), v = r2(v), verdict = vd.verdict, sight = r2(w.sight), blk = w.crest or w.blk,
    oncs = oncoming(T), picAge = r2(picAge), surf = lim and lim.surf or nil, grip = lim and r2(lim.grip) or nil,
    stopA = r2(stopA), dOwn = T.ego and r2(T.ego.d) or nil}
  if lead then
    f.lead = {id = lead.id, ds = r2(lead.ds), d = lead.pr and r2(lead.pr.d) or nil, v = r2(lead.speed),
      class = lead.class}
  end
  for _, key2 in ipairs(COPY) do
    local x = vd[key2]
    if key2 == "np" then x = RS.needLog(x) end
    if x ~= nil then f[key2] = type(x) == "number" and r2(x) or x end
  end
  -- the slack only for a written record, its search going on from the last
  -- record's of the same lead (fearless/watch slack: a few checks a record)
  if vd.slackOf then
    local h = w.slackHint
    local slack, state = vd.slackOf(h and lead and h.id == lead.id and h.state or nil)
    f.slack = r2(slack)
    w.slackHint = state and lead and {id = lead.id, state = state} or nil
  else
    w.slackHint = nil
  end
  send(c, "w_pass", f)
end

return M
