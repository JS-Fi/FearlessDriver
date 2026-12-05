-- Replays drive-log samples through fearless/learn (docs/v0.3.5-grip-plan.md 5,
-- "lokien toisto"): which steady periods and grip losses the logs hold.
--   luajit tests/lua/replay_learn.lua <log.jsonl> [--surface unknown] [--rear m]
-- The logs have neither the contact material nor the wheel loads: every
-- sample is taken as on ASPHALT with all wheels loaded (or, with
-- --surface unknown, on an unknown surface). Only the AI's own samples
-- count (drv "own"; drv "game", or an older log's driver "ai" without drv:
-- the game AI); a new run or a gap starts a new segment.
-- From a sample: u and v_y from vel_local (forward, left, up), r from the
-- change of dir's heading over at least 0.1 s (the logged yaw_rate is one
-- sample's difference of a 3-decimal dir: up to 0.06 rad/s of rounding at
-- 60 Hz), beta from plan.beta_r or else the rear axle's slip angle with the
-- axle REAR_D (--rear) behind the reference node (the body's atan(v_y / u)
-- is kinematic sideslip in a tight turn, not a slide), the
-- pitch from dir's z, steering from input.steering, the line error, the
-- countersteer weight and the TCS coefficient from plan; the own AI's
-- lateral demand |plan.k| * u^2 against A = f * 0.6 * 0.95 * mu * g with
-- mu = 1 (vown.limit()).
-- Every observation also goes through fearless/grip into a fresh profile
-- (mu 1: the logs do not carry getStaticFrictionCoef); the summary ends with
-- the learned bins (surface / direction / bin: ok, est, c and the counts).
package.path = "tests/lua/?.lua;mod/fearless_driver/lua/common/?.lua;" .. package.path

local J = require("json")
local L = require("fearless/learn")
local GRIP = require("fearless/grip")
local PROFILE = require("fearless/profile")

local R = {}

local abs, atan2, asin, max, min = math.abs, math.atan2, math.asin, math.max, math.min
local GAP_S = 1 -- a sample interval longer than this starts a new segment
local EST_SHARE, MU_GAME = 0.6, 0.95
-- m from the rear axle forward to the reference node: the median v_y / r of
-- the 22.11 game AI's turns under 12 m/s (1 202 samples, 1.26 m; no slide there)
R.REAR_D = 1.3

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

-- "own", "game_ai" or nil (the player).
function R.srcOf(d)
  if d.drv == "own" then return "own" end
  if d.drv == "game" or (d.drv == nil and d.driver == "ai") then return "game_ai" end
  return nil
end

local function contactFor(surface)
  local mat = surface ~= "unknown" and (surface or "ASPHALT") or nil
  local w = {}
  for i = 1, 4 do w[i] = {mat = mat, load = 1} end
  return L.contact(w)
end

-- The yaw rate over at least YAW_BASE_S: dir is logged with 3 decimals,
-- so the per-sample yaw_rate carries up to 0.001 / dt rad/s of rounding
-- (0.06 at 60 Hz) that the game's getYawAngularVelocity does not.
local YAW_BASE_S = 0.1
local function yawRate(track, d, dir)
  if not track or not dir or not num(dir[1]) or not num(dir[2]) then return num(d.yaw_rate) and d.yaw_rate or 0 end
  track.t = (track.t or 0) + d.dt
  local h = math.atan2(dir[2], dir[1])
  local list = track.h or {}
  track.h = list
  list[#list + 1] = {t = track.t, h = h}
  while #list > 2 and list[2].t <= track.t - YAW_BASE_S do table.remove(list, 1) end
  local ref = list[1]
  if #list < 2 or track.t - ref.t < YAW_BASE_S - 1e-9 then return num(d.yaw_rate) and d.yaw_rate or 0 end
  local dh = (h - ref.h + math.pi) % (2 * math.pi) - math.pi
  return dh / (track.t - ref.t)
end

-- One sample's obs (nil: not usable). track: the segment's heading history.
function R.obsOf(d, src, contact, rearD, track)
  local vl = d.vel_local
  if type(vl) ~= "table" or not num(vl[1]) or not num(vl[2]) or not num(d.dt) then return nil end
  local u, vy = vl[1], vl[2]
  local plan = type(d.plan) == "table" and d.plan or {}
  local r = yawRate(track, d, type(d.dir) == "table" and d.dir or nil)
  local beta = num(plan.beta_r) and math.rad(plan.beta_r)
    or (u > 0.5 and atan2(vy - r * (rearD or R.REAR_D), u) or 0)
  local dir = type(d.dir) == "table" and d.dir or nil
  local pitch = dir and num(dir[3]) and asin(max(-1, min(1, dir[3]))) or nil
  local steer = type(d.input) == "table" and d.input.steering or nil
  if type(steer) == "table" then steer = steer.val end -- older logs: {val, filter, source}
  local o = {u = u, r = r, pitch = pitch, beta = beta, steer = num(steer) and steer or nil,
    gear = d.gear, damage = d.damage, contact = contact, src = src,
    latErr = plan.lat_err, slide = plan.slide, tcs = plan.tcs}
  if plan.lim ~= nil then o.latLimited = plan.lim == "curve" end
  -- the slide episode's speed deficit (0.4.2 9c): the plan's speed and limiter
  if src == "own" then o.vPlan, o.lim = num(plan.v) and plan.v or nil, plan.lim end
  if src == "own" and num(plan.k) then
    -- plan.k is right +, yaw_rate left + (vdrive's sample basis)
    o.rNeed = -plan.k * u
    if num(plan.f) then
      o.demand = {lat = abs(plan.k) * u * u}
      o.limit = {lat = plan.f * EST_SHARE * MU_GAME * L.GRAVITY}
    end
  end
  return o
end

local function newSummary(surface)
  return {surface = surface or "ASPHALT", samples = {}, secs = {}, obs = {}, skip = {}, segments = 0,
    profile = PROFILE.defaults("replay"), changes = {}}
end

-- One observation: kept, and learned into the summary's profile.
local function addObs(sum, o)
  sum.obs[#sum.obs + 1] = o
  for _, ch in ipairs(GRIP.apply(sum.profile, o, {mu = 1})) do
    ch.line = o.line
    sum.changes[#sum.changes + 1] = ch
  end
end

local function addSkip(sum, tbl)
  for k, v in pairs(tbl or {}) do sum.skip[k] = (sum.skip[k] or 0) + v end
end

-- Replays an iterator of JSON lines. opts.surface: nil/"ASPHALT"/"unknown".
function R.replay(lines, opts)
  opts = opts or {}
  local sum = newSummary(opts.surface)
  sum.rear = opts.rear or R.REAR_D
  local contact = contactFor(opts.surface)
  local seg
  local function close()
    if not seg then return end
    for _, o in ipairs(L.finish(seg.state)) do
      o.seg, o.line = sum.segments, seg.lastLine
      addObs(sum, o)
    end
    addSkip(sum, L.takeSkip(seg.state))
    seg = nil
  end
  local n = 0
  for line in lines do
    n = n + 1
    if line:find('"vel_local"', 1, true) then
      local ok, d = pcall(J.decode, line)
      local src = ok and type(d) == "table" and R.srcOf(d) or nil
      local dt = src and d.dt
      if src and num(dt) and dt > 0 and seg and (seg.run ~= d.run_id or seg.src ~= src or dt > GAP_S) then close() end
      if src and num(dt) and dt > 0 and not seg then
        sum.segments = sum.segments + 1
        seg = {run = d.run_id, src = src, state = L.new(), track = {}}
      end
      local o = src and seg and R.obsOf(d, src, contact, opts.rear, seg.track)
      if o and num(dt) and dt > 0 then
        seg.lastLine = n
        sum.samples[src] = (sum.samples[src] or 0) + 1
        sum.secs[src] = (sum.secs[src] or 0) + dt
        for _, x in ipairs(L.step(seg.state, o, dt)) do
          x.seg, x.line = sum.segments, n
          addObs(sum, x)
        end
        -- the raw extremes the observations must stay under (per segment)
        local ax = type(d.acc_local) == "table" and d.acc_local[1]
        sum.maxBySeg = sum.maxBySeg or {}
        local m = sum.maxBySeg[sum.segments] or {ay = 0, ax = 0}
        m.ay = max(m.ay, abs(o.u * (num(d.yaw_rate) and d.yaw_rate or 0)), abs(o.u * o.r))
        if num(ax) then m.ax = max(m.ax, abs(ax)) end
        sum.maxBySeg[sum.segments] = m
      elseif seg and ok and type(d) == "table" and d.run_id ~= seg.run then
        close()
      end
    end
  end
  close()
  sum.lines = n
  return sum
end

function R.replayFile(path, opts)
  local f = assert(io.open(path, "r"))
  local sum = R.replay(f:lines(), opts)
  f:close()
  return sum
end

local function stats(list)
  table.sort(list)
  local n = #list
  if n == 0 then return "-" end
  local function q(p) return list[math.max(1, math.floor(1 + (n - 1) * p + 0.5))] end
  return string.format("n=%d a p10 %.2f med %.2f p90 %.2f max %.2f", n, q(0.1), q(0.5), q(0.9), list[n])
end

-- A short text summary.
function R.format(sum)
  local out = {}
  local function add(...) out[#out + 1] = string.format(...) end
  add("surface: %s (assumed: the logs carry no contact material or wheel loads); rear axle %.2f m behind"
    .. " the reference node (assumed) when plan.beta_r is missing", sum.surface, sum.rear)
  for src, k in pairs(sum.samples) do add("src %s: %d samples, %.0f s", src, k, sum.secs[src]) end
  add("segments: %d", sum.segments)
  local steady, loss, slides = {}, {}, {}
  for _, o in ipairs(sum.obs) do
    if o.kind == "slide" then
      local key = string.format("%s %s", o.src, o.ctl)
      local x = slides[key] or {n = 0, beta = 0, line = 0}
      slides[key] = x
      x.n, x.beta, x.line = x.n + 1, max(x.beta, o.beta_max or 0), max(x.line, o.line_max or 0)
      if o.cause then x[o.cause] = (x[o.cause] or 0) + 1 end
    elseif o.kind == "steady" then
      local key = string.format("%s %s bin %d", o.src, o.dir, o.bin)
      steady[key] = steady[key] or {a = {}, lim = 0}
      local s = steady[key]
      s.a[#s.a + 1] = o.a
      if o.atLimit then s.lim = s.lim + 1 end
    else
      local key = string.format("%s %s %s", o.src, o.dir, o.why)
      loss[key] = (loss[key] or 0) + 1
    end
  end
  local keys = {}
  for k in pairs(steady) do keys[#keys + 1] = k end
  table.sort(keys)
  add("steady periods (a = lower quartile of the period):")
  for _, k in ipairs(keys) do add("  %-22s %s, atLimit %d", k, stats(steady[k].a), steady[k].lim) end
  keys = {}
  for k in pairs(slides) do keys[#keys + 1] = k end
  table.sort(keys)
  add("slide episodes (own AI, 0.4.2 9c):")
  for _, k in ipairs(keys) do
    local x, causes = slides[k], {}
    for c, n in pairs(x) do
      if c ~= "n" and c ~= "beta" and c ~= "line" then causes[#causes + 1] = c .. " " .. n end
    end
    table.sort(causes)
    add("  %-14s %d, beta max %.1f deg, line max %.2f m%s", k, x.n, x.beta, x.line,
      #causes > 0 and (", " .. table.concat(causes, ", ")) or "")
  end
  keys = {}
  for k in pairs(loss) do keys[#keys + 1] = k end
  table.sort(keys)
  add("grip losses:")
  for _, k in ipairs(keys) do add("  %-28s %d", k, loss[k]) end
  keys = {}
  for k in pairs(sum.skip) do keys[#keys + 1] = k end
  table.sort(keys, function(a, b) return sum.skip[a] > sum.skip[b] end)
  local parts = {}
  for _, k in ipairs(keys) do parts[#parts + 1] = string.format("%s %.0f", k, sum.skip[k]) end
  add("skip s: %s", table.concat(parts, ", "))
  add("learned profile (k = a / (mu g), mu 1; %d changes; bins %s m/s):", #sum.changes,
    table.concat(GRIP.CENTERS, "/"))
  local names = {}
  for name in pairs(sum.profile.surfaces) do names[#names + 1] = name end
  table.sort(names)
  for _, name in ipairs(names) do
    for _, dir in ipairs(GRIP.DIRS) do
      for i, b in ipairs(sum.profile.surfaces[name][dir] or {}) do
        if GRIP.hasData(b) then
          add("  %s %-5s bin %d: ok %.3f est %.3f c %.2f (own %d, game AI %d, losses %d)", name, dir, i,
            b[GRIP.OK], b[GRIP.EST], b[GRIP.C], b[GRIP.N_OWN], b[GRIP.N_GAME], b[GRIP.N_LOSS])
        end
      end
    end
  end
  local ev = sum.profile.stats.events
  add("learning events: own %d, game AI %d", ev.own, ev.game_ai)
  return table.concat(out, "\n")
end

if arg and arg[0] and arg[0]:match("replay_learn%.lua$") then
  local path, surface, rear = nil, nil, nil
  local i = 1
  while arg[i] do
    if arg[i] == "--surface" then surface, i = arg[i + 1], i + 1
    elseif arg[i] == "--rear" then rear, i = tonumber(arg[i + 1]), i + 1
    else path = arg[i] end
    i = i + 1
  end
  if not path then
    io.stderr:write("usage: luajit tests/lua/replay_learn.lua <log.jsonl> [--surface unknown]\n")
    os.exit(2)
  end
  local sum = R.replayFile(path, {surface = surface, rear = rear})
  print(R.format(sum))
  if os.getenv("REPLAY_LIST") then
    for _, o in ipairs(sum.obs) do
      print(string.format("line %d seg %d %s %s bin %d a %s v %s %s %s %s", o.line, o.seg, o.kind, o.dir, o.bin,
        tostring(o.a or o.a0), tostring(o.v), tostring(o.why or o.ctl or o.dur), tostring(o.atLimit or ""),
        o.kind == "slide" and string.format("dur %s beta %s grow %s line %s vloss %s %s", tostring(o.dur),
          tostring(o.beta_max), tostring(o.grow_max), tostring(o.line_max), tostring(o.v_loss),
          tostring(o.cause or "")) or ""))
    end
  end
end

return R
