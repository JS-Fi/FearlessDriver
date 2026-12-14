-- fearless_vtraffic: the other cars for the own driver (docs/v0.4-traffic-
-- plan.md 3.1, 10.1). fearless_vown calls it:
--   begin(runId, centre, opts)  a run starts: centre = the window's raw points
--                               (fearless/window unpack, with lf, lb), opts.rhd =
--                               left-hand traffic, opts.style (fearless/style name)
--   setCentre(runId, centre, rhd) a new window
--   reframe(runId, centre, rhd)  a new world frame, with fresh tracks on the run clock
--   tick(runId, c, ego)         one frame (ego: {x, y, z, halfLen, mode}); at UPDATE_HZ it
--                               reads mapmgr.getObjects(), tracks, projects and
--                               classifies (fearless/traffic). Returns the tracking
--                               state (read only) or nil, and true on the frame of a
--                               new observation (fearless_vown's guard runs then).
--                               The state carries the picture's freshness (Codex 5e/5f
--                               #2, fearless/reserve sightOk's "trust"): T.clock (this
--                               clock, every tick), T.okT (the clock of the last sample
--                               read and classified without a fault), T.readBad (the
--                               last sample's read or classification failed: a
--                               missing or failing getObjects, or one returned
--                               car not read - no table, no usable position -, as
--                               a car dropped from the picture is no free road,
--                               re-review of 5e/5f #2), T.noMap (that sample
--                               found no mapmgr.getObjects at all, 0.4.4 P6).
--                               T.routeRange caps the radius by the route
--                               remaining in the projection window (metres).
--   state(runId)                the same; debugCentre() -> centre, rhd (tests)
--   finish(runId, c)            the run ends
-- Every car in mapmgr.getObjects() is tracked whatever its `active` (that is
-- "a player sits in it", api-notes 0.4.0), except the own one, within
-- style.trackRange of the car. Dimensions: obj:getObjectInitialLength(id) +
-- 0.3 (as the game AI) and getObjectInitialWidth(id), cached per id; missing
-- ones give fearless/traffic's 4.5 x 1.9 m. The centre is
-- obj:getObjectCenterPositionXYZ(id), else the game AI's way from
-- getObjectFrontPositionXYZ(id) back along dirVec, else the reported pos
-- (the car's origin, not its centre: a known limitation).
-- Message "traffic" {phase = start / periodic, objects (getObjects' cars, own
-- one included: the in-game smoke test), tracked, class counts, ms, mode (the
-- own driver's lane mode, full / lane: ego.mode, 0.4.0 10.6)} at the
-- first update and every LOG_PERIOD s, only when mapmgr is there (the game
-- always has it).
-- Message "tr_car" {t (the traffic clock, s), cars = {{id, s (along the
-- window's centre line, relative to the own car: tr.ds), d (the lateral
-- offset from that centre line, right-positive as fearless/traffic's tr.d),
-- hw (the centre's half-width at the car), v (m/s), dir (same / oncoming by
-- the heading on the road, else the class), class, wid (the body width,
-- 1.9 m when unknown), widKnown, len (nil: unknown)}, ...} (at most CAR_MAX,
-- nearest first), own = {s, d, hw} (the own car's projection, nil without
-- it)} every CAR_PERIOD s while cars are tracked: whether traffic keeps to
-- its lane centre on wide roads (the 0.4.2 play test, squeeze pass). Values
-- rounded to 0.01. Logging only.
-- Observation only: nothing here touches the pedals, the steering or the path
-- (fearless_vown's guard and following bound read the state, 0.4.0 10.2).
local M = {}

local TR = require("fearless/traffic")
local STYLE = require("fearless/style")

M.UPDATE_HZ = 10
M.LOG_PERIOD = 5           -- s between "traffic" messages
M.LENGTH_PAD = 0.3         -- m added to the initial length (game AI)
M.CAR_PERIOD = 1           -- s between "tr_car" messages
M.CAR_MAX = 20             -- cars in one "tr_car" message (nearest first)

local CLASSES = {"lead", "oncoming", "crossing", "behind", "parked", "stopped", "off"}

local st = nil

local function G(name) return rawget(_G, name) end

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function newTimer()
  local hpt = G("HighPerfTimer")
  if type(hpt) ~= "function" then return nil end
  local ok, t = pcall(hpt)
  if ok and t then return t end
  return nil
end

local function ownId()
  local id = G("objectId")
  if id ~= nil then return id end
  local ok, v = pcall(function() local o = G("obj") return o:getID() end)
  return ok and v or nil
end

-- obj:<name>(id) as a positive number, or nil.
local function objNumber(name, id)
  local ok, v = pcall(function()
    local o = G("obj")
    return o[name](o, id)
  end)
  if ok and num(v) and v > 0 then return v end
  return nil
end

local function objXYZ(name, id)
  local ok, x, y, z = pcall(function()
    local o = G("obj")
    return o[name](o, id)
  end)
  if ok and num(x) and num(y) and num(z) then return x, y, z end
  return nil
end

local function xyz(v)
  if v == nil then return nil end
  local ok, x, y, z = pcall(function() return v.x, v.y, v.z end)
  if ok and num(x) and num(y) then return x, y, num(z) and z or 0 end
  return nil
end

-- The cached dimensions of car id: {len, wid} (nil fields: unknown).
local function dims(id)
  local d = st.dims[id]
  if not d then
    local l, w = objNumber("getObjectInitialLength", id), objNumber("getObjectInitialWidth", id)
    d = {len = l and l + M.LENGTH_PAD or nil, wid = w}
    st.dims[id] = d
  end
  return d
end

-- The cars of mapmgr.getObjects() as fearless/traffic's list, getObjects'
-- count, whether the read was bad (it failed, or a returned car other
-- than the own one could not be read: no table, no usable position) and
-- whether it failed as a whole (nothing read: "failed", or getObjects
-- itself missing: "missing"); nil without mapmgr. 0.4.4 P6b 2 (Codex
-- review A of c8f9311: getObjects missing from the run's start read as a
-- run without traffic, the car drove into a standing car at 30.5 m/s): only
-- a missing mapmgr is no map; a mapmgr without getObjects is a bad picture.
local function readObjects(ego)
  local mm = G("mapmgr")
  if type(mm) ~= "table" then return nil, 0 end
  if type(mm.getObjects) ~= "function" then return {}, 0, true, "missing" end
  local ok, objs = pcall(mm.getObjects)
  if not ok or type(objs) ~= "table" then return {}, 0, true, "failed" end
  -- moving cars to trackRange (an overtake's sight need reaches past
  -- 400 m), parked ones (isParked and slow: api-notes, not isParked alone)
  -- only to parkRange: many of them, none an oncoming threat
  local own, range = ownId(), st.style.trackRange or 400
  local parkR = st.style.parkRange or range
  local list, n, bad = {}, 0, false
  for id, v in pairs(objs) do
    n = n + 1
    if id ~= own and type(v) ~= "table" then bad = true end
    if id ~= own and type(v) == "table" then
      local px, py, pz = xyz(v.pos)
      local dx, dy, dz = xyz(v.dirVec)
      local d = dims(id)
      local cx, cy, cz = objXYZ("getObjectCenterPositionXYZ", id)
      if not cx and dx then
        local fx, fy, fz = objXYZ("getObjectFrontPositionXYZ", id)
        if fx then
          local half = (d.len or TR.DEFAULT_LEN) / 2
          cx, cy, cz = fx - dx * half, fy - dy * half, fz - dz * half
        end
      end
      if not cx then cx, cy, cz = px, py, pz end
      local vx, vy, vz = xyz(v.vel)
      local far = false
      if cx and ego then
        local ex, ey = cx - ego.x, cy - ego.y
        local parked = v.isParked == true and (vx or 0) ^ 2 + (vy or 0) ^ 2 + (vz or 0) ^ 2 < 1
        local r = parked and parkR or range
        far = ex * ex + ey * ey > r * r
      end
      if cx and not far then
        local ux, uy, uz = xyz(v.dirVecUp)
        list[#list + 1] = {id = id, pos = {x = cx, y = cy, z = cz}, vel = {x = vx or 0, y = vy or 0, z = vz or 0},
          dir = dx and {x = dx, y = dy, z = dz} or nil, up = ux and {x = ux, y = uy, z = uz} or nil,
          len = d.len, wid = d.wid, parked = v.isParked == true, damage = v.damage}
      elseif not cx then
        bad = true
      end
    end
  end
  return list, n, bad
end

local function send(c, fields, kind)
  if c and c.send then pcall(c.send, kind or "traffic", st.runId, fields) end
end

local function report(c, phase)
  local f = {phase = phase, objects = st.objects, tracked = st.T.stats.tracked,
    ms = math.floor((st.T.stats.ms or 0) * 1000 + 0.5) / 1000, mode = st.mode or "full"}
  for _, k in ipairs(CLASSES) do f[k] = st.T.stats.classes[k] or 0 end
  send(c, f)
end

local function r2(x) return num(x) and math.floor(x * 100 + 0.5) / 100 or nil end

local LEAD_COS, ONC_COS = math.cos(math.rad(TR.LEAD_DEG)), math.cos(math.rad(TR.ONCOMING_DEG))

-- "tr_car": every tracked car's place across the road and its size.
local function reportCars(c, ego)
  local T, list = st.T, {}
  local ex, ey = type(ego) == "table" and num(ego.x) and ego.x, type(ego) == "table" and num(ego.y) and ego.y
  for _, tr in pairs(T.tracks) do
    local key
    if ex and ey and num(tr.x) and num(tr.y) then key = (tr.x - ex) ^ 2 + (tr.y - ey) ^ 2
    elseif num(tr.ds) then key = tr.ds * tr.ds
    else key = math.huge end
    list[#list + 1] = {tr = tr, key = key, tie = tostring(tr.id)}
  end
  if #list == 0 then return end
  table.sort(list, function(a, b)
    if a.key ~= b.key then return a.key < b.key end
    return a.tie < b.tie
  end)
  local cars = {}
  for i = 1, math.min(#list, M.CAR_MAX) do
    local tr = list[i].tr
    local d = st.dims[tr.id] or {}
    local dir = tr.class
    if tr.pr and tr.onRoad and num(tr.cosPsi) then
      if tr.cosPsi > LEAD_COS then dir = "same" elseif tr.cosPsi < ONC_COS then dir = "oncoming" end
    end
    local pr = tr.pr ~= nil
    cars[i] = {id = tr.id, s = pr and r2(tr.ds) or nil, d = pr and r2(tr.d) or nil, hw = pr and r2(tr.hw) or nil,
      v = r2(tr.speed), stall = tr.vStall and 1 or nil, dir = dir, class = tr.class, wid = r2(tr.wid), widKnown = d.wid ~= nil, len = r2(d.len)}
  end
  local e = T.ego
  local own = e and {s = r2(e.s), d = r2(e.d), hw = r2(e.hw)} or nil
  send(c, {t = r2(st.clock), cars = cars, own = own}, "tr_car")
end

function M.begin(runId, centre, opts)
  opts = type(opts) == "table" and opts or {}
  st = {runId = runId, style = STYLE.get(opts.style), dims = {}, clock = 0, nextT = 0, logT = nil,
    centre = centre, rhd = opts.rhd == true, objects = 0}
  st.T = TR.new(st.style)
end

function M.setCentre(runId, centre, rhd)
  if not st or st.runId ~= runId then return end
  st.centre = centre
  if rhd ~= nil then st.rhd = rhd == true end
end

function M.reframe(runId, centre, rhd)
  if not st or st.runId ~= runId then return end
  M.setCentre(runId, centre, rhd)
  local gens = st.T.gens
  st.T = TR.new(st.style)
  -- Track ages are also measured against vown's run clock. Keep it in sync
  -- and keep generations distinct from those of the discarded tracks.
  st.T.gens, st.T.clock, st.nextT = gens, st.clock, st.clock
end

function M.tick(runId, c, ego)
  if not st or st.runId ~= runId then return nil end
  local dt = c and num(c.simDt) and c.simDt or 0
  st.clock = st.clock + dt
  st.T.clock = st.clock
  if st.clock + 1e-9 < st.nextT then return st.T end
  if type(ego) == "table" and ego.mode ~= nil then st.mode = ego.mode end
  st.nextT = st.clock + 1 / M.UPDATE_HZ
  local timer = newTimer()
  local ok, list, n, bad, whole = pcall(readObjects, ego)
  -- (T.noMap, 0.4.4 P6: no mapmgr at all, a test or a level without
  -- traffic; fearless_vown's picture hold does not count a run that never
  -- had a map object as a failing picture; getObjects missing counts, P6b 2)
  st.T.noMap = ok and list == nil or nil
  if not ok or list == nil then -- no mapmgr: nothing to see, nothing to log
    st.T.readBad = true
    return st.T
  end
  -- (one "pic_bad" {phase = "api", why = "no_getObjects"} per run for the
  -- missing API, P6b 2)
  if whole == "missing" and not st.apiLogged then
    st.apiLogged = true
    send(c, {phase = "api", why = "no_getObjects"}, "pic_bad")
  end
  st.objects = n
  local okC = pcall(function()
    -- (a bad read keeps the tracks it did not see: no LOST_S drop while the
    -- picture is bad, P6b 5; a whole failure updates none of them)
    -- (q143 review: a whole failure still runs the keep expiry, no track sticks for good)
    if not whole then TR.track(st.T, list, st.clock, bad and {keep = true} or nil)
    else TR.track(st.T, {}, st.clock, {keep = true}) end
    TR.project(st.T, st.centre, ego, st.rhd)
    TR.classify(st.T)
    local centre, own = st.T.centre, st.T.ego
    st.T.routeRange = centre and own and math.max(0, math.min(st.style.trackRange or 400,
      centre.S[centre.n] - own.s)) or nil
  end)
  if okC and not bad then st.T.okT, st.T.readBad = st.clock, nil else st.T.readBad = true end
  if timer then
    local okT, ms = pcall(function() return timer:stop() end)
    if okT and num(ms) then st.T.stats.ms = ms end
  end
  if st.logT == nil then
    st.logT = st.clock
    report(c, "start")
  elseif st.clock - st.logT >= M.LOG_PERIOD - 1e-9 then
    st.logT = st.clock
    report(c, "periodic")
  end
  if st.carT == nil or st.clock - st.carT >= M.CAR_PERIOD - 1e-9 then
    if next(st.T.tracks) ~= nil then
      st.carT = st.clock
      pcall(reportCars, c, ego)
    end
  end
  return st.T, true
end

function M.state(runId)
  if not st or st.runId ~= runId then return nil end
  return st.T
end

-- Tests: the centre and driving side the run projects on.
function M.debugCentre()
  if not st then return nil end
  return st.centre, st.rhd
end

function M.finish(runId)
  if st and st.runId == runId then st = nil end
end

return M
