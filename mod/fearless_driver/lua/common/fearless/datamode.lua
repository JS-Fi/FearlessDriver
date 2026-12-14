-- fearless/datamode: the data-collection mode's state machine (GE side, HANDOFF 76).
-- Pure logic, no game globals: fearless_main passes an `env` of closures in
-- (tests a fake); GE loads it with require("fearless/datamode").
--
-- The owner leaves the own AI driving unattended to collect training data. In
-- this mode a run that ends in a stop does not end the session:
--   * a park (any reason) waits WAIT_S, then the AI starts again, as if the
--     owner pressed the key (a "retry"); an arrival gets a new random
--     destination instead (no problem to count);
--   * the third park at the same place (RETRIES retries did not help), a car
--     that has not moved STUCK_M in STUCK_S while the AI is on, or damage
--     above DAMAGE_JUMP since the run began is recovered: the run (if any) is
--     released, the car is teleported (and so repaired) to the newest road
--     point of the car's own earlier driving at least BACK_M behind the
--     problem, and after SETTLE_S a run starts toward a NEW random destination
--     -- unless the route's GOAL was remembered (q144): a route that is still there
--     is left alone, a dropped one is set again to the same goal position (a fresh
--     random destination would replace e.g. the owner's Earth route and the car
--     drove a wrong branch until the route came back);
--     the second such recovery at the same place (SAME_PLACE_M, within WINDOW_S;
--     not for damage) moves the car FORWARD_M along its route instead, past the
--     problem, and the run goes on to the SAME destination (0.4.20: a cut road
--     brought the car back to the same place until the mode gave up);
--   * at most MAX_RECOVERIES recoveries per WINDOW_S, then the mode gives up;
--   * the owner stays in charge: an override, the AI key or the throttle on a
--     parked car ends whatever is pending, nothing restarts the AI behind the
--     owner's back, and a run the owner starts is just a run.
-- Time is the caller's simulation time (update(dt)), so a paused game waits.
-- Every step goes to env.event(phase, fields) (the log's `data_recover`).
local M = {}

M.CFG = {
  WAIT_S = 5,            -- s: after a park, before the restart
  RETRIES = 2,           -- restarts at one place before the car is recovered
  SAME_PLACE_M = 30,     -- m: parks this close are the same place
  FORGET_M = 150,        -- m: driving this far from a place forgets its retries
  STUCK_M = 10,          -- m: the AI is on but the car moved less than this ...
  STUCK_S = 60,          -- ... in this many s = stuck (60: a long queue is not stuck)
  DAMAGE_JUMP = 1000,    -- beamstate.damage above the run's lowest value
  MAX_RECOVERIES = 6,    -- recoveries per WINDOW_S before the mode gives up
  WINDOW_S = 600,
  BACK_M = 30,           -- m: the teleport goal is at least this far behind the problem
  FORWARD_M = 200,       -- m: a repeat recovery moves the car this far along its route
  RING_STEP_M = 5,       -- m: spacing of the remembered road points
  RING_MAX = 120,        -- remembered road points (~600 m of driving)
  RING_MIN_SPEED = 3,    -- m/s: only points driven at this speed count as road
  SETTLE_S = 3,          -- s: after the teleport before the new run
  START_WAIT_S = 6,      -- s: a started run must be driving by then
  ROUTE_FRESH_S = 3,     -- s: a route that looks like the old one is judged after this (stale route)
  BACKOFF_S = 2,         -- s: after a refused / failed start before the next destination
  START_FAIL_S = 2,      -- s: a start that is manual again this soon was refused (later: the owner took over)
  ROUTE_WAIT_S = 5,      -- s: the GPS route of a new destination must exist by then
  DEST_TRIES = 4,        -- destinations tried in a row before the mode gives up
  KEEP_MATCH_M = 20,     -- m: the teleport point must lie this close to the planned route to leave it as it is (q144)
  KEEP_BEHIND_M = 70,    -- m: ... or this far behind its first point (the game cuts the route at the car), on its line
}

local sqrt = math.sqrt

local function dist(a, b)
  local dx, dy, dz = a[1] - b[1], a[2] - b[2], (a[3] or 0) - (b[3] or 0)
  return sqrt(dx * dx + dy * dy + dz * dz)
end

local function round1(x) return math.floor(x * 10 + 0.5) / 10 end

local D = {}
D.__index = D

-- env: state() -> the run state ("manual" / "starting" / "driving" / "stopping" / "parked"),
-- startRun(), release() (end an owned run silently), occupied(pose), teleport(pose) -> ok
-- (pose = {pos = {x, y, z}, dir = {x, y, z}}), setDestination(name?) -> ok, name (a given
-- name is reused as the destination), hasRoute(), routeStamp() -> a string that changes
-- when a new route replaces the old one (optional; nil without a route), routeAhead(pos, m) -> a free pose on the
-- route at least m beyond pos, and the route's goal name (nil: none; optional),
-- routeGoal() -> the planned route's goal {pos = {x, y, z}, wp = node name, stamp = routeStamp(), key = destKey()}
-- (optional; nil: none), destKey() -> a string that names the game's current destination (nil: none; optional),
-- routeOff(pos, behindM) -> the distance of pos from the planned route's lines (also up to behindM behind
-- its first point; nil: no route; optional), setGoal(goal) -> ok, goal name (the GPS destination = that
-- position; optional),
-- event(phase, fields), notice(msg).
function M.new(env, cfg)
  local c = {}
  for k, v in pairs(M.CFG) do c[k] = v end
  for k, v in pairs(cfg or {}) do c[k] = v end
  local d = setmetatable({env = env, cfg = c}, D)
  d:reset()
  return d
end

function D:reset()
  self.t = 0
  self.on = self.on or false
  self.phase = "idle"
  self.ring = {}
  self.fails = {}        -- {pos, n, t}: parks per place
  self.recoveries = {}   -- times of the recoveries
  self.recPlaces = {}    -- {pos, t}: where the recoveries were (repeats go forward)
  self.dest = nil        -- the destination of the current run
  self.fwdDest = nil     -- the destination to keep after a forward recovery
  self.keep = nil        -- {goal, pose, reason}: the route's goal before a backward teleport (q144)
  self.anchor = nil      -- {pos, t}: where the stuck test started
  self.base = nil        -- the run's lowest damage
  self.last = nil        -- last {pos, damage}
  self.pending = nil
  self.destTries = 0
  self.failPos = nil     -- where a started run was refused by the car (q104)
  self.rescued = false   -- one recovery per row of refused starts (q104)
end

-- The car took more than DAMAGE_JUMP since the run's lowest damage.
function D:damaged()
  return self.base ~= nil and self.last ~= nil and self.last.damage ~= nil
    and self.last.damage - self.base > self.cfg.DAMAGE_JUMP
end

function D:setOn(on)
  on = on == true
  if on == self.on then return end
  self:reset()
  self.on = on
end

function D:fields(why, pos, extra)
  local f = {why = why}
  pos = pos or (self.last and self.last.pos)
  if pos then f.x, f.y, f.z = round1(pos[1]), round1(pos[2]), round1(pos[3] or 0) end
  if self.last and self.last.damage then f.damage = round1(self.last.damage) end
  for k, v in pairs(extra or {}) do f[k] = v end
  return f
end

function D:log(phase, why, pos, extra)
  local f = self:fields(why, pos, extra)
  f.phase = phase
  self.env.event(phase, f)
end

function D:cancel(why)
  self.phase, self.pending = "idle", nil
  self.fwdDest, self.keep = nil, nil -- (q87 review) the jump's settle/route ended without a run: not for a later recovery
  self.env.event("cancel", {phase = "cancel", why = why})
end

function D:cancelPending()
  if self.phase ~= "idle" and self.phase ~= "gave_up" then self:cancel("owner") end
end

-- A rebase invalidates the remembered positions, but a waiting restart can still go ahead.
function D:clearPositions()
  self.ring, self.fails, self.anchor, self.last = {}, {}, nil, nil
  self.recPlaces, self.fwdDest, self.dest, self.failPos = {}, nil, nil, nil
  self.keep = nil -- (q144) the goal is in the old frame
  local p = self.pending
  if p then
    p.pos = nil
    if p.action == "recover" then p.action, p.retries = "retry", 0 end
  end
end

-- Park / stop records ------------------------------------------------------------------

local function place(self, pos)
  for _, f in ipairs(self.fails) do
    if dist(f.pos, pos) <= self.cfg.SAME_PLACE_M then return f end
  end
  return nil
end

-- The run ended at pos: kind "parked" (reason = the car's reason) or "stopped"
-- (the AI fell over: driver_error, stop_stalled, reversing). Nothing else ends
-- a run for this mode: an override, a release or a vehicle switch are the owner's.
function D:runEnded(kind, reason, pos)
  if not self.on or self.phase == "gave_up" then return end
  pos = pos or (self.last and self.last.pos)
  if not pos then return end
  self.pending = nil
  local why = tostring(reason or kind)
  local f = nil
  if why ~= "arrived" then
    f = place(self, pos)
    if f then f.n, f.t = f.n + 1, self.t else
      f = {pos = {pos[1], pos[2], pos[3] or 0}, n = 1, t = self.t}
      self.fails[#self.fails + 1] = f
    end
  end
  if why == "arrived" then self.keep = nil end
  local damaged = self:damaged()
  local action = "retry"
  local recoverWhy = nil
  if why == "arrived" then
    action = "destination"
  elseif damaged then
    action, recoverWhy = "recover", "damage"
  elseif f.n > self.cfg.RETRIES then
    action, recoverWhy = "recover", why
  end
  self.pending = {action = action, why = why, recoverWhy = recoverWhy, pos = pos, retries = f and f.n - 1 or 0,
    due = self.t + self.cfg.WAIT_S, state = self.env.state()}
  self.phase = "wait"
  self.anchor = nil
end

-- Samples ------------------------------------------------------------------------------

-- One sample of the run's car: {pos, dir, speed, damage}.
function D:sample(s)
  if not self.on or type(s) ~= "table" or type(s.pos) ~= "table" then return end
  local c, st = self.cfg, self.env.state()
  local pos = s.pos
  self.last = {pos = pos, damage = type(s.damage) == "number" and s.damage or nil}
  if self.last.damage then
    if not self.base or self.last.damage < self.base then self.base = self.last.damage end
  end
  if st ~= "driving" then
    self.anchor = nil
    return
  end
  -- places the car has left behind are forgotten
  for i = #self.fails, 1, -1 do
    if dist(self.fails[i].pos, pos) > c.FORGET_M then table.remove(self.fails, i) end
  end
  -- the remembered road: own driving at speed, every RING_STEP_M
  if type(s.speed) == "number" and s.speed >= c.RING_MIN_SPEED and type(s.dir) == "table" then
    local top = self.ring[#self.ring]
    if not top or dist(top.pos, pos) >= c.RING_STEP_M then
      self.ring[#self.ring + 1] = {pos = {pos[1], pos[2], pos[3] or 0}, dir = {s.dir[1], s.dir[2], s.dir[3] or 0}}
      if #self.ring > c.RING_MAX then table.remove(self.ring, 1) end
    end
  end
  if self.phase ~= "idle" and self.phase ~= "starting" then return end
  if self.last.damage and self.base and self.last.damage - self.base > c.DAMAGE_JUMP then
    self:recover("damage", pos)
    return
  end
  if not self.anchor or dist(self.anchor.pos, pos) > c.STUCK_M then
    self.anchor = {pos = {pos[1], pos[2], pos[3] or 0}, t = self.t}
  elseif self.t - self.anchor.t >= c.STUCK_S then
    self:recover("stuck", pos)
  end
end

-- Recovery ------------------------------------------------------------------------------

function D:giveUp(why, pos)
  self.phase, self.fwdDest, self.keep = "gave_up", nil, nil
  self:log("give_up", why, pos, {recoveries = #self.recoveries})
  self.env.event("data_mode", {on = true, state = "giving_up", why = why})
  self.env.notice("Fearless Driver: data mode giving up (" .. tostring(why) .. ")")
end

-- The newest free road point at least BACK_M from the problem.
function D:pose(pos)
  local ring = self.ring
  local why = "no_road_point"
  for i = #ring, 1, -1 do
    if dist(ring[i].pos, pos) >= self.cfg.BACK_M then
      if not self.env.occupied(ring[i]) then return ring[i], i end
      why = "occupied"
    end
  end
  return nil, nil, why
end

-- Whether an earlier recovery (within WINDOW_S) was at pos's place.
function D:repeated(pos)
  if not pos then return false end
  local c, keep, found = self.cfg, {}, false
  for _, r in ipairs(self.recPlaces) do
    if self.t - r.t < c.WINDOW_S then
      keep[#keep + 1] = r
      if dist(r.pos, pos) <= c.SAME_PLACE_M then found = true end
    end
  end
  self.recPlaces = keep
  return found
end

function D:recover(why, pos)
  local c = self.cfg
  local fresh = {}
  for _, rt in ipairs(self.recoveries) do
    if self.t - rt < c.WINDOW_S then fresh[#fresh + 1] = rt end
  end
  self.recoveries = fresh
  if #fresh >= c.MAX_RECOVERIES then
    self.pending = nil
    self:giveUp(why, pos)
    return
  end
  self.recoveries[#self.recoveries + 1] = self.t
  local env = self.env
  -- a repeat at one place (not damage) goes forward past it; the route and its goal are
  -- read before the run is released (the release may drop the route)
  local fwdPose, fwdGoal, asked
  local isRepeat = why ~= "damage" and self:repeated(pos)
  local canAhead = env.routeAhead and env.hasRoute()
  if isRepeat and canAhead then
    fwdPose, fwdGoal = env.routeAhead(pos, c.FORWARD_M)
    asked = true
  end
  if pos then self.recPlaces[#self.recPlaces + 1] = {pos = {pos[1], pos[2], pos[3] or 0}, t = self.t} end
  local pose, idx, skip
  if not fwdPose then
    pose, idx, skip = self:pose(pos)
    -- no road point behind (a hairpin, a car in the way): the route ahead before a skip
    if not pose and canAhead and not asked then fwdPose, fwdGoal = env.routeAhead(pos, c.FORWARD_M) end
  end
  -- (q144, q146) the goal of the route the car is on, read before the release may drop it (forward
  -- recoveries too: the route's last point is no node name, so fwdGoal alone loses an Earth route)
  local mem = (fwdPose or pose) and env.routeGoal and env.hasRoute() and env.routeGoal() or nil
  self.keep = nil
  if self.env.state() ~= "manual" then env.release() end
  local f = place(self, pos)
  local retries = f and f.n - 1 or 0
  self.fails, self.anchor, self.pending = {}, nil, nil
  self.destTries = 0
  pose = fwdPose or pose
  if not pose then
    self.base = self.last and self.last.damage
    self:log("skip", why, pos, {retries = retries, skip = skip})
    env.notice("Fearless Driver: data mode - recovery skipped (" ..
      (skip == "occupied" and "road points occupied" or "no road point far enough back") .. ")")
    self:retry(why, pos, retries)
    return
  end
  local back = dist(pose.pos, pos)
  local dir = fwdPose and "forward" or "back"
  self:log("teleport", why, pos, {retries = retries, dir = dir, dist = round1(back), to_x = round1(pose.pos[1]),
    to_y = round1(pose.pos[2]), to_z = round1(pose.pos[3] or 0)})
  local ok = env.teleport(pose)
  self:log("repair", why, pos, {retries = retries, dir = dir, dist = round1(back), ok = ok ~= false})
  env.notice("Fearless Driver: data mode - car recovered (" .. tostring(why) .. ")")
  if fwdPose then
    -- the road behind the jump is on the other side of the problem: forget it;
    -- a failed teleport keeps no destination (q87 review)
    self.ring = {}
    if ok ~= false and mem and mem.pos and env.setGoal then
      -- (q146) the jump lands ON the route (routeAhead): it is kept like a backward reset's, never a
      -- node name or the last random destination (0.4.31: that turned the car off Earth's route)
      self.fwdDest, self.keep = nil, {goal = mem, pose = pose}
    else
      self.fwdDest = ok ~= false and (fwdGoal or self.dest) or nil
    end
  else
    -- the road behind the target stays, the problem's side is dropped
    self.keep = ok ~= false and env.routeGoal and {goal = mem and mem.pos and mem or nil, pose = pose,
      reason = not mem and "no_route" or nil} or nil
    for i = #self.ring, idx + 1, -1 do self.ring[i] = nil end
  end
  self.base = nil
  self.last = self.last and {pos = pose.pos} or nil
  self.phase, self.until_ = "settle", self.t + c.SETTLE_S
end

-- Frames ---------------------------------------------------------------------------------

local OWNED = {starting = true, driving = true, stopping = true}

-- Starts a run through the owner's start path; true when the car was asked.
function D:start()
  self.env.startRun()
  if OWNED[self.env.state()] then
    self.phase, self.startT, self.until_ = "starting", self.t, self.t + self.cfg.START_WAIT_S
    return true
  end
  return false
end

function D:retry(why, pos, retries)
  self:log("retry", why, pos, {retries = retries + 1})
  if not self:start() then self.destTries = 0 self:destinationLater("start_refused") end
end

-- A refused or failed start: the next destination comes after BACKOFF_S, not in the same frame.
function D:destinationLater(why)
  self.phase, self.backWhy, self.until_ = "backoff", why, self.t + self.cfg.BACKOFF_S
end

-- (q144) What a backward recovery does about the route the car was on: leaves a route that is still
-- there and passes the teleport point alone (Earth's own feed owns it), sets the remembered GOAL
-- again when it is gone, and leaves a route of another destination alone. Returns "kept", "goal"
-- (+ the setGoal results) or nil (a random destination; the memory is dropped).
function D:keepGoal(why, k)
  local env, c = self.env, self.cfg
  local first = why == "recovered"
  local g = k.goal
  local function drop(result, reason, extra)
    self.keep = nil
    local f = {result = result, reason = reason}
    for key, v in pairs(extra or {}) do f[key] = v end
    self:log("route_keep", why, nil, f)
  end
  if not (g and env.setGoal) then drop("fallback", k.reason or "no_setter") return nil end
  local cur = env.destKey and env.destKey() or nil
  if cur and g.key and cur ~= g.key then
    -- someone set another destination meanwhile (the owner, the menu, Earth's feed)
    self.stamp = nil
    drop("kept", "changed")
    return "kept"
  end
  local reason = "dropped"
  if first and env.hasRoute() then
    local st = env.routeStamp and env.routeStamp() or nil
    if st and g.stamp and st ~= g.stamp then
      self.stamp = nil
      drop("kept", "other_goal")
      return "kept"
    end
    local off = env.routeOff and env.routeOff(k.pose.pos, c.KEEP_BEHIND_M) or nil
    if off and off <= c.KEEP_MATCH_M then
      self.stamp = nil -- the route stays: nothing to wait for
      self.dest = g.wp or self.dest
      self:log("route_keep", why, nil, {result = "kept", off = round1(off)})
      return "kept"
    end
    reason = "off_route"
  end
  local ok, name = env.setGoal(g.pos)
  if ok == false then drop("fallback", "set_failed") return nil end
  g.key = env.destKey and env.destKey() or g.key
  self:log("route_keep", why, nil, {result = "goal", reason = reason})
  return "goal", ok, name or g.wp
end

-- keep: the name of the destination to reuse (after a forward recovery), only for the first try.
function D:destination(why, keep)
  local c = self.cfg
  self.destTries = self.destTries + 1
  if self.destTries > c.DEST_TRIES then
    -- (q104) the car refused its starts (off the road, a wreck): no destination helps, the
    -- recovery does. Once, and only for a car still standing where it refused (else: the owner)
    local at, pos = self.failPos, self.last and self.last.pos
    self.failPos = nil
    if at and pos and not self.rescued and dist(at, pos) <= c.STUCK_M then
      self.rescued = true
      self:recover("start_failed", pos)
      return
    end
    self:giveUp("no_route")
    return
  end
  -- the old route still exists for a moment after the new destination: remember it
  self.stamp = self.env.routeStamp and self.env.routeStamp() or nil
  self.freshAt = self.t + c.ROUTE_FRESH_S
  local ok, name, how
  if self.keep and not keep then how, ok, name = self:keepGoal(why, self.keep) end
  if how == "kept" then
    ok = true
  elseif not how then
    ok, name = self.env.setDestination(keep)
  end
  if ok ~= false and how ~= "kept" then self.dest = name or self.dest end
  self:log("destination", why, nil, {ok = ok ~= false, tries = self.destTries, same = keep and ok ~= false or nil,
    route = how})
  self.phase, self.until_ = "route", self.t + c.ROUTE_WAIT_S
end

function D:update(dt)
  if not self.on then return end
  if type(dt) == "number" and dt > 0 then self.t = self.t + dt end
  local ph, st, env = self.phase, self.env.state(), self.env
  if ph == "wait" then
    local p = self.pending
    if not p or st ~= p.state then
      self.pending = nil
      self:cancel("owner")
    elseif self.t >= p.due then
      self.pending = nil
      if p.action == "recover" then
        self:recover(p.recoverWhy, p.pos)
      elseif p.action == "destination" then
        self.destTries = 0
        self:destination(p.why)
      elseif p.why ~= "arrived" and self:damaged() then
        -- (q104) broken after the run ended (the driver fell over at speed): no restart of a wreck
        self:recover("damage", self.last.pos)
      else
        self:retry(p.why, p.pos, p.retries)
      end
    end
  elseif ph == "settle" then
    if OWNED[st] then
      self:cancel("owner")
    elseif self.t >= self.until_ then
      local keep = self.fwdDest
      self.fwdDest = nil
      self:destination("recovered", keep)
    end
  elseif ph == "route" then
    if OWNED[st] then
      self:cancel("owner")
    elseif env.hasRoute() then
      -- the old route (same stamp) is not judged until it is replaced or ROUTE_FRESH_S is up
      if self.stamp and env.routeStamp and env.routeStamp() == self.stamp and self.t < self.freshAt then return end
      -- a route that leaves backwards (a U-turn first) gets another destination;
      -- the last try drives it anyway
      if env.routeBack and self.destTries < self.cfg.DEST_TRIES and env.routeBack() then
        self:destination("route_back")
      elseif not self:start() then self:destinationLater("start_refused") end
    elseif self.t >= self.until_ then
      self:destination("no_route")
    end
  elseif ph == "backoff" then
    if OWNED[st] then self:cancel("owner") elseif self.t >= self.until_ then self:destination(self.backWhy) end
  elseif ph == "starting" then
    if st == "driving" then
      self.phase, self.destTries, self.keep = "idle", 0, nil
      self.anchor, self.failPos, self.rescued = nil, nil, false
    elseif st == "manual" then
      -- the car's refusal or the ack timeout comes within ~1 s; later it is the owner
      if self.t - self.startT <= self.cfg.START_FAIL_S then
        self.failPos = self.last and self.last.pos
        self:destinationLater("start_failed")
      else
        self:cancel("owner")
      end
    elseif self.t >= self.until_ then
      self.phase = "idle"
    end
  end
end

return M
