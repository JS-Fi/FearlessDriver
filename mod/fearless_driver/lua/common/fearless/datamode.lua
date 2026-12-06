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
--     problem, and after SETTLE_S a run starts toward a NEW random destination;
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
  RING_STEP_M = 5,       -- m: spacing of the remembered road points
  RING_MAX = 120,        -- remembered road points (~600 m of driving)
  RING_MIN_SPEED = 3,    -- m/s: only points driven at this speed count as road
  SETTLE_S = 3,          -- s: after the teleport before the new run
  START_WAIT_S = 6,      -- s: a started run must be driving by then
  START_FAIL_S = 2,      -- s: a start that is manual again this soon was refused (later: the owner took over)
  ROUTE_WAIT_S = 5,      -- s: the GPS route of a new destination must exist by then
  DEST_TRIES = 4,        -- destinations tried in a row before the mode gives up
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
-- (pose = {pos = {x, y, z}, dir = {x, y, z}}), setDestination() -> ok, hasRoute(),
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
  self.anchor = nil      -- {pos, t}: where the stuck test started
  self.base = nil        -- the run's lowest damage
  self.last = nil        -- last {pos, damage}
  self.pending = nil
  self.destTries = 0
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
  self.env.event("cancel", {phase = "cancel", why = why})
end

function D:cancelPending()
  if self.phase ~= "idle" and self.phase ~= "gave_up" then self:cancel("owner") end
end

-- A rebase invalidates the remembered positions, but a waiting restart can still go ahead.
function D:clearPositions()
  self.ring, self.fails, self.anchor, self.last = {}, {}, nil, nil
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
  local damaged = self.base and self.last and self.last.damage and self.last.damage - self.base > self.cfg.DAMAGE_JUMP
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
  self.phase = "gave_up"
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
  local pose, idx, skip = self:pose(pos)
  if self.env.state() ~= "manual" then env.release() end
  local f = place(self, pos)
  local retries = f and f.n - 1 or 0
  self.fails, self.anchor, self.pending = {}, nil, nil
  self.destTries = 0
  if not pose then
    self.base = self.last and self.last.damage
    self:log("skip", why, pos, {retries = retries, skip = skip})
    env.notice("Fearless Driver: data mode - recovery skipped (" ..
      (skip == "occupied" and "road points occupied" or "no road point far enough back") .. ")")
    self:retry(why, pos, retries)
    return
  end
  local back = dist(pose.pos, pos)
  self:log("teleport", why, pos, {retries = retries, dist = round1(back), to_x = round1(pose.pos[1]),
    to_y = round1(pose.pos[2]), to_z = round1(pose.pos[3] or 0)})
  local ok = env.teleport(pose)
  self:log("repair", why, pos, {retries = retries, dist = round1(back), ok = ok ~= false})
  env.notice("Fearless Driver: data mode - car recovered (" .. tostring(why) .. ")")
  -- the road behind the target stays, the problem's side is dropped
  for i = #self.ring, idx + 1, -1 do self.ring[i] = nil end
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
  if not self:start() then self.destTries = 0 self:destination("start_refused") end
end

function D:destination(why)
  local c = self.cfg
  self.destTries = self.destTries + 1
  if self.destTries > c.DEST_TRIES then
    self:giveUp("no_route")
    return
  end
  local ok = self.env.setDestination()
  self:log("destination", why, nil, {ok = ok ~= false, tries = self.destTries})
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
      else
        self:retry(p.why, p.pos, p.retries)
      end
    end
  elseif ph == "settle" then
    if OWNED[st] then self:cancel("owner") elseif self.t >= self.until_ then self:destination("recovered") end
  elseif ph == "route" then
    if OWNED[st] then
      self:cancel("owner")
    elseif env.hasRoute() then
      -- a route that leaves backwards (a U-turn first) gets another destination;
      -- the last try drives it anyway
      if env.routeBack and self.destTries < self.cfg.DEST_TRIES and env.routeBack() then
        self:destination("route_back")
      elseif not self:start() then self:destination("start_refused") end
    elseif self.t >= self.until_ then
      self:destination("no_route")
    end
  elseif ph == "starting" then
    if st == "driving" then
      self.phase, self.destTries = "idle", 0
      self.anchor = nil
    elseif st == "manual" then
      -- the car's refusal or the ack timeout comes within ~1 s; later it is the owner
      if self.t - self.startT <= self.cfg.START_FAIL_S then self:destination("start_failed") else self:cancel("owner") end
    elseif self.t >= self.until_ then
      self.phase = "idle"
    end
  end
end

return M
