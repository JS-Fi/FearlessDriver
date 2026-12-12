-- fearless_vdrive: owner of a Fearless Driver run on the vehicle side (docs/v0.2-plan.md
-- sections 5, 5.1 and 6). The truth is in the car: GE only mirrors the state
-- from the messages sent here.
--
-- Responsibility:
--   * the run state machine manual -> starting -> driving -> stopping ->
--     parked (and back to manual), started/refused/override/... messages;
--   * the run's driver is a back-end (docs/v0.3-plan.md 4): fearless_vgame
--     (the game AI), fearless_vown (the own driver) or fearless_vprofile (one
--     profiling move driven by vown, docs/v0.3.7-profiling-plan.md 3.1,
--     10.1). They drive, prove the
--     start and decide their own checks; the actions they return
--     (vgame.lua header) are carried out here, so every end hands over alike;
--   * the takeover contract (6.2): run ended + guard first, AI disabled,
--     all four channels back to the player's own last values and filters,
--     steering anti-jerk, the player's call forwarded once (fearless_vinput
--     does the forwarding; a parking-brake toggle's own result is written
--     instead), the player's gearbox mode restored (saved at the start,
--     before the back-end sets its own: arcade, or realistic for the own
--     AI's gears and an automatic's D or S, fearless_vgear; the selector
--     such a run changed comes back first, fearless_vgear.restoreSelector,
--     not an electric car's when the player's mode is arcade);
--   * PARKED: Fearless Driver owns the parking brake until throttle, a toggle or an
--     analog handbrake releases it;
--   * shared guards the back-ends call: the reverse guard (hand-over) and the
--     crash guard; the heartbeat watchdog (real time, dt > 0 frames only),
--     reset and Ctrl+R handling (the run survives a vehicle reload);
--   * one `sample` message per frame (idle and paused frames skipped);
--   * the run's profile (docs/v0.3.5-grip-plan.md 3.1): opts.profile from
--     the start (fearless/profile validated), r.profile; stats.runs + 1 once
--     the run drives, stats.km while the car drives itself (DRIVING and
--     STOPPING, sim time), a `profile` message every PROFILE_SEND_S of sim
--     time and once at the end of the run before its end message (parked
--     or the central endRun: stop, override, release, crash, reset). A crash
--     guard hit or beamstate.damage PROFILE_FREEZE_DAMAGE above the start
--     freezes it: one `profile_frozen`, no profile message after that.
--     A profiling run (driver "profile") sends the same profile messages but
--     adds neither to stats.runs nor to stats.km (they describe drives).
-- Commands come from GE via queueLuaCommand; messages go to
-- fearless_main.onVehicleMessage via queueGameEngineLua as Lua literals.
local M = {}
M.dependencies = {"fearless_vinput", "fearless_vobstacle", "fearless_vlearn", "fearless_vgear", "fearless_vgame",
  "fearless_vown", "fearless_vprofile", "fearless_vdraw", "fearless_vtraffic", "fearless_vwatch"}

local PROFILE = require("fearless/profile")
local COST = require("fearless/cost")
local cost = COST.new(nil, {"frame", "run", "own_tick", "traffic", "obstacle", "lane_pass", "evasion",
  "edge", "turn", "drive", "window_build", "constraint_solve", "reserve", "reserve_sight",
  "scan", "probe", "edge_probe", "draw", "manual_watch", "sample", "drive_rebuild", "drive_power", "drive_learn",
  "drive_gear", "drive_bend", "drive_maneuver", "drive_plan_log", "drive_path_k"}, "frame")
M.cost = cost

local GE_PREFIX = "if fearless_main then fearless_main.onVehicleMessage("
local GE_SUFFIX = ") end"

local MANUAL, STARTING, DRIVING, STOPPING, PARKED = "manual", "starting", "driving", "stopping", "parked"
local OWNED_DRIVING = {[STARTING] = true, [DRIVING] = true, [STOPPING] = true}

local CHANNELS = {"steering", "throttle", "brake", "parkingbrake"}
local HELD_CHANNELS = {"steering", "throttle", "brake"} -- start check (input_held)
local THRESHOLD = {steering = 0.10, throttle = 0.05, brake = 0.05, parkingbrake = 0.05}
local PEDAL_THRESHOLD = 0.05
local PLAYER_SOURCE = "local"
local OWN_SOURCE = "fearless"
local DEFAULT_FILTER_PAD = 1          -- input.lua FILTER_PAD when the global is missing

local STARTING_PROOF_S = 0.5          -- the back-end's proof must come within this
local WATCHDOG_S = 0.5
local BACKENDS = {game = "fearless_vgame", own = "fearless_vown", profile = "fearless_vprofile"}
local EFFECTIVE_TOLERANCE = 0.05
local EFFECTIVE_MAX_S = 3             -- stop waiting for takeover_effective after this
local IDLE_SPEED = 0.1                -- m/s
local IDLE_INPUT = 0.01
local IDLE_KEYS = {"steering_input", "throttle_input", "brake_input", "clutch_input"}
local ELEC_KEYS = {"steering_input", "throttle_input", "brake_input", "clutch_input", "parkingbrake_input"}
local SAMPLE_INPUTS = {"steering", "throttle", "brake", "parkingbrake", "clutch"}
local MAX_STRING = 200
local SERIALIZE_DEPTH = 8
local MAX_DT = 0.25
local DEFAULT_DT = 1 / 60
local REVERSE_SPEED = -4              -- m/s along the car's forward axis (AI three-point turns stay brief)
local REVERSE_S = 1.5                 -- s of sim time faster backwards than REVERSE_SPEED: hand over
local CRASH_DAMAGE = 15000            -- beamstate.damage increase (a real crash; a glancing knock is ~5 000) ...
local CRASH_WINDOW_S = 1              -- ... within this many s of sim time: stop ("crash")
local IMPACT_DAMAGE, IMPACT_S = 1000, 0.5 -- a smaller fresh increase (within IMPACT_S s) stops with ...
local IMPACT_DV = 8                   -- ... a speed loss of this many m/s in the same span (> 1.6 g: no braking) ...
local IMPACT_STOP_V, IMPACT_FROM_V = 1, 3 -- ... or a stop (under 1 m/s from 3+): it ran into something
local PROFILE_SEND_S = 30             -- s of sim time between profile messages
local PROFILE_FREEZE_DAMAGE = 1000    -- beamstate.damage above the run's start: the car is not the profile's car
local PROFILE_DRIVING = {driving = true, stopping = true} -- the car drives itself: km count

local abs, sqrt, atan2, min = math.abs, math.sqrt, math.atan2, math.min

local run = nil               -- {id, state, startedBy, gearboxSaved, ...} while owned
local pendingGearbox = nil    -- the player's gearbox mode after a foreign AI took a run
local vframe = 0              -- this vehicle's frame counter (advanced at the end of updateGFX)
local simT = 0                -- vehicle (sim) time, s
local staleCommands = 0
local hbAge = 0               -- real time since the last fresh heartbeat (dt > 0 frames)
local lastGeFrame = nil
local timer = nil             -- HighPerfTimer (real time)
local ctx = {cost = cost}     -- the back-ends' host API and this frame's facts (filled below)
local pendingEffective = nil  -- {runId, itype, value, vframe, base, age}
local pendingReload = false   -- run restored by onDeserialize: act on the next frame
local serializedForReload = false
local prevElec = {}           -- *_input at the end of the previous updateGFX
local SAMPLE_INTERVAL = 0.05  -- s of simulated time between logged samples (20 Hz)
local samp = nil              -- {acc, since, vel, dir} sampling state; nil = next sample is immediate
local function resetSampling() samp = nil end
local stepErrors = {}

local function G(name) return rawget(_G, name) end

local function str(v)
  local ok, s = pcall(tostring, v)
  if not ok or type(s) ~= "string" then s = "<tostring failed>" end
  if #s > MAX_STRING then s = s:sub(1, MAX_STRING) .. "..." end
  return s
end

local function vinput() return G("fearless_vinput") end
-- the shadow log of manual driving (fearless_vwatch): observation only
local function vwatch() return G("fearless_vwatch") end
local function stopWatch(why)
  local vw = vwatch()
  if vw then pcall(vw.stop, why, ctx, nil, simT) end
end
local function backendOf(r) return G(BACKENDS[r.driver] or BACKENDS.game) end

-- Serializer: plain data -> Lua literal (GE evaluates it as code) -----------

local serializeInto

local function serializeNumber(v)
  if v ~= v then return "(0/0)" end
  if v == math.huge then return "(1/0)" end
  if v == -math.huge then return "(-1/0)" end
  return string.format("%.17g", v)
end

local function serializeTable(v, depth, seen, out)
  if seen[v] or depth > SERIALIZE_DEPTH then out[#out + 1] = '"<cycle or depth>"' return end
  seen[v] = true
  out[#out + 1] = "{"
  for k, val in next, v do
    local kt = type(k)
    if kt == "string" or kt == "number" or kt == "boolean" then
      out[#out + 1] = "["
      serializeInto(k, depth + 1, seen, out)
      out[#out + 1] = "]="
      serializeInto(val, depth + 1, seen, out)
      out[#out + 1] = ","
    end
  end
  out[#out + 1] = "}"
  seen[v] = nil
end

serializeInto = function(v, depth, seen, out)
  local t = type(v)
  if t == "number" then out[#out + 1] = serializeNumber(v)
  elseif t == "string" then out[#out + 1] = string.format("%q", v)
  elseif t == "boolean" or t == "nil" then out[#out + 1] = tostring(v)
  elseif t == "table" then serializeTable(v, depth, seen, out)
  else out[#out + 1] = string.format("%q", "<" .. t .. ">") end
end

local function serialize(v)
  local out = {}
  serializeInto(v, 0, {}, out)
  return table.concat(out)
end

-- Values ----------------------------------------------------------------------

local function currentState() return run and run.state or MANUAL end

local function vehId()
  local o = G("obj")
  if not o then return nil end
  local ok, id = pcall(function() return o:getID() end)
  if ok then return id end
  return nil
end

local function electric(key)
  local ok, v = pcall(function() return G("electrics").values[key] end)
  if ok then return v end
  return nil
end

local function xyz(v)
  local t = type(v)
  if t ~= "table" and t ~= "cdata" and t ~= "userdata" then return nil end
  local ok, x, y, z = pcall(function() return v.x, v.y, v.z end)
  if ok and type(x) == "number" and type(y) == "number" and type(z) == "number" then return {x, y, z} end
  return nil
end

local function objVec(name)
  local o = G("obj")
  if not o then return nil end
  local ok, v = pcall(function() return o[name](o) end)
  if ok then return xyz(v) end
  return nil
end

local function vehicleSpeed()
  local v = objVec("getVelocity")
  if v then return sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3]) end
  local ws = electric("wheelspeed") or electric("airspeed")
  if type(ws) == "number" then return abs(ws) end
  return 0
end

-- Velocity along the car's forward axis (negative = backwards), or nil.
local function forwardVelocity()
  local v, d = objVec("getVelocity"), objVec("getDirectionVector")
  if not (v and d) then return nil end
  local l = sqrt(d[1] * d[1] + d[2] * d[2] + d[3] * d[3])
  if l < 1e-9 then return nil end
  return (v[1] * d[1] + v[2] * d[2] + v[3] * d[3]) / l
end

local function damageNow()
  local ok, d = pcall(function() return G("beamstate").damage end)
  if ok and type(d) == "number" and d == d then return d end
  return nil
end

local function aiState()
  local ok, st = pcall(function() return G("ai").getState() end)
  if ok and type(st) == "table" then return st end
  local ai = G("ai")
  if type(ai) == "table" then return ai end
  return nil
end

local function aiMode()
  local st = aiState()
  return st and st.mode or nil
end

local function aiDriving()
  local ok, v = pcall(function() return G("ai").isDriving() end)
  return ok and v == true
end

local function inputState(itype)
  local inp = G("input")
  local st = type(inp) == "table" and type(inp.state) == "table" and inp.state[itype]
  if type(st) == "table" then return st end
  return nil
end

local function filterPad()
  local f = G("FILTER_PAD")
  if f == nil then return DEFAULT_FILTER_PAD end
  return f
end

-- The run's channels in input.lastInputs["local"] right now (a copy; nil
-- entries when missing). pollTick compares against it.
local function localInputsNow()
  local vi = vinput()
  local li = vi and vi.lastLocalInputs()
  local out = {}
  if li then
    for _, k in ipairs(CHANNELS) do out[k] = li[k] end
  end
  return out
end

-- Transport -------------------------------------------------------------------

-- Never raises: a messaging error must not block a handover (6.2 step 7).
local function send(kind, runId, fields)
  local tbl = fields or {}
  if kind == "dec" then tbl.decision_kind = tbl.kind end
  if kind == "maneuver" then tbl.maneuver_kind = tbl.kind end
  tbl.kind, tbl.run_id, tbl.veh_id, tbl.vframe, tbl.state = kind, runId, vehId(), vframe, currentState()
  local ok, s = pcall(serialize, tbl)
  if not ok then s = serialize({kind = "error", where = "serialize", msg = str(s), run_id = runId, vframe = vframe}) end
  local o = G("obj")
  if not o then return false end
  return pcall(function() o:queueGameEngineLua(GE_PREFIX .. s .. GE_SUFFIX) end)
end

local function flushCost()
  local row = cost:flush()
  if not row then cost:reset() return end
  row.side, row.driver = "veh", cost.driver or "manual"
  send("cost", cost.runId, row)
end

local function costRun(r)
  local id = r and r.id
  if cost.runId == id then return end
  flushCost()
  cost.runId, cost.driver = id, cost.driverName(r and r.driver)
end

local function sendError(where, err, runId)
  send("error", runId or (run and run.id), {where = where, msg = str(err)})
end

-- One handover step; an error is kept for later and never stops the others.
local function step(where, fn, ...)
  local ok, err = pcall(fn, ...)
  if not ok then stepErrors[#stepErrors + 1] = {where = where, msg = str(err)} end
end

local function flushStepErrors(runId)
  local list = stepErrors
  stepErrors = {}
  for _, e in ipairs(list) do sendError(e.where, e.msg, runId) end
end

local function guarded(fn)
  local vi = vinput()
  if vi then return vi.runGuarded(fn) end
  local ok, err = pcall(fn)
  if not ok then stepErrors[#stepErrors + 1] = {where = "guarded", msg = str(err)} end
  return ok
end

local function rawEvent(itype, value, filter, angle, lockType, source)
  local vi = vinput()
  if vi then
    local ok, err = vi.rawEvent(itype, value, filter, angle, lockType, nil, source)
    if not ok then error(err, 0) end
    return
  end
  G("input").event(itype, value, filter, angle, lockType, nil, source)
end

-- Profile (docs/v0.3.5-grip-plan.md 3.1) --------------------------------------

-- The start's opts.profile checked, or nil (no profile: nothing is sent).
local function profileOf(opts)
  local p = type(opts) == "table" and opts.profile or nil
  if p == nil then return nil, nil end
  return PROFILE.validate(p)
end

local function freezeProfile(r, why)
  if not r.profile or r.profileFrozen then return end
  r.profileFrozen = true
  send("profile_frozen", r.id, {why = why})
end

-- Damage PROFILE_FREEZE_DAMAGE above the run's start freezes the profile.
local function profileDamage(r)
  if not r.profile or r.profileFrozen then return end
  local d = damageNow()
  if not d then return end
  if r.profileDamage0 == nil or d < r.profileDamage0 then r.profileDamage0 = d return end
  if d - r.profileDamage0 >= PROFILE_FREEZE_DAMAGE then freezeProfile(r, "damage") end
end

local function sendProfile(r, final)
  profileDamage(r)
  if not r.profile or r.profileFrozen or not r.profileStarted then return end
  send("profile", r.id, {profile = r.profile, final = final or nil})
end

-- The run drives: one more run in the profile.
local function profileStart(r)
  if not r.profile or r.profileStarted then return end
  r.profileStarted, r.profileAge = true, 0
  if r.driver == "profile" then return end -- a profiling move is no drive
  local st = r.profile.stats
  st.runs = st.runs + 1
end

-- The end of the run's driving (parked or ended): the last profile message,
-- queued before the end message. Once per run.
local function profileEnd(r)
  if r.profileDone then return end
  r.profileDone = true
  sendProfile(r, true)
end

-- Per frame (sim time): km while the car drives itself, the periodic message.
local function profileTick(r, dt)
  if not r.profile or r.ended or r.profileDone or dt <= 0 then return end
  profileDamage(r)
  if r.profileFrozen or not r.profileStarted then return end
  if PROFILE_DRIVING[r.state] and r.driver ~= "profile" then
    local st = r.profile.stats
    st.km = st.km + vehicleSpeed() * dt / 1000
  end
  r.profileAge = (r.profileAge or 0) + dt
  if r.profileAge >= PROFILE_SEND_S then
    r.profileAge = 0
    sendProfile(r, false)
  end
end

-- Handover steps (6.2) --------------------------------------------------------

-- Every end: the back-end stops writing for this run before the player's
-- state is restored (docs/v0.3-plan.md 5.5, central stop). Idempotent.
local function endRun(r)
  r.ended = true
  r.state = MANUAL
  if run == r then run = nil end
  resetSampling()
  local b = backendOf(r)
  if b then step("driver_stop", b.stopped, r, ctx) end
  -- a car the own driver's back-off left in R leaves it now, before the
  -- player's inputs and gearbox mode (fearless_vgear.leaveReverse)
  local vg = G("fearless_vgear")
  if vg and vg.leaveReverse then step("leave_reverse", vg.leaveReverse, r.id) end
  -- after the back-end's stop: its last learning observations (fearless_vlearn.finish) are in the final profile
  profileEnd(r)
  if not cost.inFrame then costRun(run) end
end

-- Step 2: unless the AI already stopped itself (disabled and not driving).
local function disableAi()
  if aiMode() == "disabled" and not aiDriving() then return end
  G("ai").setMode("disabled")
end

-- Step 3: the player's last local value with that channel's own metadata;
-- FILTER_PAD when nothing was recorded. Never an artificial DIRECT.
local function playerWrite(itype, valueOverride)
  local vi = vinput()
  local m = vi and vi.playerMeta(itype)
  local value = valueOverride
  if value == nil then value = m and m.value or 0 end
  local filter = m and m.filter
  if filter == nil then filter = filterPad() end
  rawEvent(itype, value, filter, m and m.angle, m and m.lockType, PLAYER_SOURCE)
end

-- Step 4: steering continues from the AI's current angle at the player's
-- filter rate (both smoothers: the player's filter is not always known).
local function presetSteeringSmoothers()
  local s = electric("steering_input")
  local st = inputState("steering")
  if type(s) ~= "number" or not st then return end
  if st.smootherKBD and st.smootherKBD.set then st.smootherKBD:set(s) end
  if st.smootherPAD and st.smootherPAD.set then st.smootherPAD:set(s) end
end

-- PARKED: Fearless Driver's own parking brake; the smoothers continue from the
-- current value so the brake never dips while ownership changes.
local function ownParkingBrake()
  local st = inputState("parkingbrake")
  local cur = electric("parkingbrake_input")
  if st and type(cur) == "number" then
    if st.smootherKBD and st.smootherKBD.set then st.smootherKBD:set(cur) end
    if st.smootherPAD and st.smootherPAD.set then st.smootherPAD:set(cur) end
  end
  rawEvent("parkingbrake", 1, filterPad(), nil, nil, OWN_SOURCE)
end

-- The gearbox mode saved before driveUsingPath (the game AI does not save
-- it on that path, docs/v0.2-plan.md 3.1).
local function setGearboxMode(mode)
  local c = G("controller")
  local main = c and c.mainController
  if main and main.setGearboxMode then main.setGearboxMode(mode) end
end

-- The selector an auto-gear run changed first (fearless_vgear, in the
-- realistic mode), then the player's mode. PE fix 3 (Codex): an electric
-- car's selector is not restored when the player's mode is arcade: BeamNG's
-- arcade logic (shiftLogic electricMotor.lua:350-357) drops a restored P at
-- a standstill to N on its first frame with no brake on that frame (on a
-- slope the car could roll with the parking brake off); left in D it applies
-- its auto brake on that first frame and holds the car in N.
local function restoreGearbox(r)
  local vg = G("fearless_vgear")
  if vg and vg.restoreSelector then vg.restoreSelector(r.id, r.gearboxSaved == "arcade") end
  if r.gearboxSaved ~= nil then setGearboxMode(r.gearboxSaved) end
  -- (again after the mode: its change cuts a shift under way off)
  if vg and vg.leaveReverse then vg.leaveReverse(r.id) end
end

-- After a foreign AI took a run: the player's mode once the AI is disabled
-- (it kept the run's arcade and may restore that as its own saved mode).
-- Returns the mode it set: electrics.gearboxMode follows only in the
-- controller phase.
local function restorePendingGearbox()
  if pendingGearbox == nil or aiMode() ~= "disabled" then return nil end
  local mode = pendingGearbox
  pendingGearbox = nil
  step("gearbox", setGearboxMode, mode)
  return mode
end

-- Steps 2-5 and the gearbox. parking: "player" (overrides.parkingbrake, else
-- off), "own" (PARKED: 1 with source "fearless") or nil (left alone). `skip`:
-- the channels the player just moved (the forwarded call writes them).
-- The parking brake is never the player's recorded value: the game's spawn
-- write (input.event, 1) is recorded but a toggle release (input.toggleEvent)
-- is not, so that value can be a stale 1 at speed.
local function applyPlayerState(r, parking, overrides, skip)
  overrides, skip = overrides or {}, skip or {}
  step("disable", disableAi)
  for _, k in ipairs({"steering", "throttle", "brake"}) do
    if not skip[k] then step("restore_" .. k, playerWrite, k, overrides[k]) end
  end
  if parking == "player" then
    if not skip.parkingbrake then
      step("restore_parkingbrake", playerWrite, "parkingbrake", overrides.parkingbrake or 0)
    end
  elseif parking == "own" then step("own_parkingbrake", ownParkingBrake) end
  step("smoothers", presetSteeringSmoothers)
  step("gearbox", restoreGearbox, r)
end

-- Full handover to MANUAL without a player call to forward (button, GE
-- stop/disable, reset, failed start, poll). A run still STARTING gives the
-- parking brake back as it was at the start unless the player's own input
-- (poll overrides) ended it; a player takeover always leaves it off.
local function handOver(r, overrides)
  if overrides == nil and r.state == STARTING then overrides = {parkingbrake = r.pbAtStart} end
  guarded(function()
    endRun(r)
    applyPlayerState(r, "player", overrides)
  end)
end

local function startEffective(runId, itype, value)
  if type(value) ~= "number" then return end
  pendingEffective = {runId = runId, itype = itype, value = value, vframe = vframe,
    base = prevElec[itype .. "_input"], age = 0}
end

-- State transitions -------------------------------------------------------------

local function endHandOver(r, reason)
  handOver(r)
  send("stopped", r.id, {reason = reason})
  flushStepErrors(r.id)
end

-- A back-end that fails to begin its stop would keep driving in STOPPING
-- (which skips the watchdog and the crash guard): the player gets the car.
local function beginStop(r, reason)
  if not guarded(function() backendOf(r).beginStop(r, reason, ctx) end) then
    endHandOver(r, "driver_error")
    return
  end
  r.state = STOPPING
  r.reverseAge = 0
  r.recoverCancelled = nil
  -- the back-end's details of this stop (fearless_vown's off_road: lat, dev, hw, ...)
  local msg, info = {reason = reason}, r.stopInfo
  r.stopInfo = nil
  if type(info) == "table" then
    for key, v in pairs(info) do
      if msg[key] == nil then msg[key] = v end
    end
  end
  send("stopping", r.id, msg)
  flushStepErrors(r.id)
end

local function enterParked(r, reason)
  local before = localInputsNow()
  guarded(function()
    step("driver_stop", backendOf(r).stopped, r, ctx)
    applyPlayerState(r, "own")
  end)
  r.state = PARKED
  -- The own writes become the poll's baseline; a player change since the
  -- previous poll (a channel the own writes left alone) still counts. A
  -- bypass-path change on a channel the own writes overwrite (throttle in
  -- this very frame) is lost; the player's next hooked input releases.
  local after, prev = localInputsNow(), r.pollSeen or {}
  local seen = {}
  for _, k in ipairs(CHANNELS) do
    if after[k] == before[k] then seen[k] = prev[k] else seen[k] = after[k] end
  end
  r.pollSeen = seen
  profileEnd(r)
  send("parked", r.id, {reason = reason})
  flushStepErrors(r.id)
end

-- Another AI mode took the car. ai.setMode("stop") from "disabled" (the own
-- driver's mode) starts no AI loop (ai.lua setMode), so nobody would write
-- the inputs and the own driver's last frame would stay: a full handover.
-- A driving foreign AI keeps the run's arcade gearbox; the player's mode
-- comes back when that AI is disabled (restorePendingGearbox).
local function endForeign(r)
  if (r.driver == "own" or r.driver == "profile") and aiMode() == "stop" then
    handOver(r)
  else
    endRun(r)
    if r.gearboxSaved ~= nil then pendingGearbox = r.gearboxSaved end
  end
  send("stopped", r.id, {reason = "foreign_ai"})
  flushStepErrors(r.id)
end

local function endAiDisabled(r)
  step("gearbox", restoreGearbox, r)
  endRun(r)
  send("stopped", r.id, {reason = "ai_disabled"})
  flushStepErrors(r.id)
end

local function failStart(r, reason)
  handOver(r)
  send("refused", r.id, {reason = reason or "route_failed"})
  flushStepErrors(r.id)
end

-- A back-end's end of the run (stall, reversing, driver error): the player
-- gets the car at once (endHandOver above).

-- The actions a back-end returns (vgame.lua header).
local ACTIONS = {
  started = function(r)
    r.state = DRIVING
    profileStart(r)
    send("started", r.id, {gearbox_saved = r.gearboxSaved, drv = r.driver})
  end,
  recover = function(r, attempt)
    if r.state ~= STOPPING then return end
    r.state, r.reverseAge = DRIVING, 0
    send("recover", r.id, {reason = "lost_control", attempt = attempt})
  end,
  fail = failStart, stop = beginStop, park = enterParked, handover = endHandOver,
  foreign = endForeign, ai_disabled = endAiDisabled,
}

local function act(r, action, reason)
  local fn = action and ACTIONS[action]
  if fn and run == r and not r.ended then fn(r, reason) end
end

-- PARKED release: parking brake 0 with the player's own filter -> MANUAL.
local function releaseParked(r)
  endRun(r)
  step("release_parkingbrake", playerWrite, "parkingbrake", 0)
end

-- Player input (called by fearless_vinput for every player call) ----------------

local function playerValue(itype, fallback)
  local st = inputState(itype)
  if st and type(st.val) == "number" then return st.val end
  return fallback
end

local function parkedInput(r, via, itype, value, info)
  if itype == "throttle" and (via == "event" or via == "padAccelerateBrake")
    and type(value) == "number" and value > PEDAL_THRESHOLD then
    return "takeover", function() releaseParked(r) end, function()
      send("released", r.id, {reason = "throttle"})
      flushStepErrors(r.id)
    end
  end
  if itype ~= "parkingbrake" then return "pass" end
  if via == "toggleEvent" then
    -- The toggle's own result, computed before any own write; the toggle
    -- itself is never forwarded (disable + toggle would set it again).
    local result = info and info.toggleResult
    if result ~= nil and result ~= 0 then return "drop" end
    return "takeover", function() releaseParked(r) end, function()
      send("released", r.id, {reason = "parkingbrake_toggle"})
      flushStepErrors(r.id)
    end, true
  end
  if type(value) == "number" and abs(value) > PEDAL_THRESHOLD then
    -- Analog handbrake above the threshold: the player's value is forwarded.
    return "takeover", function() endRun(r) end, function()
      send("released", r.id, {reason = "parkingbrake_analog"})
    end
  end
  -- Rest position or the game's own release below the threshold: ignored so
  -- Fearless Driver's parking brake holds.
  return "drop"
end

-- A toggle's result written the way the game's toggleEvent writes it
-- (vehicle/input.lua toggleEvent: val = result, filter = 0).
local function applyToggle(itype, result)
  local st = inputState(itype)
  if not st then error("input.state." .. tostring(itype) .. " missing", 0) end
  st.val = result
  st.filter = 0
end

local function isTakeover(via, itype, value)
  local limit = THRESHOLD[itype]
  if not limit then return false end
  if via == "toggleEvent" then return true end
  return type(value) == "number" and abs(value) > limit
end

-- 0.4.4 P1i 3: the car in R because of a back-off (fearless_vgear.revHold):
-- no throttle through, the brake held (the idle frame, revHoldStep).
local function revHold()
  local vg = G("fearless_vgear")
  return vg ~= nil and vg.revHold ~= nil and vg.revHold() == true
end

-- While held: throttle 0 and the brake full (own writes, the player's values
-- recorded meanwhile). 0.4.4 P6b 4 (Codex review A of c8f9311: once it
-- ended the recorded 90 % throttle came back at once when N was seen):
-- nothing recorded is restored - the throttle stays 0 and the player's
-- throttle applies once it changes (a fresh press: its next event); the
-- brake stays full while the car still rolls ("settle", over REV_SETTLE_V)
-- and goes back to the player's recorded brake once it stands or the
-- player's throttle or brake changes (revHoldInput).
local revHeld = false -- false | "held" | "settle"
local REV_SETTLE_V = 0.3
local function revHoldWrite(on)
  if on then
    revHeld = "held"
    rawEvent("throttle", 0, filterPad(), nil, nil, OWN_SOURCE)
    rawEvent("brake", 1, filterPad(), nil, nil, OWN_SOURCE)
  elseif revHeld == "held" then
    revHeld = "settle"
    rawEvent("throttle", 0, filterPad(), nil, nil, OWN_SOURCE)
  end
  if revHeld == "settle" then
    local v = electric("wheelspeed") or electric("airspeed")
    if type(v) == "number" and math.abs(v) > REV_SETTLE_V then
      rawEvent("brake", 1, filterPad(), nil, nil, OWN_SOURCE)
    else
      revHeld = false
      playerWrite("brake")
    end
  end
end

-- The player's throttle or brake without a run ends the settle (their input applies from it).
local function revHoldInput(itype)
  if revHeld == "settle" and (itype == "throttle" or itype == "brake") then
    revHeld = false
    if itype == "throttle" then playerWrite("brake") end
  end
end

-- Every frame without a run.
local function revHoldStep() revHoldWrite(revHold()) end

local function onPlayerInput(via, itype, value, info)
  local r = run
  if not r or r.ended then
    if itype == "throttle" and revHold() then return "drop" end
    revHoldInput(itype)
    return "pass"
  end
  -- q99: the game's own crash brake is not the owner: the run stops and parks itself
  if type(info) == "table" and info.crashBrake and (r.state == PARKED or OWNED_DRIVING[r.state]) then return "drop" end
  if r.state == PARKED then return parkedInput(r, via, itype, value, info) end
  if not OWNED_DRIVING[r.state] or not isTakeover(via, itype, value) then return "pass" end
  local prev = r.state
  local moved = {[itype] = true}
  if via == "padAccelerateBrake" then moved.throttle, moved.brake = true, true end
  -- A toggle with a known result is not forwarded: the AI's disable writes
  -- the parking brake 0 first, so the forwarded toggle would always give 1
  -- (also when the AI had set it to 1 and the player meant release). The
  -- toggle's own result (computed before any own write) is written instead.
  local toggleResult = via == "toggleEvent" and type(info) == "table" and info.toggleResult or nil
  local ownToggle = type(toggleResult) == "number"
  -- (the throttle not forwarded while the back-off's R holds: no backwards drive)
  local noThr = itype == "throttle" and revHold()
  return "takeover", function()
    endRun(r)                                  -- step 1 (vinput holds the guard)
    applyPlayerState(r, "player", nil, moved)  -- steps 2-5
    if ownToggle then step("toggle_" .. tostring(itype), applyToggle, itype, toggleResult) end
    if noThr then revHoldWrite(true) end
  end, function()
    local v = value
    if via ~= "event" then v = playerValue(itype, value) end
    send("override", r.id, {via = via, itype = itype, value = v, prev_state = prev})
    startEffective(r.id, itype, v)
    flushStepErrors(r.id)
  end, ownToggle or noThr
end

-- Commands (GE -> vehicle, docs/v0.2-plan.md 5.1) ------------------------------

local function matches(runId)
  if run and runId ~= nil and run.id == runId then return run end
  staleCommands = staleCommands + 1
  return nil
end

local function refuse(runId, reason)
  send("refused", runId, {reason = reason})
end

local function localValue(itype)
  local vi = vinput()
  local li = vi and vi.lastLocalInputs()
  if li and type(li[itype]) == "number" then return li[itype] end
  local m = vi and vi.playerMeta(itype)
  return m and m.value or 0
end

-- Another system has locked one of the run's channels to its own sources
-- (vehicle/input.lua setAllowedInputSource, e.g. FFB calibration): the
-- AI's or the player's writes might not reach input.state.
local function inputLocked()
  local inp = G("input")
  local a = type(inp) == "table" and inp.allowedInputSources
  if type(a) ~= "table" then return false end
  for _, k in ipairs(CHANNELS) do
    if a[k] ~= nil then return true end
  end
  return false
end

-- The parking brake is a state, not a held control: a start with it on is
-- fine (the AI writes its own value every frame). Its lastInputs value can
-- also be stale (toggleEvent writes input.state only).
local function inputHeld()
  for _, k in ipairs(HELD_CHANNELS) do
    if abs(localValue(k)) > THRESHOLD[k] then return true end
  end
  return false
end

local function aggressionOf(opts)
  return type(opts) == "table" and type(opts.aggression) == "number" and opts.aggression or nil
end

-- opts.driver: "own" (fearless_vown, which needs opts.path), "profile"
-- (fearless_vprofile, which needs opts.plan) or the game AI.
function M.start(runId, nodes, opts)
  stopWatch("run") -- a run never shares the car with a watch (fearless_vtraffic is the run's from here)
  if type(runId) ~= "string" then staleCommands = staleCommands + 1 return end
  if run and run.state ~= PARKED then refuse(runId, "busy") return end
  local d = type(opts) == "table" and opts.driver or nil
  local driver = (d == "own" or d == "profile") and d or "game"
  local b = G(BACKENDS[driver])
  local why = b and b.check(nodes, opts, ctx) or (not b and "no_driver")
  if why then refuse(runId, why) return end
  if inputHeld() then refuse(runId, "input_held") return end
  if aiMode() ~= "disabled" or inputLocked() then refuse(runId, "foreign_ai") return end
  if run then endRun(run) end -- a PARKED run ends: the new driver takes the parking brake
  local restored = restorePendingGearbox()
  local r = {id = runId, driver = driver, state = STARTING, startedBy = "fearless",
    gearboxSaved = restored or electric("gearboxMode"), startAge = 0, proofFrames = 0, pollSeen = localInputsNow(),
    pbAtStart = playerValue("parkingbrake", 0), aggression = aggressionOf(opts)}
  local profile, profileWhy = profileOf(opts)
  r.profile, r.profileDamage0 = profile, damageNow()
  costRun(r)
  run = r
  if profileWhy then sendError("profile", "invalid profile: " .. tostring(profileWhy), runId) end
  resetSampling()
  hbAge, lastGeFrame = 0, nil
  local vi = vinput()
  if vi then vi.takeAiWrites() vi.takeOwnWrites() end
  local ok, started, why = cost:measure("run", pcall, b.start, r, nodes, opts, ctx)
  if not ok then sendError("driver_start", started, runId) end
  if not (ok and started) then failStart(r, ok and why or nil) end
end

function M.release(runId, reason)
  local r = matches(runId)
  if not r then return end
  reason = type(reason) == "string" and reason or "button"
  if r.state == PARKED then
    guarded(function() releaseParked(r) end)
  else
    handOver(r)
  end
  send("released", r.id, {reason = reason})
  flushStepErrors(r.id)
end

function M.stop(runId, reason)
  local r = matches(runId)
  if not r then return end
  reason = type(reason) == "string" and reason or "ge_stop"
  if r.state == DRIVING then beginStop(r, "ge_stop") return end
  if r.state == STOPPING then
    r.recoverCancelled = true
    return
  end
  if r.state == STARTING then handOver(r)
  else endRun(r) end -- PARKED: the car stays parked, nothing is written
  send("stopped", r.id, {reason = reason})
  flushStepErrors(r.id)
end

function M.disable(runId, reason)
  local r = matches(runId)
  if not r then return end
  reason = type(reason) == "string" and reason or "disable"
  if r.state == PARKED then endRun(r) else handOver(r) end
  send("stopped", r.id, {reason = reason})
  flushStepErrors(r.id)
end

function M.heartbeat(runId, geFrame)
  if not matches(runId) then return end
  -- Old and late beats never count. Only a lost-control stop can recover.
  if type(geFrame) == "number" and lastGeFrame ~= nil and geFrame <= lastGeFrame then return end
  lastGeFrame = geFrame
  hbAge = 0
end

-- Driver-specific commands (vgame: setStopPoint, routeDone, reroute,
-- setAggression; vown: setPath, setCap, setLevel) go to the run's back-end; a driver without
-- the command ignores it.
local function forward(name)
  return function(runId, ...)
    local r = matches(runId)
    local fn = r and backendOf(r)[name]
    if fn then act(r, fn(r, ctx, ...)) end
  end
end
for _, name in ipairs({"setStopPoint", "routeDone", "reroute", "setAggression", "setPath", "setCap", "setLevel"}) do
  M[name] = forward(name)
end

-- The shadow log of manual driving (fearless_vwatch): GE's watch start, its
-- windows (setPath's arguments) and its stop; ignored while a run exists.
function M.watchStart(id, opts)
  local vw = vwatch()
  if run or not vw then return end
  vw.start(id, opts, ctx, simT)
end

function M.watchPath(id, seq, pts, goalDist, lanes, rhd, junctions)
  local vw = vwatch()
  if run or not vw then return end
  vw.setPath(id, seq, pts, goalDist, lanes, rhd, junctions, simT, ctx)
end

function M.watchStop(why) stopWatch(type(why) == "string" and why or "off") end

-- One watch frame, only by hand (no foreign AI, no input lock); an error
-- stops the watch with one w_stop {why = "error"}.
local function watchTick()
  local vw = vwatch()
  if not (vw and vw.state()) or aiMode() ~= "disabled" or inputLocked() then return end
  local ok, err = pcall(vw.tick, ctx, simT)
  if not ok then pcall(vw.stop, "error", ctx, tostring(err), simT) end
end

-- GE opened a new log file: restart the cost window and the input_meta baseline.
function M.resetSampling()
  resetSampling()
  cost:reset()
end

function M.status(reqId)
  local r = run
  send("status", r and r.id, {req_id = reqId, ai_mode = aiMode(), stale_commands = staleCommands,
    run = r and {id = r.id, drv = r.driver, state = r.state, gearbox_saved = r.gearboxSaved} or nil})
end

-- The GE profiler's priors query (docs/briefs/task-9.3-design.md 2): the car
-- answers with fearless_vown's priors for opts.profile; refuses nothing.
function M.priors(reqId, opts)
  local profile = type(opts) == "table" and opts.profile ~= nil and PROFILE.validate(opts.profile) or nil
  local own = G("fearless_vown")
  local ok, p = false, nil
  if own and own.priors then ok, p = pcall(own.priors, profile) end
  if not ok then
    if own then sendError("priors", p) end
    p = nil
  end
  send("priors", run and run.id, {req_id = reqId, priors = p})
end

-- Ctrl+R fallback (6.5): GE has checked the 5 s limit.
function M.reclaimStop(vehIdArg, runId, gearboxMode)
  stopWatch("run")
  if run or vehIdArg == nil or vehIdArg ~= vehId() or type(runId) ~= "string" or aiMode() ~= "manual" then
    staleCommands = staleCommands + 1
    return
  end
  local r = {id = runId, driver = "game", state = STOPPING, startedBy = "fearless", gearboxSaved = gearboxMode,
    startAge = 0, proofFrames = 0}
  run = r
  resetSampling()
  beginStop(r, "reclaim")
end

-- Per-frame checks -------------------------------------------------------------

-- Shared guards: the back-ends call them through ctx and return the action.

-- Backwards faster than REVERSE_SPEED for REVERSE_S of sim time (a frozen
-- brake in the arcade gearbox drives the car backwards; ai.lua's stop mode
-- keeps running a reverse manoeuvre while it has a route): hand over.
local function reverseGuard(r)
  local fv = forwardVelocity()
  if fv and fv < REVERSE_SPEED then r.reverseAge = (r.reverseAge or 0) + ctx.simDt else r.reverseAge = 0 end
  if r.reverseAge > REVERSE_S then return "handover", "reversing" end
  return nil
end

-- A crash: beamstate.damage up by CRASH_DAMAGE within CRASH_WINDOW_S of sim
-- time, or an impact: up by IMPACT_DAMAGE within IMPACT_S while the speed
-- falls by IMPACT_DV or to a stop in the same span (the damage and the speed
-- loss belong together: an old knock and a later hard braking are not one).
-- A light knock that leaves the car moving (the customer's choice: the run
-- goes on) is neither. r.damageHist: {age, damage, v} oldest first (damage
-- only grows; a drop starts the history again).
local function crashGuard(r)
  local simDt = ctx.simDt
  if simDt <= 0 then return nil end -- paused: nothing changes, the history must not grow
  local d = damageNow()
  if not d then return nil end
  local v = vehicleSpeed()
  local h = r.damageHist or {}
  if h[#h] and d < h[#h].damage then h = {} end
  for _, e in ipairs(h) do e.age = e.age + simDt end
  while h[1] and h[1].age > CRASH_WINDOW_S do table.remove(h, 1) end
  h[#h + 1] = {age = 0, damage = d, v = v}
  r.damageHist = h
  local rise = d - h[1].damage
  if rise >= CRASH_DAMAGE then
    freezeProfile(r, "crash")
    return "stop", "crash"
  end
  local d0, vTop = nil, 0
  for _, e in ipairs(h) do
    if e.age <= IMPACT_S then d0, vTop = d0 or e.damage, math.max(vTop, e.v) end
  end
  if d0 and d - d0 >= IMPACT_DAMAGE
    and (vTop - v >= IMPACT_DV or (v < IMPACT_STOP_V and vTop >= IMPACT_FROM_V)) then
    freezeProfile(r, "crash")
    return "stop", "crash"
  end
  return nil
end

ctx.send, ctx.sendError, ctx.aiMode, ctx.aiDriving, ctx.inputState, ctx.electric, ctx.speed, ctx.vinput =
  send, sendError, aiMode, aiDriving, inputState, electric, vehicleSpeed, vinput
ctx.reverse, ctx.crash = reverseGuard, crashGuard
function ctx.watchdog() return hbAge > WATCHDOG_S end

local function tickRun(r)
  if r.state == PARKED then
    if ctx.mode ~= "disabled" then endForeign(r) end
    return
  end
  local b = backendOf(r)
  local ok, a, why
  if r.state == STARTING then
    if ctx.live then r.startAge = r.startAge + ctx.realDt end
    ok, a, why = pcall(b.proof, r, ctx)
    if ok and not a and r.startAge > STARTING_PROOF_S then a, why = "fail", b.FAIL_REASON end
  else
    ok, a, why = pcall(b.tick, r, ctx)
  end
  -- A driver that errors writes nothing more: its last inputs would freeze.
  if not ok then sendError("driver", a, r.id) a, why = "handover", "driver_error" end
  act(r, a, why)
end

-- Fallback detection: input.lastInputs["local"] (paths that bypass the hooks).
-- Only a value that changed since the previous poll counts: lastInputs can
-- hold a stale value (toggleEvent writes input.state only, e.g. the parking
-- brake set by the game on spawn and released by the player's toggle).
-- A new value equal to the stale one is not seen; the known player
-- parking-brake paths go through the hooked input.event / toggleEvent.
local function pollTick()
  local r = run
  if not r then return end
  local seen = r.pollSeen or {} -- restored run (Ctrl+R) or reclaim: like an absolute check
  local li = localInputsNow()
  r.pollSeen = li
  local changed = {}
  for _, k in ipairs(CHANNELS) do
    if li[k] ~= seen[k] then changed[k] = li[k] end
  end
  if r.state == PARKED then
    local t, pb = changed.throttle, changed.parkingbrake
    if type(t) == "number" and t > PEDAL_THRESHOLD then
      guarded(function() releaseParked(r) end)
      send("released", r.id, {reason = "throttle"})
    elseif type(pb) == "number" and abs(pb) > PEDAL_THRESHOLD then
      guarded(function()
        endRun(r)
        step("restore_parkingbrake", playerWrite, "parkingbrake", pb)
      end)
      send("released", r.id, {reason = "parkingbrake_analog"})
    end
    flushStepErrors(r.id)
    return
  end
  if not OWNED_DRIVING[r.state] then return end
  for _, k in ipairs(CHANNELS) do
    local v = changed[k]
    if type(v) == "number" and abs(v) > THRESHOLD[k] then
      local prev = r.state
      handOver(r, {[k] = v})
      send("override", r.id, {via = "poll", itype = k, value = v, prev_state = prev})
      pendingEffective = {runId = r.id, itype = k, value = v, vframe = vframe,
        base = electric(k .. "_input"), age = 0}
      flushStepErrors(r.id)
      return
    end
  end
end

-- takeover_effective: the first frame where the player's value is visible
-- in electrics (reached it, or moved from the pre-override value towards it).
local function effectiveTick(realDt)
  local p = pendingEffective
  if not p then return end
  local e = electric(p.itype .. "_input")
  if type(e) == "number" then
    local reached = abs(e - p.value) <= EFFECTIVE_TOLERANCE
    local moved = type(p.base) == "number" and (p.value - p.base) * (e - p.base) > 0
      and abs(e - p.base) > EFFECTIVE_TOLERANCE
    if reached or moved then
      pendingEffective = nil
      send("takeover_effective", p.runId, {itype = p.itype, override_vframe = p.vframe})
      return
    end
  end
  p.age = p.age + realDt
  if p.age > EFFECTIVE_MAX_S then pendingEffective = nil end
end

-- After Ctrl+R the AI's fields were restored after our onDeserialize, so
-- the restored run acts here (6.5).
local function reloadTick()
  pendingReload = false
  local r = run
  if not r then return end
  if r.state == PARKED then
    guarded(function()
      step("own_parkingbrake", ownParkingBrake)
      step("gearbox", restoreGearbox, r)
    end)
    flushStepErrors(r.id)
    return
  end
  act(r, backendOf(r).reload(r, ctx))
end

-- Samples (docs/v0.2-plan.md 7, car-side fields) --------------------------------

local function basis(f, u)
  if not f or not u then return nil end
  local lf = sqrt(f[1] * f[1] + f[2] * f[2] + f[3] * f[3])
  if lf < 1e-9 then return nil end
  f = {f[1] / lf, f[2] / lf, f[3] / lf}
  local d = u[1] * f[1] + u[2] * f[2] + u[3] * f[3]
  u = {u[1] - d * f[1], u[2] - d * f[2], u[3] - d * f[3]}
  local lu = sqrt(u[1] * u[1] + u[2] * u[2] + u[3] * u[3])
  if lu < 1e-9 then return nil end
  u = {u[1] / lu, u[2] / lu, u[3] / lu}
  return {f = f, l = {u[2] * f[3] - u[3] * f[2], u[3] * f[1] - u[1] * f[3], u[1] * f[2] - u[2] * f[1]}, u = u}
end

local function toLocal(v, b)
  local function dot(a) return v[1] * a[1] + v[2] * a[2] + v[3] * a[3] end
  return {dot(b.f), dot(b.l), dot(b.u)}
end

local function wheelSpeeds()
  local ok, list = pcall(function()
    local w, out = G("wheels").wheels, {}
    local i = w[0] ~= nil and 0 or 1
    while w[i] ~= nil do
      out[#out + 1] = w[i].wheelSpeed
      i = i + 1
    end
    return out
  end)
  if ok then return list end
  return nil
end

-- Values per channel, plus {filter, source} metadata of the channels whose
-- metadata differs from `last` (all of them when `last` is nil). Also returns
-- the full current metadata for the next call.
local function requestedInputs(last)
  local vals, changed, cur, any = {}, {}, {}, false
  for _, k in ipairs(SAMPLE_INPUTS) do
    local st = inputState(k)
    if st then
      vals[k] = st.val
      cur[k] = {filter = st.filter, source = st.source}
      local l = last and last[k]
      if not l or l.filter ~= st.filter or l.source ~= st.source then
        changed[k], any = cur[k], true
      end
    end
  end
  return vals, any and changed or nil, cur
end

local function localInputs()
  local vi = vinput()
  local li = vi and vi.lastLocalInputs()
  if not li then return nil end
  local out = {}
  for _, k in ipairs(SAMPLE_INPUTS) do
    if type(li[k]) == "number" then out[k] = li[k] end
  end
  return out
end

local function isIdle(speed)
  if run then return false end
  if speed >= IDLE_SPEED then return false end
  for _, k in ipairs(IDLE_KEYS) do
    local v = electric(k)
    if type(v) == "number" and abs(v) > IDLE_INPUT then return false end
  end
  return true
end

local function sampleTick(dt)
  local vel, dir, up = objVec("getVelocity"), objVec("getDirectionVector"), objVec("getDirectionVectorUp")
  local speed = vel and sqrt(vel[1] * vel[1] + vel[2] * vel[2] + vel[3] * vel[3]) or vehicleSpeed()
  -- Paused frames (dt 0) would only repeat the previous sample.
  if dt <= 0 or isIdle(speed) then
    samp = nil
    return
  end
  -- 20 Hz: the first sample after a reset goes out at once; later ones when
  -- SAMPLE_INTERVAL of simulated time has accumulated. The remainder carries
  -- over so the average rate stays 20 Hz whatever the frame rate.
  local prev, interval = nil, dt
  if samp then
    samp.acc, samp.since = samp.acc + dt, samp.since + dt
    if samp.acc < SAMPLE_INTERVAL then return end
    samp.acc = samp.acc - SAMPLE_INTERVAL
    if samp.acc >= SAMPLE_INTERVAL then samp.acc = 0 end
    prev, interval = {vel = samp.vel, dir = samp.dir, meta = samp.meta}, samp.since
  else
    samp = {acc = 0}
  end
  samp.since, samp.vel, samp.dir = 0, vel, dir
  dt = interval
  local elec = {}
  for _, k in ipairs(ELEC_KEYS) do elec[k] = electric(k) end
  local inVals, inMeta, inCur = requestedInputs(prev and prev.meta)
  samp.meta = inCur
  local s = {t = simT, dt = dt, driver = OWNED_DRIVING[currentState()] and "ai" or "player",
    input = inVals, input_meta = inMeta, elec = elec, ["local"] = localInputs(), speed = speed,
    wheel_speeds = wheelSpeeds(), gear = electric("gear"), rpm = electric("rpm"),
    pos = objVec("getPosition"), dir = dir}
  -- drv: game / own / player; plan: the own driver's {v, k, f, lat_err, mode}.
  local owned = OWNED_DRIVING[currentState()]
  s.drv = owned and run.driver or "player"
  local okP, plan = pcall(function() return owned and backendOf(run).plan and backendOf(run).plan() end)
  if okP and type(plan) == "table" then s.plan = plan end
  local okD, dmg = pcall(function() return G("beamstate").damage end)
  if okD and type(dmg) == "number" then s.damage = dmg end
  local b = basis(dir, up)
  if b and vel then s.vel_local = toLocal(vel, b) end
  if prev and dt > 0 then
    if b and prev.vel and vel then
      s.acc_local = toLocal({(vel[1] - prev.vel[1]) / dt, (vel[2] - prev.vel[2]) / dt,
        (vel[3] - prev.vel[3]) / dt}, b)
    end
    if prev.dir and dir then
      local d1, d2 = prev.dir, dir
      s.yaw_rate = atan2(d1[1] * d2[2] - d1[2] * d2[1], d1[1] * d2[1] + d1[2] * d2[2]) / dt
    end
  end
  send("sample", run and run.id, s)
end

-- Real time since the previous frame (HighPerfTimer, ms).
local function realFrameDt()
  if timer == nil then
    local hpt = G("HighPerfTimer")
    local ok, t = false, nil
    if type(hpt) == "function" then ok, t = pcall(hpt) end
    timer = ok and t or false
    return DEFAULT_DT
  end
  if not timer then return DEFAULT_DT end
  local ok, ms = pcall(function() return timer:stopAndReset() end)
  -- Clamped on purpose: one hitch frame (e.g. 2 s) must not trip the 0.5 s
  -- watchdog, because GE's heartbeat for that frame arrives one frame late.
  -- A VM that stays slow still trips it within a few frames (0.25 s each).
  if ok and type(ms) == "number" and ms >= 0 then return min(ms / 1000, MAX_DT), ms / 1000 end
  return DEFAULT_DT
end

local function costFrameDt(measuredDt)
  if measuredDt then
    cost.lastFrameClock = nil
    return measuredDt
  end
  local clock = cost.source ~= "os.clock" and cost.clock or os.clockhp
  if not clock then return nil end
  local now, last = clock(), cost.lastFrameClock
  cost.lastFrameClock = now
  return last and now - last or nil
end

local function frame(dt, realDt)
  local live = dt > 0
  local vi = vinput()
  ctx.aiWrites = vi and vi.takeAiWrites() or 0
  ctx.ownWrites = vi and vi.takeOwnWrites and vi.takeOwnWrites() or {}
  ctx.realDt, ctx.simDt, ctx.live, ctx.simT = realDt, dt, live, simT -- simT: the vehicle's clock (also between runs)
  if live then hbAge = hbAge + realDt end
  if pendingReload then reloadTick() end
  if run then
    ctx.mode = aiMode()
    local r = run
    cost:measure("run", tickRun, r)
    if run == r then profileTick(r, dt) end
  else
    restorePendingGearbox()
    cost:measure("manual_watch", watchTick)
    local vg = G("fearless_vgear")
    if vg and vg.idleStep then pcall(vg.idleStep, dt) end
    pcall(revHoldStep)
  end
  pollTick()
  effectiveTick(realDt)
  cost:measure("sample", sampleTick, dt)
end

-- Lifecycle ---------------------------------------------------------------------

function M.updateGFX(dt)
  -- A VM that keeps updating was not reloaded: a later unload is a real one.
  serializedForReload = false
  dt = type(dt) == "number" and dt or 0
  local realDt, measuredDt = realFrameDt()
  costRun(run)
  local wasParked = run and run.state == PARKED
  cost.inFrame = true
  cost:frame(costFrameDt(measuredDt))
  cost:start("frame")
  simT = simT + dt
  local ok, err = xpcall(function() frame(dt, realDt) end, debug and debug.traceback or tostring)
  if not ok then sendError("updateGFX", err) end
  for _, k in ipairs(ELEC_KEYS) do prevElec[k] = electric(k) end
  vframe = vframe + 1
  cost:stop("frame")
  cost.inFrame = false
  if cost.runId ~= (run and run.id) then
    costRun(run)
  elseif cost.seconds >= cost.INTERVAL or (cost.timedFrames == 0 and cost.frames >= cost.INTERVAL / DEFAULT_DT)
    or (not wasParked and run and run.state == PARKED) then
    flushCost()
  end
end

function M.onExtensionLoaded()
  local vi = vinput()
  if vi then vi.setHandler(onPlayerInput) end
  realFrameDt()
end

-- Reset (R/Insert): runs before ai.reset; every owned state hands all four
-- channels back (5.1).
function M.onReset()
  stopWatch("reset")
  flushCost()
  local r = run
  if not r then return end
  pendingReload = false
  handOver(r)
  send("stopped", r.id, {reason = "reset"})
  flushStepErrors(r.id)
end

-- A real unload (not the Ctrl+R one right after onSerialize) hands over.
function M.onExtensionUnloaded()
  flushCost()
  local vi = vinput()
  if vi then vi.setHandler(nil) end
  local r = run
  if not r or serializedForReload then return end
  if r.state == PARKED then endRun(r) else handOver(r) end
  send("stopped", r.id, {reason = "unloaded"})
  flushStepErrors(r.id)
end

-- reason "save" (beamstate save) keeps the VM running; "reload" (Ctrl+R)
-- and the others unload it right after.
function M.onSerialize(reason)
  if reason ~= "save" then serializedForReload = true end
  local r = run
  -- (L1) the own AI's envelope samples not yet saved into the profile it carries
  local own = r and r.driver == "own" and type(r.profile) == "table" and G(BACKENDS.own) or nil
  if own and own.powerFlush then pcall(own.powerFlush, r.profile) end
  return {vframe = vframe, stale_commands = staleCommands, pending_gearbox = pendingGearbox,
    run = r and {id = r.id, driver = r.driver, state = r.state, startedBy = r.startedBy,
      gearboxSaved = r.gearboxSaved, profile = r.profile, profileFrozen = r.profileFrozen,
      profileStarted = r.profileStarted, profileDone = r.profileDone, profileDamage0 = r.profileDamage0,
      profileAge = r.profileAge} or nil}
end

-- onDeserialize (not only onDeserialized): the game would otherwise merge
-- the data into this module table. The AI's fields are restored after
-- this, so the stop itself waits for the next updateGFX.
function M.onDeserialize(d)
  stopWatch("reload")
  if type(d) ~= "table" then return end
  if type(d.vframe) == "number" then vframe = d.vframe end
  if type(d.stale_commands) == "number" then staleCommands = d.stale_commands end
  if type(d.pending_gearbox) == "string" then pendingGearbox = d.pending_gearbox end
  local r = d.run
  if type(r) == "table" and type(r.id) == "string" and type(r.state) == "string" and r.state ~= MANUAL then
    run = {id = r.id, driver = BACKENDS[r.driver] and r.driver or "game", state = r.state,
      startedBy = r.startedBy or "fearless", gearboxSaved = r.gearboxSaved, startAge = 0, proofFrames = 0}
    -- The run's profile survives Ctrl+R (only a valid one).
    local p = type(r.profile) == "table" and PROFILE.validate(r.profile) or nil
    if p then
      run.profile, run.profileFrozen, run.profileStarted, run.profileDone = p, r.profileFrozen == true,
        r.profileStarted == true, r.profileDone == true
      run.profileDamage0 = type(r.profileDamage0) == "number" and r.profileDamage0 or nil
      run.profileAge = type(r.profileAge) == "number" and r.profileAge or 0
    end
    pendingReload = true
    resetSampling()
    hbAge, lastGeFrame = 0, nil
  end
end

return M
