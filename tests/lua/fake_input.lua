-- Fake vehicle `input` module, modelled on the game's lua/vehicle/input.lua
-- (0.40) and the linear temporal smoother of lua/common/filters.lua.
-- Like the game:
--   * input.event only writes input.lastInputs[source] (always) and the
--     input.state fields (when allowedInputSources permits). It never
--     touches electrics.
--   * input.updateGFX (the input phase, once per frame) maps every state to
--     electrics.values[k.."_input"] and input[k]: DIRECT raw, PAD/KBD/KBD2
--     through the per-channel smoothers, "FILTER_AI" smooths steering with the
--     PAD smoother at 4 * rateMult and passes the pedals raw.
--   * kbdSteer / padAccelerateBrake / neutralizeControls call the module's
--     local event, never input.event, so a wrapper on input.event misses them.
-- Approximations (documented, not hidden): the driving assistants
-- (inputStabilization) are off, so understeer rate multipliers stay 1;
-- steering-wheel angle matching for DIRECT with an angle > 0 is not modelled;
-- gravity is 9.81; the steering lock is game.steeringLock (jbeam half range).
local FI = {}

local abs, min, max = math.abs, math.min, math.max

local FILTER_KBD, FILTER_PAD, FILTER_DIRECT, FILTER_KBD2 = 0, 1, 2, 3
FI.FILTER_KBD, FI.FILTER_PAD, FI.FILTER_DIRECT, FI.FILTER_KBD2 = FILTER_KBD, FILTER_PAD, FILTER_DIRECT, FILTER_KBD2

local GRAVITY = 9.81
local KBD_IN_RATE, KBD_OUT_RATE = 2.2, 1.6          -- input.lua defaults
local KBD_UNDERSTEER_MULT, KBD_OVERSTEER_MULT = 0.7, 0.7
local AUTOCENTER_START, AUTOCENTER_END = 0.1, 1.0   -- m/s
local DEFAULT_WHEEL_LOCK = 450                      -- input.lua default before jbeam

local function sign(x) if x > 0 then return 1 elseif x < 0 then return -1 end return 0 end
local function clamp(x, lo, hi) return min(max(x, lo), hi) end

-- Linear temporal smoother (same semantics as newTemporalSmoothing) ----------

local Smoother = {}
Smoother.__index = Smoother

function FI.newSmoother(inRate, outRate, autoCenterRate, startingValue)
  inRate = max(inRate or 1, 1e-307)
  startingValue = startingValue or 0
  return setmetatable({inRate = inRate, outRate = max(outRate or inRate, 1e-307),
    autoCenterRate = max(autoCenterRate or inRate, 1e-307), startingValue = startingValue,
    state = startingValue}, Smoother)
end

-- inRate moves towards the centre, outRate away from it (or from 0); a
-- distinct autoCenterRate applies when the sample is exactly 0.
function Smoother:get(sample, dt)
  local st = self.state
  local dif = sample - st
  local rate
  if self.autoCenterRate ~= self.inRate and sample == 0 then
    rate = self.autoCenterRate
  else
    rate = dif * st >= 0 and self.outRate or self.inRate
  end
  st = st + dif * min(rate * dt / abs(dif), 1)
  self.state = st
  return st
end

function Smoother:getCapped(sample, dt) return clamp(self:get(sample, dt), -1, 1) end

function Smoother:getWithRate(sample, dt, rate)
  local st = self.state
  local dif = sample - st
  st = st + dif * min(rate * dt / (abs(dif) + 1e-307), 1)
  self.state = st
  return st
end

function Smoother:getWithRateCapped(sample, dt, rate) return clamp(self:getWithRate(sample, dt, rate), -1, 1) end
function Smoother:value() return self.state end
function Smoother:set(v) self.state = v end
function Smoother:reset() self.state = self.startingValue end

-- Input module ------------------------------------------------------------------

local function channel(kbd, pad, minLimit)
  return {val = 0, filter = 0, smootherKBD = kbd, smootherPAD = pad, minLimit = minLimit, maxLimit = 1}
end

-- input.lua init(): the five built-in channels and their smoothers.
local function initialState()
  local S = FI.newSmoother
  return {
    steering = channel(S(), S(), -1),
    throttle = channel(S(3, 3, 1000, 0), S(100, 100, nil, 0), 0),
    brake = channel(S(3, 3, 1000, 0), S(100, 100, nil, 0), 0),
    parkingbrake = channel(S(10, 10, nil, 0), S(10, 10, nil, 0), 0),
    clutch = channel(S(10, 20, 20, 0), S(10, 10, nil, 0), 0),
  }
end

-- deps: electrics, sensors, log, speed() (m/s, for keyboard autocentering),
-- isInjected(itype, value, filter, source) (test-side foreign marking).
function FI.new(game, deps)
  local M = {state = initialState(), lastInputs = {}, allowedInputSources = {}, lastFilterType = -1}
  local electrics, sensors = deps.electrics, deps.sensors
  local wheelLock = game.steeringLock or DEFAULT_WHEEL_LOCK
  local rateMult = 450 / wheelLock
  local kbdOutRateMult = min(KBD_OUT_RATE * rateMult, 2.68)
  local kbdInRateMult = min(KBD_IN_RATE * rateMult, 3.68)
  local padSmoother, kbdSmoother = FI.newSmoother(), FI.newSmoother()
  local gxSmoother, gxSmoothMax = FI.newSmoother(4), 0
  local autocenterM = 1 / (AUTOCENTER_END - AUTOCENTER_START)
  local autocenterN = AUTOCENTER_START * autocenterM

  local function gx() return type(sensors.gx) == "number" and sensors.gx or 0 end

  local function kbdRate(v, dt, curx)
    local g, signv, signx = gx(), sign(v), sign(curx)
    local signgx, absgx = sign(g), abs(g)
    local gs = kbdSmoother:getWithRate(0, dt, 3)
    if absgx > gs then gs = absgx kbdSmoother:set(gs) end
    if v == 0 then
      local coef = 1
      -- game.steeringAutocenter mirrors the player's "steeringAutocenterEnabled"
      -- setting: at standstill the keyboard steering does not recenter.
      if game.steeringAutocenter then
        local spd = max(abs(electrics.values.wheelspeed or 0), deps.speed())
        coef = clamp(autocenterM * spd - autocenterN, 0, 1)
      end
      return coef * kbdInRateMult
    end
    if signx == -signgx and signv == -signgx then
      kbdSmoother:set(0)
      return kbdOutRateMult - kbdOutRateMult * KBD_UNDERSTEER_MULT * min(absgx, GRAVITY) / GRAVITY
    end
    if signv == signgx then
      return kbdOutRateMult + kbdOutRateMult * KBD_OVERSTEER_MULT * min(gs, GRAVITY) / GRAVITY
    end
    return kbdOutRateMult
  end

  local function kbd2Rate(v, curx)
    local signx, signgx = sign(curx), sign(gx())
    local mov = v - curx
    if v == 0 then return kbdInRateMult end
    if sign(mov) ~= signx then return kbdInRateMult * 1.5 end
    if sign(v) == signgx or sign(mov) == signgx or signx == signgx then return kbdInRateMult * 1.8 end
    local speed = electrics.values.wheelspeed
    if speed == nil then return kbdInRateMult end
    return kbdOutRateMult * (1.4 - min(abs(speed) / 12, 1) * min(gxSmoothMax, GRAVITY) / GRAVITY) / 1.4
  end

  local function padRate(v, dt, curx)
    local ps = padSmoother:getWithRate(0, dt, 0.2)
    local diff = v - curx
    local absdiff = abs(diff) * 0.9
    if absdiff > ps then ps = absdiff padSmoother:set(ps) end
    local baserate = min(absdiff * 1.7, 3) + ps + 0.35
    if diff * sign(curx) < 0 then return min(baserate * 2, 5) * rateMult end
    return baserate * rateMult
  end

  local function mapChannel(k, e, dt)
    local ival, filter = e.val or 0, e.filter
    if filter == FILTER_DIRECT then
      return ival   -- angle matching (angle > 0) is not modelled
    end
    ival = clamp(ival, -1, 1)
    if filter == FILTER_PAD then
      if k == "steering" then return e.smootherPAD:getWithRateCapped(ival, dt, padRate(ival, dt, e.smootherPAD:value())) end
      return e.smootherPAD:getCapped(ival, dt)
    elseif filter == FILTER_KBD then
      if k == "steering" then return e.smootherKBD:getWithRateCapped(ival, dt, kbdRate(ival, dt, e.smootherKBD:value())) end
      return e.smootherKBD:getCapped(ival, dt)
    elseif filter == FILTER_KBD2 then
      if k == "steering" then return e.smootherKBD:getWithRateCapped(ival, dt, kbd2Rate(ival, e.smootherKBD:value())) end
      return e.smootherKBD:getCapped(ival, dt)
    elseif filter == "FILTER_AI" then
      if k == "steering" then
        ival = e.smootherPAD:getWithRateCapped(ival, dt, 4 * rateMult)
        electrics.values.steeringUnassisted = ival
        return ival
      end
      return e.val or 0
    end
    return ival   -- unknown filter: clamped value, no smoothing (as in the game)
  end

  -- The input phase.
  function M.updateGFX(dt)
    gxSmoothMax = gxSmoother:get(0, dt)
    if abs(gx()) > gxSmoothMax then gxSmoother:set(abs(gx())) gxSmoothMax = abs(gx()) end
    for k, e in pairs(M.state) do
      local ival = clamp(mapChannel(k, e, dt), e.minLimit, e.maxLimit)
      M[k] = ival
      electrics.values[k .. "_input"] = ival
      if e.osClockHP then electrics.values[k .. "_timestamp"] = e.osClockHP end
    end
  end

  -- The module-local event. The test log entry (game.inputLog) is the only
  -- addition to the game's behaviour.
  -- Same parameters as the game's event(itype, ivalue, filter, angle,
  -- lockType, osClockHP, source); varargs only to log the argument count.
  local function event(itype, ivalue, filter, ...)
    local argc = select("#", ...) + 3
    local angle, lockType, osClockHP, source = ...
    local src = source or "local"
    game.inputLog[#game.inputLog + 1] = {itype = itype, value = ivalue, filter = filter, source = src,
      foreign = deps.isInjected(itype, ivalue, filter, src), frame = game.frame, argc = argc}
    if M.state[itype] == nil then
      deps.log("W", "", "The vehicle-specific input event " .. tostring(itype) .. " was not defined")
      M.state[itype] = channel(FI.newSmoother(10, 10, nil, 0), FI.newSmoother(10, 10, nil, 0), -1)
    end
    M.lastInputs[src] = M.lastInputs[src] or {}
    M.lastInputs[src][itype] = ivalue
    local allowed = M.allowedInputSources[itype]
    if not allowed or allowed[src] then
      local st = M.state[itype]
      st.val, st.filter, st.angle, st.lockType, st.osClockHP, st.source = ivalue, filter, angle, lockType, osClockHP, src
    end
  end
  M.event = event

  -- No lastInputs entry and the source is left unchanged.
  function M.toggleEvent(itype)
    local st = M.state[itype]
    if st == nil then return end
    st.val = st.val > 0.5 and 0 or 1
    st.filter = 0
  end

  local kbdSteerLeft, kbdSteerRight = 0, 0
  function M.kbdSteer(isRight, val, filter)
    if isRight then kbdSteerRight = val else kbdSteerLeft = val end
    event("steering", kbdSteerRight - kbdSteerLeft, filter)
  end

  function M.padAccelerateBrake(val, filter)
    if val > 0 then
      event("throttle", val, filter) event("brake", 0, filter)
    else
      event("throttle", 0, filter) event("brake", -val, filter)
    end
  end

  function M.neutralizeControls()
    kbdSteerLeft, kbdSteerRight = 0, 0
    for name in pairs(M.state) do
      if name ~= "parkingbrake" then event(name, 0, 0) end
    end
  end

  -- Smoothers and lastInputs only: input.state values, filters and sources
  -- survive a reset (as in the game).
  function M.reset()
    gxSmoothMax = 0
    gxSmoother:reset()
    M.lastInputs = {}
    for _, e in pairs(M.state) do
      e.smootherKBD:reset()
      e.smootherPAD:reset()
    end
  end

  function M.setAllowedInputSource(itype, source, enabled)
    M.allowedInputSources = M.allowedInputSources or {}
    if source == nil then
      M.allowedInputSources[itype] = nil
      return
    end
    M.allowedInputSources[itype] = M.allowedInputSources[itype] or {}
    M.allowedInputSources[itype][source] = enabled
  end

  return M
end

return FI
