-- fearless_vinput: the input-hook part of the Fearless Driver vehicle side.
--
-- Responsibility: while this extension is loaded it wraps input.event and
-- the entry functions input.kbdSteer, input.padAccelerateBrake and
-- input.toggleEvent (those three call the input module's local event, so a
-- wrapper on input.event alone misses them), and restores them on unload.
-- The wrappers are source-aware: only source "local" (or nil, which the game
-- treats as "local") is the player; "ai", "fearless" and every other source
-- always pass through untouched.
--   * Every player event is recorded per channel (value, filter, angle,
--     lockType, time), so the player's real filters are known when a run
--     hands control back (docs/v0.2-plan.md 6.1, 6.2).
--   * "ai"-source writes are counted (the STARTING proof and the route-end
--     fallback in fearless_vgame) and the AI's last value per channel is kept;
--     "fearless"-source writes (the own driver) are counted per channel (its
--     STARTING proof, docs/v0.3-plan.md 5.5).
--   * The run owner (fearless_vdrive) registers a handler that decides per
--     player call: pass it on, drop it, or take over (own steps run under a
--     guard flag, then the player's call is forwarded exactly once with all
--     of its arguments).
-- This module never decides about ownership itself.
local M = {}

local PLAYER_SOURCE = "local"
local AI_SOURCE = "ai"
local OWN_SOURCE = "fearless"
local MAX_STRING = 200

M.CHANNELS = {"steering", "throttle", "brake", "parkingbrake"}

local hooks = {}          -- name -> {original, wrapper} while installed ("event" = input.event)
local hookedInput = nil   -- the input table the hooks were installed on
local guardDepth = 0      -- > 0 while own steps run: every call passes through untouched
local handler = nil       -- function(via, itype, value, info) -> action, prepare, after
local meta = {}           -- itype -> player's last recorded event metadata
local lastAi = {}         -- itype -> last "ai"-source value
local aiWrites = 0        -- "ai"-source writes since the last takeAiWrites()
local ownWrites = {}      -- itype -> "fearless"-source writes since the last takeOwnWrites()
local clock = 0           -- seconds of vehicle (sim) time, advanced in updateGFX
local errorCount, lastError = 0, nil

local function G(name) return rawget(_G, name) end

local function packed(...) return {n = select("#", ...), ...} end

local function str(v)
  local ok, s = pcall(tostring, v)
  if not ok or type(s) ~= "string" then s = "<tostring failed>" end
  if #s > MAX_STRING then s = s:sub(1, MAX_STRING) .. "..." end
  return s
end

local function noteError(err)
  errorCount = errorCount + 1
  lastError = str(err)
end

local function isPlayerSource(source) return source == nil or source == PLAYER_SOURCE end

local function inputState(itype)
  local inp = G("input")
  local st = type(inp) == "table" and type(inp.state) == "table" and inp.state[itype]
  if type(st) == "table" then return st end
  return nil
end

local function record(itype, value, filter, angle, lockType)
  if type(itype) ~= "string" or type(value) ~= "number" then return end
  meta[itype] = {value = value, filter = filter, angle = angle, lockType = lockType, t = clock}
end

-- An entry function wrote the player's value through the module-local
-- event: read it back from input.state (only when the player's source won).
local function recordFromState(itype)
  local st = inputState(itype)
  if st and isPlayerSource(st.source) and type(st.val) == "number" then
    record(itype, st.val, st.filter, st.angle, st.lockType)
  end
end

local function callOriginal(fn, args)
  return fn(unpack(args, 1, args.n))
end

-- The handler's verdict on one player call. Errors in the handler never
-- block the player's input: the call is passed on.
local function verdict(via, itype, value, info)
  if not handler or guardDepth > 0 then return "pass" end
  local ok, action, prepare, after, noForward = pcall(handler, via, itype, value, info)
  if not ok then noteError(action) return "pass" end
  return action or "pass", prepare, after, noForward
end

-- Takeover (docs/v0.2-plan.md 6.2): own steps under the guard (released
-- even on error), then the player's original call exactly once, then the
-- after-step (messages). Only the forwarded call's own error propagates.
local function takeover(prepare, after, noForward, fn, args)
  guardDepth = guardDepth + 1
  if prepare then
    local ok, err = pcall(prepare)
    if not ok then noteError(err) end
  end
  guardDepth = guardDepth - 1
  local res = nil
  if not noForward then res = packed(pcall(callOriginal, fn, args)) end
  if after then
    local ok, err = pcall(after)
    if not ok then noteError(err) end
  end
  if res then
    if not res[1] then error(res[2], 0) end
    return unpack(res, 2, res.n)
  end
end

local function dispatch(via, itype, value, info, fn, args)
  local action, prepare, after, noForward = verdict(via, itype, value, info)
  if action == "drop" then return end
  if action == "takeover" then return takeover(prepare, after, noForward, fn, args) end
  return callOriginal(fn, args)
end

-- Wrappers --------------------------------------------------------------------
-- Each install builds fresh closures that keep their own original, so a
-- wrapper left in another mod's chain (restore conflict) still passes
-- through. `live(h)` is false once the hook is restored: then the wrapper
-- only forwards.

local function live(h, name) return hooks[name] == h and guardDepth == 0 end

-- q99: after an impact the game's postCrashBrake controller presses the parking
-- brake with a bare input.event("parkingbrake", v, 0): no source, so it looks
-- like the player. Taken for an override it ended the run and the data mode
-- left the wreck standing. A keyboard handbrake looks the same, so it does not
-- take over while the crash brake holds (a pad's or wheel's handbrake and every
-- other control do).
local function isCrashBrake(itype, filter, args)
  if itype ~= "parkingbrake" or filter ~= 0 or args.n > 3 then return false end
  local el = G("electrics")
  return type(el) == "table" and type(el.values) == "table" and el.values.postCrashBrakeTriggered == 1
end

local function newEventWrapper(h, fn)
  return function(...)
    local args = packed(...)
    if not live(h, "event") then return callOriginal(fn, args) end
    local itype, value, filter, angle, lockType, _, source = ...
    if source == AI_SOURCE then
      aiWrites = aiWrites + 1
      if type(itype) == "string" then lastAi[itype] = value end
      return callOriginal(fn, args)
    end
    if source == OWN_SOURCE and type(itype) == "string" then ownWrites[itype] = (ownWrites[itype] or 0) + 1 end
    if not isPlayerSource(source) then return callOriginal(fn, args) end
    local crashBrake = isCrashBrake(itype, filter, args)
    if not crashBrake then record(itype, value, filter, angle, lockType) end
    return dispatch("event", itype, value, {filter = filter, args = args, crashBrake = crashBrake}, fn, args)
  end
end

local function newKbdSteerWrapper(h, fn)
  return function(...)
    local args = packed(...)
    if not live(h, "kbdSteer") then return callOriginal(fn, args) end
    local _, val = ...
    local res = packed(dispatch("kbdSteer", "steering", type(val) == "number" and val or 0, {args = args}, fn, args))
    recordFromState("steering")
    return unpack(res, 1, res.n)
  end
end

local function newPadAccelerateBrakeWrapper(h, fn)
  return function(...)
    local args = packed(...)
    if not live(h, "padAccelerateBrake") then return callOriginal(fn, args) end
    local val = args[1]
    if type(val) ~= "number" then val = 0 end
    local itype, value = "throttle", val
    if val <= 0 then itype, value = "brake", -val end
    local res = packed(dispatch("padAccelerateBrake", itype, value, {args = args}, fn, args))
    recordFromState("throttle")
    recordFromState("brake")
    return unpack(res, 1, res.n)
  end
end

-- toggleEvent writes neither lastInputs nor the source, so a toggle is not
-- recorded as the player's channel value (restoring it at a handover could
-- set the parking brake at speed). `value` is what the toggle would produce
-- from the current state, computed before any own write (the owner writes
-- that result itself instead of forwarding the toggle, see fearless_vdrive).
local function newToggleEventWrapper(h, fn)
  return function(...)
    local args = packed(...)
    if not live(h, "toggleEvent") then return callOriginal(fn, args) end
    local itype = args[1]
    local st = inputState(itype)
    local result = nil
    if st and type(st.val) == "number" then result = st.val > 0.5 and 0 or 1 end
    return dispatch("toggleEvent", itype, result, {toggleResult = result, args = args}, fn, args)
  end
end

local FACTORIES = {event = newEventWrapper, kbdSteer = newKbdSteerWrapper,
  padAccelerateBrake = newPadAccelerateBrakeWrapper, toggleEvent = newToggleEventWrapper}
local HOOKED = {"event", "kbdSteer", "padAccelerateBrake", "toggleEvent"}

-- Install / restore ---------------------------------------------------------------

local function install()
  local inp = G("input")
  if type(inp) ~= "table" then return false end
  hookedInput = inp
  for _, name in ipairs(HOOKED) do
    if not hooks[name] and type(inp[name]) == "function" then
      local h = {original = inp[name]}
      h.wrapper = FACTORIES[name](h, h.original)
      hooks[name] = h
      inp[name] = h.wrapper
    end
  end
  return true
end

-- Restores each function that is still ours; a function another mod has
-- wrapped since stays (our wrapper then only passes through once unloaded:
-- the handler is cleared in onExtensionUnloaded).
local function restore()
  local out = {}
  local inp = hookedInput
  for name, h in pairs(hooks) do
    if type(inp) == "table" and inp[name] == h.wrapper then
      inp[name] = h.original
      out[name] = "restored"
    else
      out[name] = "conflict"
    end
  end
  hooks, hookedInput = {}, nil
  return out
end

-- Public API (used by fearless_vdrive) --------------------------------------------

-- fn(via, itype, value, info) -> action ("pass" | "drop" | "takeover"),
-- prepare(), after(), noForward. nil clears it.
function M.setHandler(fn) handler = fn end

-- Runs own steps under the guard; the guard is released even on error.
function M.runGuarded(fn, ...)
  guardDepth = guardDepth + 1
  local res = packed(pcall(fn, ...))
  guardDepth = guardDepth - 1
  if not res[1] then noteError(res[2]) end
  return unpack(res, 1, res.n)
end

function M.isGuarded() return guardDepth > 0 end

-- The game's input.event, bypassing the wrapper.
function M.rawEvent(itype, value, filter, angle, lockType, osClockHP, source)
  local h = hooks.event
  local inp = G("input")
  local fn = h and h.original or (type(inp) == "table" and inp.event)
  if type(fn) ~= "function" then return false, "input.event missing" end
  return pcall(fn, itype, value, filter, angle, lockType, osClockHP, source)
end

-- Player's last recorded event on a channel (a copy) or nil.
function M.playerMeta(itype)
  local m = meta[itype]
  if not m then return nil end
  return {value = m.value, filter = m.filter, angle = m.angle, lockType = m.lockType, t = m.t}
end

function M.lastAiValue(itype) return lastAi[itype] end

-- "ai"-source writes since the previous call (then resets the count).
function M.takeAiWrites()
  local n = aiWrites
  aiWrites = 0
  return n
end

-- "fearless"-source writes per channel since the previous call (then resets).
function M.takeOwnWrites()
  local t = ownWrites
  ownWrites = {}
  return t
end

function M.lastLocalInputs()
  local inp = G("input")
  local li = type(inp) == "table" and type(inp.lastInputs) == "table" and inp.lastInputs[PLAYER_SOURCE]
  if type(li) == "table" then return li end
  return nil
end

function M.isInstalled() return hooks.event ~= nil end

function M.status()
  local names = {}
  for name in pairs(hooks) do names[#names + 1] = name end
  table.sort(names)
  return {installed = names, errors = errorCount, last_error = lastError}
end

-- Lifecycle -----------------------------------------------------------------------

function M.onExtensionLoaded() install() end

function M.onExtensionUnloaded()
  handler = nil
  restore()
end

function M.updateGFX(dt)
  if type(dt) == "number" and dt > 0 then clock = clock + dt end
  -- The input module may be replaced (fresh VM parts): hook the new one.
  local inp = G("input")
  if inp ~= hookedInput then
    restore()
    install()
  end
end

-- Ctrl+R: the player's recorded metadata survives the vehicle reload.
function M.onSerialize()
  local out = {}
  for k, m in pairs(meta) do
    out[k] = {value = m.value, filter = m.filter, angle = m.angle, lockType = m.lockType}
  end
  return {meta = out}
end

-- onDeserialize (not only onDeserialized): the game would otherwise merge
-- the data into this module table.
function M.onDeserialize(d)
  if type(d) ~= "table" or type(d.meta) ~= "table" then return end
  for k, m in pairs(d.meta) do
    if type(k) == "string" and type(m) == "table" and type(m.value) == "number" then
      meta[k] = {value = m.value, filter = m.filter, angle = m.angle, lockType = m.lockType, t = clock}
    end
  end
end

return M
