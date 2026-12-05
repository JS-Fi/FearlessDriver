-- Frame loop over a fake world: one call = one game frame at 60 Hz.
-- Order per frame (lua/vehicle/main.lua onGraphicsStep, then GE):
--   1. vehicle runs the commands GE queued in earlier frames
--   2. phases.beforeAi        3. fake ai.updateGFX (game.venv.ai)
--   4. phases.beforeInput     5. input.updateGFX (the input phase)
--   6. phases.afterInput      7. electrics.updateGFX
--   8. controller.updateGFX + electrics.updateGFXSecondStep
--   9. extension updateGFX hooks   10. hydros (electrics.steering, degrees)
--  11. opt-in kinematics (game.physics)
--  12. GE runs the vehicle messages queued in earlier frames
--  13. GE onUpdate hooks
-- `phases` (optional) maps a phase key to function(game); player input can
-- be injected there with S.inject / S.injectKbdSteer / S.injectCall. Phases
-- run only while the vehicle VM runs.
-- Any Lua error in a queued command, phase or hook fails the test with a
-- traceback.
-- game.vehDtScale (default 1) scales the vehicle dt and GE dtSim (slow
-- motion: physics time runs slower than real time).
-- game.frameDt (optional function(game) -> seconds, e.g. FC.frameDts) gives
-- each frame's real time; the default is a steady 1/60.
-- game.vehicleFrozen = true skips the vehicle VM entirely (its queue is kept),
-- like a vehicle that stopped updating.
local E = require("env")
local W = require("fake_world")

local S = {}

S.PHASES = {"beforeAi", "beforeInput", "afterInput"}

local function runQueue(env, list, where)
  for _, code in ipairs(list) do
    local ok, err = E.exec(env, code)
    if not ok then error(where .. " command failed: " .. err .. "\n  code: " .. code:sub(1, 300), 0) end
  end
end

local function guarded(where, fn, ...)
  local args = {n = select("#", ...), ...}
  local ok, err = xpcall(function() fn(unpack(args, 1, args.n)) end, debug.traceback)
  if not ok then error(where .. " failed: " .. tostring(err), 0) end
end

local function checkPhases(phases)
  if not phases then return end
  local known = {}
  for _, k in ipairs(S.PHASES) do known[k] = true end
  for k, fn in pairs(phases) do
    assert(known[k], "unknown sim phase " .. tostring(k))
    assert(type(fn) == "function", "phase " .. k .. " must be a function")
  end
end

local function vehicleFrame(game, simDt, phases)
  local veh = game.vehQueue
  game.vehQueue = {}
  runQueue(game.venv, veh, "vehicle")
  if phases.beforeAi then guarded("phase beforeAi", phases.beforeAi, game) end
  guarded("vehicle ai.updateGFX", W.aiPhase, game, simDt)
  if phases.beforeInput then guarded("phase beforeInput", phases.beforeInput, game) end
  guarded("vehicle input.updateGFX", W.inputPhase, game, simDt)
  if phases.afterInput then guarded("phase afterInput", phases.afterInput, game) end
  guarded("vehicle electrics.updateGFX", W.electricsPhase, game, simDt)
  guarded("vehicle controller.updateGFX", W.controllerPhase, game, simDt)
  guarded("vehicle updateGFX hook", E.hook, game.venv, "updateGFX", simDt)
  guarded("vehicle hydros.updateGFX", W.hydrosPhase, game, simDt)
  guarded("vehicle physics", W.physicsStep, game, simDt)
end

function S.step(game, phases)
  checkPhases(phases)
  game.frame = game.frame + 1
  local dtReal = game.frameDt and game.frameDt(game) or W.FRAME_DT
  game.t = game.t + dtReal
  local simDt = dtReal * (game.vehDtScale or 1)
  local ge = game.geQueue
  game.geQueue = {}
  if game.venv and not game.vehicleFrozen then vehicleFrame(game, simDt, phases or {}) end
  runQueue(game.genv, ge, "GE")
  guarded("GE onUpdate hook", E.hook, game.genv, "onUpdate", dtReal, simDt)
  S.assertNoLeaks(game)
end

-- The mod must never create globals in either VM (checked every frame).
function S.assertNoLeaks(game)
  for _, env in ipairs({game.genv, game.venv}) do
    local leaks = E.leaks(env)
    if #leaks > 0 then error("leaked globals: " .. table.concat(leaks, ", "), 0) end
  end
end

-- Steps until `done(game)` is true; `onFrame(game)` runs before each frame,
-- `phases` is passed to every S.step.
function S.runUntil(game, done, maxFrames, onFrame, phases)
  for _ = 1, maxFrames do
    if done(game) then return true end
    if onFrame then onFrame(game) end
    S.step(game, phases)
  end
  return done(game)
end

-- Calls input.event in the vehicle VM as a player device would.
function S.inject(game, itype, value, filter, ...)
  game.injecting = {itype, value, filter}
  local ok, err = pcall(game.venv.input.event, itype, value, filter, ...)
  game.injecting = false
  assert(ok, "injected input.event raised: " .. tostring(err))
end

-- The player presses a steering key (input.kbdSteer, filter 0); the other
-- key is assumed up.
function S.injectKbdSteer(game, isRight, value)
  game.injecting = {"steering", isRight and value or -value, 0}
  local ok, err = pcall(game.venv.input.kbdSteer, isRight, value, 0)
  game.injecting = false
  assert(ok, "injected kbdSteer raised: " .. tostring(err))
end

-- The player triggers a public input function (kbdSteer, padAccelerateBrake,
-- toggleEvent); every player-source input call it makes is marked foreign.
function S.injectCall(game, name, ...)
  game.injecting = {"*"}
  local ok, err = pcall(game.venv.input[name], ...)
  game.injecting = false
  assert(ok, "injected " .. name .. " raised: " .. tostring(err))
end

-- Brain message types with repeats collapsed.
function S.collapsed(list)
  local out = {}
  for _, t in ipairs(list) do
    if out[#out] ~= t then out[#out + 1] = t end
  end
  return out
end

-- Last own (non-foreign) value per itype from the fake input log. The fake
-- AI's calls (source "ai") are not the mod's own and are skipped.
function S.lastOwn(game)
  local out = {}
  for _, e in ipairs(game.inputLog) do
    if not e.foreign and e.source ~= "ai" then out[e.itype] = e.value end
  end
  return out
end

-- Runs `n` frames (with optional phases).
function S.steps(game, n, phases)
  for _ = 1, n do S.step(game, phases) end
end

return S
