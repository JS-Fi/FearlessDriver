-- Sandboxed Lua environments that stand in for the game's GE and vehicle
-- VMs, plus an extension loader that follows the game's naming rule
-- ("_" in the name = "/" in the path). New globals are tracked as leaks.
local E = {}

E.GE_DIR = "mod/fearless_driver/lua/ge/extensions"
E.VEHICLE_DIR = "mod/fearless_driver/lua/vehicle/extensions"
E.COMMON_DIR = "mod/fearless_driver/lua/common"

local STD = {"assert", "error", "ipairs", "next", "pairs", "pcall", "rawequal", "rawget", "rawset",
  "select", "setmetatable", "getmetatable", "tonumber", "tostring", "type", "unpack", "xpcall",
  "loadstring", "string", "table", "math", "os", "coroutine", "jit", "bit", "debug", "_VERSION"}

local meta = setmetatable({}, {__mode = "k"}) -- env -> {leaks, loaded, allowed}

local loadChunk

-- `stubs` are the game globals present in this VM.
function E.newEnv(stubs)
  local env = {}
  for _, k in ipairs(STD) do env[k] = _G[k] end
  env.package = {loaded = {}}
  -- Like the game's package.path entry lua/common/?.lua: modules load inside
  -- this env and are cached in env.package.loaded; other names still fail.
  env.require = function(name)
    local cached = env.package.loaded[name]
    if cached ~= nil then return cached end
    local path = type(name) == "string" and E.COMMON_DIR .. "/" .. name:gsub("%.", "/") .. ".lua"
    -- (the trained weights shipped with the mod change the drives: a test that wants a model puts its own in loaded)
    local f = path and name ~= "fearless/passnet_weights" and io.open(path, "r")
    if not f then error("module '" .. tostring(name) .. "' not found", 2) end
    f:close()
    local result = loadChunk(env, path)
    if result == nil then result = true end
    env.package.loaded[name] = result
    return result
  end
  for k, v in pairs(stubs or {}) do env[k] = v end
  env._G = env
  local info = {leaks = {}, loaded = {}}
  meta[env] = info
  setmetatable(env, {__newindex = function(t, k, v)
    info.leaks[#info.leaks + 1] = tostring(k)
    rawset(t, k, v)
  end})
  return env
end

function E.leaks(env) return meta[env].leaks end

function E.loadedNames(env) return meta[env].loaded end

function E.pathFor(dir, name)
  return dir .. "/" .. (name:gsub("_", "/")) .. ".lua"
end

-- The game's `deprecatedExtensions` table (lua/common/extensions.lua, 0.40.6;
-- seen renaming our `init` in the first in-game run, 2026-11-21).
E.DEPRECATED_NAMES = {
  onLoad = "onExtensionLoaded",
  init = "onExtensionLoaded",
  onRaceWaypoint = "onRaceWaypointReached",
  onScenarioRaceCountingDone = "onCountdownEnded",
  activated = "onPlayersChanged",
}

function loadChunk(env, path)
  local chunk, err = loadfile(path)
  if not chunk then error("cannot load " .. path .. ": " .. tostring(err)) end
  setfenv(chunk, env)
  return chunk()
end

-- (q107) A test body with the standstill start's full-lock sweep on: it lengthens every first start by seconds, so it
-- is off elsewhere.
function E.withLockSweep(fn)
  return function()
    E.lockSweep = true
    local ok, err = xpcall(fn, debug.traceback)
    E.lockSweep = nil
    if not ok then error(err, 0) end
  end
end

-- Loads an extension (and its dependencies first), sets the global the way
-- the game does and calls onExtensionLoaded.
function E.loadExtension(env, dir, name)
  local existing = rawget(env, name)
  if existing then return existing end
  local M = loadChunk(env, E.pathFor(dir, name))
  assert(type(M) == "table", name .. " did not return a table")
  for _, dep in ipairs(M.dependencies or {}) do E.loadExtension(env, dir, dep) end
  -- Like the game: an exported function with a deprecated lifecycle name is
  -- moved to its replacement (and gone for callers) unless the module
  -- already has the replacement.
  for old, replacement in pairs(E.DEPRECATED_NAMES) do
    if type(M[old]) == "function" and not M[replacement] then
      M[replacement], M[old] = M[old], nil
    end
  end
  rawset(env, name, M)
  if name == "fearless_vown" then M.debugVeh().LOCK_SWEEP = E.lockSweep == true end
  local loaded = meta[env].loaded
  loaded[#loaded + 1] = name
  if M.onExtensionLoaded then M.onExtensionLoaded() end
  return M
end

-- Calls hook `name` on every loaded extension (like extensions.hook).
function E.hook(env, name, ...)
  for _, ext in ipairs(meta[env].loaded) do
    local M = rawget(env, ext)
    if M and type(M[name]) == "function" then M[name](...) end
  end
end

function E.unloadAll(env)
  local loaded = meta[env].loaded
  for i = #loaded, 1, -1 do
    local M = rawget(env, loaded[i])
    if M and M.onExtensionUnloaded then M.onExtensionUnloaded() end
  end
end

-- Runs a code string in env the way queueLuaCommand / queueGameEngineLua would.
function E.exec(env, code)
  local chunk, err = loadstring(code)
  if not chunk then return false, "compile: " .. tostring(err) end
  setfenv(chunk, env)
  local ok, rerr = pcall(chunk)
  if not ok then return false, "runtime: " .. tostring(rerr) end
  return true
end

return E
