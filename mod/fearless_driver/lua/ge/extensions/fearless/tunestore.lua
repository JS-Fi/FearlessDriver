-- fearless_tunestore: the self-tuning thresholds' state and file
-- (docs/self-tune-plan.md 9, item 7). The pure rules are fearless/tune; GE
-- owns the state, so the car keeps none (forgetting, logging and Ctrl+R
-- need no profile of the car).
--   * file /fearless/tune.json = {schema, updated, state = fearless/tune's
--     dump}; read once on the first use (jsonReadFile, every game call
--     inside pcall); a broken file, a foreign schema or a non-table state
--     gives the empty state and is moved aside as tune.bad.json at the next
--     save (like fearless_profiles);
--   * record(kind, name, key, arg): kind "stair" (arg = outcome), "track"
--     (arg = the measurement) or "veto" (arg = why) -> fearless/tune; saves
--     after every record (they are rare: one per meeting or queue) and logs
--     a `tune` event with the change record when the value moved;
--   * values() -> {[name] = the value the car applies} plus .tuned = {[name]
--     = the tuned value} (differs from the applied one for a shadow param),
--     for the car's start command and the log;
--   * forget() -> the empty state on disk (the menu's "Forget tuning").
-- Nothing here raises. Not called from the driving code yet.
local M = {}

local TUNE = require("fearless/tune")

local PATH = "/fearless/tune.json"
local SCHEMA = 1

local state          -- fearless/tune's state, nil until loaded
local badFile = false -- the file on disk is broken (moved aside at the next save)
local loadInfo = {what = "none"}

local function G(name) return rawget(_G, name) end

local function logMsg(level, msg)
  local f = G("log")
  if type(f) == "function" then pcall(f, level, "fearless", msg) end
end

local function logEvent(name, fields)
  local l = G("fearless_log")
  if type(l) == "table" and type(l.event) == "function" then pcall(l.event, name, fields) end
end

local function timestamp()
  local ok, s = pcall(os.date, "!%Y-%m-%dT%H:%M:%SZ")
  return ok and type(s) == "string" and s or ""
end

local function fileExists(path)
  local ok, res = pcall(function() return G("FS"):fileExists(path) end)
  return ok and res == true
end

-- (re)reads the file: the state, and what = loaded / created / invalid
-- (why). A missing file is "created" (the empty state).
function M.load()
  local jr = G("jsonReadFile")
  local exists = fileExists(PATH)
  state, badFile = TUNE.new(), false
  loadInfo = {what = "created"}
  if type(jr) ~= "function" then return state, loadInfo end
  local ok, t = pcall(jr, PATH)
  if ok and t == nil and not exists then return state, loadInfo end
  if not ok or type(t) ~= "table" then
    badFile, loadInfo = exists, {what = "invalid", why = "parse"}
  elseif t.schema ~= SCHEMA or type(t.state) ~= "table" then
    badFile, loadInfo = true, {what = "invalid", why = "schema"}
  else
    state, loadInfo = TUNE.clean(t.state), {what = "loaded"}
  end
  if loadInfo.what == "invalid" then
    logMsg("W", PATH .. " is unusable (" .. tostring(loadInfo.why) .. "): the defaults are used")
    logEvent("tune", {what = "invalid", why = loadInfo.why})
  end
  return state, loadInfo
end

-- fearless/tune's state (loaded on first use).
function M.state()
  if state == nil then M.load() end
  return state
end

function M.info() return loadInfo end

-- Writes the state. ok, why.
function M.save()
  local jw = G("jsonWriteFile")
  if type(jw) ~= "function" then return false, "no_json" end
  local data = {schema = SCHEMA, updated = timestamp(), state = TUNE.dump(M.state())}
  pcall(function() G("FS"):directoryCreate(PATH:match("^(.*/)"), true) end)
  if badFile then
    -- Keep the broken file for a look (best effort; the save goes on).
    pcall(function() G("FS"):renameFile(PATH, (PATH:gsub("%.json$", ".bad.json"))) end)
    badFile = false
  end
  local ok, res = pcall(jw, PATH, data, true)
  if not ok or res == false then
    logMsg("E", "cannot write " .. PATH .. ": " .. tostring(res))
    return false, "write"
  end
  return true
end

-- One outcome for a tuned threshold; returns the change record or nil.
function M.record(kind, name, key, arg)
  local st = M.state()
  local ok, ch
  if kind == "stair" then
    ok, ch = pcall(TUNE.stair, st, name, key, arg)
  elseif kind == "track" then
    ok, ch = pcall(TUNE.track, st, name, key, arg)
  elseif kind == "veto" then
    ok, ch = pcall(TUNE.veto, st, name, key, arg)
  else
    return nil
  end
  if not ok then
    logMsg("E", "tune " .. tostring(kind) .. " failed: " .. tostring(ch))
    return nil
  end
  if ch then
    local rec = {what = "change", kind = kind}
    for k, v in pairs(ch) do rec[k] = v end
    logEvent("tune", rec)
  end
  M.save()
  return ch
end

-- {[name] = applied value, tuned = {[name] = tuned value}} for the key.
function M.values(key)
  local st = M.state()
  local out, tuned = {}, {}
  for _, name in ipairs(TUNE.NAMES) do
    out[name] = TUNE.applied(st, name, key)
    tuned[name] = TUNE.value(st, name, key)
  end
  out.tuned = tuned
  return out
end

-- The empty state to disk (the menu's "Forget tuning"). ok, why.
function M.forget()
  M.state()
  state = TUNE.new()
  local ok, why = M.save()
  logEvent("tune", {what = "reset", ok = ok, why = why})
  return ok, why
end

M.PATH = PATH
M.SCHEMA = SCHEMA

function M.onExtensionLoaded()
  local ok, err = pcall(M.load)
  if not ok then logMsg("E", "fearless_tunestore load failed: " .. tostring(err)) end
end

return M
