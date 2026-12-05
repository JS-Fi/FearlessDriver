-- fearless_profiles: the per-car profile files (docs/v0.3.5-grip-plan.md 3.1;
-- docs/v0.3-plan.md 7.1). All profile I/O happens here; the pure part
-- (key, schema, validation, literal) is fearless/profile.
--   * key from the vehicle: getJBeamFilename() (model), veh.partConfig (the
--     .pc file, "" for an unsaved config) and the hash of
--     core_vehicle_manager.getVehicleData(id).config (parts or partsTree +
--     vars);
--   * file /fearless/profiles/<model>/<hash>.json (jsonReadFile /
--     jsonWriteFile, the directory made with FS:directoryCreate, every game
--     call inside pcall);
--   * a broken file, a foreign schema or a wrong key gives the defaults
--     (info.what = "invalid", info.why); the broken file is not overwritten
--     before the first save, which first moves it aside as <hash>.bad.json;
--   * forVehicle(veh) -> profile, info {key, path, what = loaded / created /
--     invalid, why}; save(profile) -> ok, why; forget(veh) -> defaults on
--     disk (logs profile reset); status(veh) -> a short table for the menu.
-- Callers log loaded / created / invalid / saved themselves (fearless_main
-- adds the run's fields); nothing here raises.
local M = {}

local P = require("fearless/profile")
local PN = require("fearless/pnotice")

local ROOT = "/fearless/profiles/"

local cache = {}     -- path -> last profile read or saved
local badFiles = {}  -- path -> true: the file on disk is broken (moved aside at the first save)

local function G(name) return rawget(_G, name) end

local function logMsg(level, msg)
  local f = G("log")
  if type(f) == "function" then pcall(f, level, "fearless", msg) end
end

local function logEvent(fields)
  local l = G("fearless_log")
  if type(l) == "table" and type(l.event) == "function" then pcall(l.event, "profile", fields) end
end

local function safeName(s)
  s = tostring(s or ""):gsub("[^%w_%-%.]", "_")
  if s == "" or s:match("^%.+$") then s = "_" end
  return s
end

local function vehicleConfig(veh)
  local ok, config = pcall(function()
    local vm = G("core_vehicle_manager")
    if type(vm) ~= "table" or type(vm.getVehicleData) ~= "function" then return nil end
    local data = vm.getVehicleData(veh:getID())
    return type(data) == "table" and data.config or nil
  end)
  return ok and type(config) == "table" and config or nil
end

-- key, meta {model, config, hash}, path; nil without a usable vehicle.
function M.keyOf(veh)
  if not veh then return nil end
  local okM, model = pcall(function() return veh:getJBeamFilename() end)
  if not okM or type(model) ~= "string" or model == "" then return nil end
  local okP, pc = pcall(function() return veh.partConfig end)
  -- An unsaved config is a serialized table here, not a file: "".
  if not okP or type(pc) ~= "string" or not pc:match("%.pc$") then pc = "" end
  local hash = P.configHash(vehicleConfig(veh))
  local meta = {model = model, config = pc, hash = hash}
  return P.key(model, pc, hash), meta, ROOT .. safeName(model) .. "/" .. hash .. ".json"
end

local function fileExists(path)
  local ok, res = pcall(function() return G("FS"):fileExists(path) end)
  return ok and res == true
end

-- profile, what, why for the file at path (nothing cached).
local function readFile(path, key, meta)
  local jr = G("jsonReadFile")
  local exists = fileExists(path)
  if type(jr) ~= "function" then return P.defaults(key, meta), "created", nil end
  local ok, t = pcall(jr, path)
  if ok and t == nil and not exists then return P.defaults(key, meta), "created", nil end
  if not ok or type(t) ~= "table" then return P.defaults(key, meta), "invalid", "parse" end
  local p, why = P.validate(t, key)
  if not p then return P.defaults(key, meta), "invalid", why end
  return p, "loaded", nil
end

-- The profile of this vehicle (the cached one when the file was read or
-- saved before), and info {key, path, what, why}.
function M.forVehicle(veh)
  local key, meta, path = M.keyOf(veh)
  if not key then return nil, {what = "invalid", why = "no_vehicle"} end
  local p, what, why = readFile(path, key, meta)
  badFiles[path] = (what == "invalid" and fileExists(path)) or nil
  cache[path] = p
  return P.copy(p), {key = key, path = path, what = what, why = why, meta = meta}
end

local function pathOf(profile)
  if type(profile) ~= "table" or type(profile.model) ~= "string" or type(profile.hash) ~= "string"
    or profile.hash == "" then return nil end
  return ROOT .. safeName(profile.model) .. "/" .. profile.hash .. ".json"
end

local function timestamp()
  local ok, s = pcall(os.date, "!%Y-%m-%dT%H:%M:%SZ")
  return ok and type(s) == "string" and s or ""
end

local function write(path, data)
  local jw = G("jsonWriteFile")
  if type(jw) ~= "function" then return false, "no_json" end
  pcall(function() G("FS"):directoryCreate(path:match("^(.*/)"), true) end)
  if badFiles[path] then
    -- Keep the broken file for a look (best effort; the save goes on).
    pcall(function() G("FS"):renameFile(path, (path:gsub("%.json$", ".bad.json"))) end)
    badFiles[path] = nil
  end
  local ok, res = pcall(jw, path, data, true)
  if not ok or res == false then
    logMsg("E", "cannot write " .. path .. ": " .. tostring(res))
    return false, "write"
  end
  return true
end

-- Validates and writes the profile to its own file. ok, why.
function M.save(profile)
  local p, why = P.validate(profile)
  if not p then return false, why end
  -- The file follows model and hash: they must be the key's own.
  if P.key(p.model, p.config, p.hash) ~= p.key then return false, "key_mismatch" end
  local path = pathOf(p)
  if not path then return false, "path" end
  -- A car's profile sent after the session's stamp (or by a car that got the
  -- profile before it) must not drop the newer stamp.
  local old = cache[path]
  local oldStamp = type(old) == "table" and old.key == p.key and old.profiled or nil
  if type(oldStamp) == "table" and (type(p.profiled) ~= "table" or (p.profiled.at or 0) < (oldStamp.at or 0)) then
    p.profiled = P.copy(oldStamp)
  end
  p.updated = timestamp()
  local ok, werr = write(path, p)
  if not ok then return false, werr end
  cache[path] = p
  return true
end

-- The defaults to disk for this vehicle's key (the menu's "forget").
function M.forget(veh)
  local key, meta, path = M.keyOf(veh)
  if not key then return false, "no_vehicle" end
  local d = P.defaults(key, meta)
  d.updated = timestamp()
  local ok, why = write(path, d)
  if ok then cache[path] = d end
  logEvent({what = "reset", key = key, runs = 0, km = 0, ok = ok, why = why})
  return ok, why
end

-- {car, key, runs, km, own, game_ai, profile, surfaces, bestConf, what,
-- gripText (the grip line: per surface its confirmed limits), profiled (a copy or nil), lim (fearless/pnotice latLimit of the last
-- profiling's surface: the done notice's numbers)} for the menu.
function M.status(veh)
  local key, meta, path = M.keyOf(veh)
  if not key then return nil end
  local p, what = cache[path], "loaded"
  if not p or p.key ~= key then
    p, what = readFile(path, key, meta)
    if what ~= "invalid" then cache[path] = p end
  end
  local s = p.stats or {}
  local ev = s.events or {}
  local n, best = P.surfaceSummary(p)
  return {car = meta.model, key = key, runs = s.runs or 0, km = s.km or 0, own = ev.own or 0,
    game_ai = ev.game_ai or 0, profile = ev.profile or 0, surfaces = n, bestConf = best, what = what,
    gripText = P.surfaceText(p),
    profiled = type(p.profiled) == "table" and P.copy(p.profiled) or nil,
    lim = type(p.profiled) == "table" and PN.latLimit(p, p.profiled.surf, p.profiled.mu) or nil}
end

M.ROOT = ROOT

return M
