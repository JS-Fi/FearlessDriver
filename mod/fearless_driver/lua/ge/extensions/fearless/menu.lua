-- fearless_menu: the Fearless Driver page of the game's quick access (radial)
-- menu and the settings file (docs/v0.3-plan.md 2, 4).
--   * The page /root/sandbox/fearless/ (core_quickAccess.addEntry, like
--     gameplay/taxi.lua): AI on/off, driver, limit cap -/+ (own AI) or
--     aggression -/+ (game AI), "Profile car" / "Stop profiling"
--     (fearless_profiler start / stop("button"), docs/v0.3.7-profiling-plan.md
--     3.9), driving line, obstacle detection, obstacle
--     evasion (own AI), the car's profile (fearless_profiles: runs and km in
--     the title, a notice with the learning so far) and "Forget this car's
--     learning" (refused while the AI drives). The action fearless_menu opens and closes it; it is also a
--     category of the sandbox page. A value change reloads the page, so the
--     titles show the new values.
--   * /fearless/settings.json: read once at load and handed to fearless_main
--     silently; written whenever fearless_main reports a change (save()).
--     fearless_main owns the values, this module only shows and keeps them.
-- The generator runs whenever any quick access page opens, so it never
-- raises: an error would break the whole radial menu.
local M = {}
M.dependencies = {"fearless_main"}

local PN = require("fearless/pnotice")

local SETTINGS_PATH = "/fearless/settings.json"
local SETTINGS_VERSION = 1
local LEVEL = "/root/sandbox/fearless/"
local PAGE_ID = "fearless_page"
local CATEGORY = {level = "/root/sandbox/", title = "Fearless Driver", ["goto"] = LEVEL, icon = "AIMicrochip",
  uniqueID = "fearless", categoryOrder = 40, desc = "Fearless Driver: AI driver and settings"}
local DRIVER_NAME = {own = "own AI", game = "game AI"}
local OTHER_DRIVER = {own = "game", game = "own"}
local OWNED_DRIVING = {starting = true, driving = true, stopping = true}
local NOTICE_CATEGORY, NOTICE_TTL = "fearless", 5

local function G(name) return rawget(_G, name) end

local function logMsg(level, msg)
  local f = G("log")
  if type(f) == "function" then pcall(f, level, "fearless", msg) end
end

local function notice(msg)
  local f = G("ui_message")
  if type(f) == "function" then pcall(f, msg, NOTICE_TTL, NOTICE_CATEGORY) end
end

local function main() return G("fearless_main") end

local function percent(v) return math.floor(v * 100 + 0.5) end

-- Settings file -----------------------------------------------------------------------

-- Hands the saved settings to fearless_main; a missing file keeps the
-- defaults, an invalid value is skipped (logged).
local function loadSettings()
  local jr, m = G("jsonReadFile"), main()
  if type(jr) ~= "function" or not m then return false end
  local ok, t = pcall(jr, SETTINGS_PATH)
  if not ok or type(t) ~= "table" then return false end
  local setters = {driver = m.setDriver, aggression = m.setAggression, cap = m.setCap,
    obstacles = m.setObstacles, evasion = m.setEvasion, showLine = m.setShowLine, line = m.setLine,
    dataMode = m.setDataMode}
  for key, set in pairs(setters) do
    if t[key] ~= nil and not set(t[key], true) then
      logMsg("W", SETTINGS_PATH .. ": invalid " .. key .. " skipped")
    end
  end
  return true
end

-- Writes fearless_main's current settings (fearless_main calls this after
-- every change it notices).
function M.save()
  local jw, m = G("jsonWriteFile"), main()
  if type(jw) ~= "function" or not m then return false end
  local s = m.getSettings()
  local data = {version = SETTINGS_VERSION, driver = s.driver, aggression = s.aggression, cap = s.cap,
    obstacles = s.obstacles, evasion = s.evasion, showLine = s.showLine, line = s.line, dataMode = s.dataMode}
  local ok, res = pcall(jw, SETTINGS_PATH, data, true)
  if not ok or res == false then
    logMsg("E", "cannot write " .. SETTINGS_PATH .. ": " .. tostring(res))
    return false
  end
  return true
end

-- Page -----------------------------------------------------------------------------

local function carName()
  local f = G("getPlayerVehicle")
  local ok, name = pcall(function() return f(0):getJBeamFilename() end)
  return ok and type(name) == "string" and name or nil
end

local function profileState()
  local pr, f = G("fearless_profiles"), G("getPlayerVehicle")
  if type(pr) ~= "table" or type(pr.status) ~= "function" or type(f) ~= "function" then return nil end
  local ok, st = pcall(function() return pr.status(f(0)) end)
  return ok and type(st) == "table" and st or nil
end

local function runsKm(st)
  return string.format("%d %s, %.1f km", st.runs, st.runs == 1 and "run" or "runs", st.km)
end

local function profileTitle(st)
  if not st then return "Profile: none" end
  return "Profile: " .. runsKm(st)
end

local function profileStatus()
  local st = profileState()
  if not st then
    local car = carName()
    notice("Fearless Driver: " .. (car and car .. " - " or "") .. "no profile for this car")
    return
  end
  local grip = "no grip learned yet"
  if type(st.gripText) == "string" then
    grip = st.gripText -- per surface its confirmed limits (fearless/grip summaryText)
  elseif st.surfaces > 0 then
    grip = string.format("%d %s learned", st.surfaces, st.surfaces == 1 and "surface" or "surfaces")
    if st.bestConf then grip = grip .. string.format(" (best confidence %d%%)", percent(st.bestConf)) end
  end
  local last = ""
  if type(st.profiled) == "table" and st.profiled.at then
    local okD, day = pcall(os.date, "%Y-%m-%d", st.profiled.at)
    last = string.format("; last profiling %s on %s", okD and day or "?", tostring(st.profiled.surf or "?"))
    if st.lim then last = last .. " (" .. PN.limitText(st.lim) .. ")" end
  end
  notice(string.format("Fearless Driver: %s - %s; learning events own AI %d / game AI %d / profile %d; %s%s",
    st.car, runsKm(st), st.own, st.game_ai, st.profile or 0, grip, last))
end

local function forgetLearning()
  local m, car = main(), carName()
  local ok, why = m.forgetProfile()
  if ok then
    notice("Fearless Driver: " .. (car or "this car") .. " - learning forgotten")
  elseif why == "running" then
    notice("Fearless Driver: stop the AI first - the learning was not forgotten")
  else
    notice("Fearless Driver: the learning could not be forgotten (" .. tostring(why) .. ")")
  end
end

local function forgetTuning()
  local ts = G("fearless_tunestore")
  if type(ts) ~= "table" or type(ts.forget) ~= "function" then
    notice("Fearless Driver: tuning is not available")
    return
  end
  local ok, why = ts.forget()
  if ok then
    notice("Fearless Driver: tuning forgotten - the thresholds are back to the defaults")
  else
    notice("Fearless Driver: the tuning could not be forgotten (" .. tostring(why) .. ")")
  end
end

-- onSelect results (core_quickAccess.itemSelectCallback).
local RELOAD, HIDE = {"reload"}, {"hide"}

local function item(title, icon, desc, fn, result)
  return {title = title, icon = icon, desc = desc, onSelect = function()
    local ok, err = pcall(fn)
    if not ok then logMsg("E", "menu action failed: " .. tostring(err)) end
    return result or RELOAD
  end}
end

-- "Profile car", or "Stop profiling" while a session runs.
local function profileItem()
  local pf = G("fearless_profiler")
  local active = type(pf) == "table" and type(pf.active) == "function" and pf.active() == true
  if active then
    return item("Stop profiling", "xmark", "Stops the profiling; the results so far are kept",
      function() G("fearless_profiler").stop("button") end, HIDE)
  end
  return item("Profile car", "AIMicrochip",
    "Measures this car's grip with a few test moves on an open, flat area (stop the car first)",
    function()
      local p = G("fearless_profiler")
      if type(p) == "table" and type(p.start) == "function" then
        p.start()
      else
        notice("Fearless Driver: profiling is not available")
      end
    end, HIDE)
end

-- The page's items for the current settings and run state.
function M.items()
  local m = main()
  if not m then return {} end
  local s, st = m.getSettings(), m.getState()
  -- a profiling session counts as running in all its phases (between its
  -- moves the drive state is manual; toggle stops the session first)
  local pf = G("fearless_profiler")
  local profiling = type(pf) == "table" and type(pf.active) == "function" and pf.active() == true
  local running = OWNED_DRIVING[st.state] == true or profiling
  local out = {
    item(running and "Stop AI" or "Start AI", running and "xmark" or "play",
      "The AI drives to the GPS destination; any steering or pedal input takes control back",
      m.toggle, HIDE),
    profileItem(),
    item("Driver: " .. DRIVER_NAME[s.driver], "steeringWheelSporty",
      "Switch between the own AI and the game AI (from the next run)",
      function() m.setDriver(OTHER_DRIVER[s.driver]) end),
  }
  if s.driver == "own" then
    out[#out + 1] = item(string.format("Limit cap - (%d%%)", percent(s.cap)), "mathLessThan",
      "Lower ceiling for how close to the grip limit the own AI drives", m.capDown)
    out[#out + 1] = item(string.format("Limit cap + (%d%%)", percent(s.cap)), "mathGreaterThan",
      "Higher ceiling for how close to the grip limit the own AI drives", m.capUp)
  else
    out[#out + 1] = item(string.format("Aggression - (%.1f)", s.aggression), "mathLessThan",
      "The game AI drives more calmly", m.aggressionDown)
    out[#out + 1] = item(string.format("Aggression + (%.1f)", s.aggression), "mathGreaterThan",
      "The game AI drives more aggressively", m.aggressionUp)
  end
  out[#out + 1] = item("Driving line: " .. (s.showLine and "shown" or "hidden"), "routeSimple",
    "Draws the route the AI follows and where it plans to stop",
    function() m.setShowLine(not s.showLine) end)
  out[#out + 1] = item("Obstacle detection: " .. (s.obstacles and "on" or "off"), "roadblockL",
    "Stops the AI in front of static objects on the road (from the next run)",
    function() m.setObstacles(not s.obstacles) end)
  if s.driver == "own" then
    out[#out + 1] = item("Obstacle evasion: " .. (s.evasion and "on" or "off"), "road",
      "The own AI drives around a short obstacle when it fits past, otherwise it stops (from the next run)",
      function() m.setEvasion(not s.evasion) end)
    out[#out + 1] = item("Line choice: " .. (s.line == "centre" and "road centre" or "full road"), "routeSimple",
      "The own AI cuts corners within the road's width, or keeps to the road's centre (from the next run)",
      function() m.setLine(s.line == "centre" and "full" or "centre") end)
  end
  out[#out + 1] = item(profileTitle(profileState()), "info", "Shows what the mod has learned about this car",
    profileStatus, HIDE)
  out[#out + 1] = item("Forget this car's learning", "xmark",
    "Resets this car's profile (this exact configuration) to the defaults", forgetLearning)
  out[#out + 1] = item("Forget tuning", "xmark",
    "Resets the driver's tuned thresholds to the defaults", forgetTuning)
  return out
end

local generatorFailed = false
local function generate(entries)
  local ok, res = pcall(M.items)
  if not ok then
    if not generatorFailed then logMsg("E", "menu page failed: " .. tostring(res)) end
    generatorFailed = true
    return
  end
  for _, e in ipairs(res) do entries[#entries + 1] = e end
end

-- Idempotent (uniqueID): called at load and from the quick access hook.
local function register()
  local qa = G("core_quickAccess")
  if not qa or type(qa.addEntry) ~= "function" then return false end
  qa.addEntry(CATEGORY)
  qa.addEntry({level = LEVEL, uniqueID = PAGE_ID, generator = generate})
  return true
end

-- The action fearless_menu: opens the page, or closes the menu if it is open.
function M.open()
  local ok, err = pcall(function()
    local qa = G("core_quickAccess")
    if not (qa and type(qa.toggle) == "function" and register()) then
      notice("Fearless Driver: the quick access menu is not available")
      return
    end
    qa.toggle(LEVEL)
  end)
  if not ok then logMsg("E", "menu open failed: " .. tostring(err)) end
end

M.LEVEL = LEVEL
M.SETTINGS_PATH = SETTINGS_PATH

function M.onRegisterQuickAccessMenus()
  local ok, err = pcall(register)
  if not ok then logMsg("E", "menu registration failed: " .. tostring(err)) end
end

function M.onExtensionLoaded()
  local ok, err = pcall(function()
    loadSettings()
    register()
  end)
  if not ok then logMsg("E", "fearless_menu load failed: " .. tostring(err)) end
end

return M
