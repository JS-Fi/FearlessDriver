-- Fearless Driver mod entry point, run by the mod manager when the mod is mounted.
-- Flagging the extensions "manual" makes the mod manager load them right
-- after the modScripts and keeps them loaded across level changes.
-- extensions.load() here would log a deprecation warning, so it is only a
-- fallback for game versions without setExtensionUnloadMode.
local EXTENSIONS = {"fearless_util", "fearless_net", "fearless_log", "fearless_main", "fearless_menu",
  "fearless_link"}
-- The fallback loads the public extensions; their dependencies come along.
local PUBLIC_EXTENSIONS = {"fearless_main", "fearless_menu", "fearless_link"}

local function logMsg(level, msg)
  local f = rawget(_G, "log")
  if type(f) == "function" then pcall(f, level, "fearless", msg) end
end

local setMode = rawget(_G, "setExtensionUnloadMode")
if type(setMode) == "function" then
  for _, name in ipairs(EXTENSIONS) do
    local ok, err = pcall(setMode, name, "manual")
    if not ok then logMsg("E", "setExtensionUnloadMode(" .. name .. ") failed: " .. tostring(err)) end
  end
else
  local ext = rawget(_G, "extensions")
  for _, name in ipairs(PUBLIC_EXTENSIONS) do
    local ok, err = pcall(function() ext.load(name) end)
    if not ok then logMsg("E", "extensions.load(" .. name .. ") failed: " .. tostring(err)) end
  end
end
