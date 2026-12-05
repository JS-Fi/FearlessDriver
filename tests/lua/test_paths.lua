-- Fallback paths: mod extensions export no deprecated lifecycle names, and the
-- modScript falls back to extensions.load without setExtensionUnloadMode.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")

T.test("mod extensions export no deprecated lifecycle names (the game renames them)", function()
  for _, spec in ipairs({{E.GE_DIR, {"fearless_util", "fearless_net"}}, {E.VEHICLE_DIR, {"fearless_vdrive", "fearless_vinput"}}}) do
    for _, name in ipairs(spec[2]) do
      local chunk = assert(loadfile(E.pathFor(spec[1], name)))
      setfenv(chunk, setmetatable({}, {__index = _G}))
      local ok, M = pcall(chunk)
      T.ok(ok and type(M) == "table", name .. " loads as a table")
      if ok and type(M) == "table" then
        for old in pairs(E.DEPRECATED_NAMES) do T.eq(M[old], nil, name .. " exports " .. old) end
        T.eq(M.onUnload, nil, name .. " exports onUnload")
      end
    end
  end
end)

T.test("modScript fallback: extensions.load when setExtensionUnloadMode is missing", function()
  local game = W.gameLikeGE()
  rawset(game.genv, "setExtensionUnloadMode", nil)
  local loaded = {}
  rawset(game.genv, "extensions", {load = function(name) loaded[#loaded + 1] = name end})
  W.runModScript(game)
  T.deepEq(loaded, {"fearless_main", "fearless_menu", "fearless_link"}, "public extensions loaded")
  rawset(game.genv, "extensions", nil)
  W.runModScript(game)
  local logged = false
  for _, l in ipairs(game.logs) do if l.level == "E" and l.msg:find("extensions.load") then logged = true end end
  T.ok(logged, "missing extensions logged, not raised")
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)

return T
