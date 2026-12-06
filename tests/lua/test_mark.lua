-- queue 64: the owner's mark key (fearless_mark_good / _bad). One `mark`
-- event with who drives, the run state, the car's place and speed and the run
-- id; works with no run, never changes anything else, ignores a bad kind.
local T = require("testlib")
local json = require("json")
local H = require("ge_drive")
local newGame, step, events, startOwn = H.newGame, H.step, H.events, H.startOwn

local ACTIONS_FILE = "mod/fearless_driver/lua/ge/extensions/core/input/actions/fearless.json"

local function main(game) return rawget(game.genv, "fearless_main") end

local function steps(game, n)
  for _ = 1, n do step(game) end
end

T.test("mark: the actions - two unbound actions calling fearless_main.mark(good / bad)", function()
  local f = assert(io.open(ACTIONS_FILE, "r"))
  local data = json.decode(f:read("*a"))
  f:close()
  for kind, name in pairs({good = "fearless_mark_good", bad = "fearless_mark_bad"}) do
    local a = data[name]
    T.ok(a, name .. " exists")
    T.eq(a.title, "Fearless Driver: mark moment " .. kind, "title")
    T.ok(a.onDown:find('fearless_main.mark("' .. kind .. '")', 1, true), "calls mark: " .. a.onDown)
    T.ok(a.desc:find("~20 s", 1, true), "desc says the window")
    T.eq(a.binding, nil, "no default binding")
  end
end)

T.test("mark: no run - a mark event driven by the player with the car's place and speed, a notice", function()
  local game = newGame({car = {speed = 12}})
  steps(game, 30)
  T.eq(H.geState(game), "manual", "no run")
  T.eq(main(game).mark("good"), true, "accepted")
  local e = events(game, "mark")[1]
  T.ok(e, "mark event logged")
  local r = e and e.rec or {}
  T.eq(r.value, "good", "value")
  T.eq(r.drv, "player", "the player drives")
  T.eq(r.run_id, false, "no run id")
  T.eq(r.state, "manual", "run state")
  T.ok(type(r.ge_t) == "number", "ge_t")
  T.ok(type(r.x) == "number" and type(r.y) == "number" and type(r.z) == "number", "car position")
  T.ok(type(r.speed) == "number" and r.speed > 5, "car speed " .. tostring(r.speed))
  T.ok(H.screenHas(game, "marked good"), "confirmation notice")
end)

T.test("mark: a bad mark during the own AI's run - drv own, the run id and state", function()
  local game = newGame()
  local id = startOwn(game)
  steps(game, 30)
  T.eq(main(game).mark("bad"), true, "accepted")
  local e = events(game, "mark")[1]
  T.ok(e, "mark event logged")
  local r = e and e.rec or {}
  T.eq(r.value, "bad", "value")
  T.eq(r.drv, "own", "the own AI drives")
  T.eq(r.run_id, id, "the run id")
  T.eq(r.state, "driving", "run state")
  T.ok(H.screenHas(game, "marked bad"), "confirmation notice")
  T.eq(H.geState(game), "driving", "the run goes on")
end)

T.test("mark: logging off - the notice says so; a bad kind does nothing", function()
  local game = newGame()
  local L = rawget(game.genv, "fearless_log")
  local open = L.isOpen
  L.isOpen = function() return false end
  main(game).mark("good")
  T.ok(H.screenHas(game, "logging is off"), "notice says logging is off")
  L.isOpen = function() return true end
  local before = #game.screen
  main(game).mark("bad")
  T.ok(not H.screenHas(game, "logging is off", before + 1), "no warning with the log open")
  L.isOpen = open
  local n = #events(game, "mark")
  T.eq(main(game).mark("meh"), false, "unknown kind refused")
  T.eq(main(game).mark(nil), false, "no kind refused")
  T.eq(#events(game, "mark"), n, "nothing logged for a bad kind")
end)
