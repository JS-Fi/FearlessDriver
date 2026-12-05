-- fearless_tunestore (docs/self-tune-plan.md 9, item 7): GE's tuning state and
-- file /fearless/tune.json, its log events and the menu's "Forget tuning".
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local H = require("ge_drive")
local json = require("json")

local PATH = "/fearless/tune.json"
local WAIT = "stand_wait_s"

local function newStore(opts)
  opts = opts or {}
  local game = W.gameLikeGE()
  if opts.file ~= nil then game.files[PATH] = opts.file end
  game.logged = {}
  rawset(game.genv, "fearless_log", {event = function(name, rec) game.logged[#game.logged + 1] = {name = name, rec = rec} end})
  E.loadExtension(game.genv, E.GE_DIR, "fearless_tunestore")
  return game, rawget(game.genv, "fearless_tunestore")
end

local function onDisk(game) return game.files[PATH] and json.decode(game.files[PATH]) or nil end

local function tuneEvents(game, what)
  local out = {}
  for _, l in ipairs(game.logged) do
    if l.name == "tune" and (what == nil or l.rec.what == what) then out[#out + 1] = l.rec end
  end
  return out
end

T.test("tunestore: no file gives the defaults, applied values and tuned values", function()
  local game, S = newStore()
  local v = S.values()
  T.eq(v[WAIT], 3.0, "default wait")
  T.eq(v.standoff_s, 2.0, "default standoff")
  T.eq(v.meet_free_gap, 0.6, "default gap")
  T.eq(v.tuned[WAIT], 3.0, "tuned wait")
  T.eq(S.info().what, "created", "created")
  T.eq(game.files[PATH], nil, "reading writes nothing")
end)

T.test("tunestore: record saves the state, logs a tune event on a change and values() follows", function()
  local game, S = newStore()
  for i = 1, 3 do
    local ch = S.record("stair", WAIT, "*", "bolder_ok")
    T.eq(ch ~= nil, i == 3, "a change on the third only")
  end
  local d = onDisk(game)
  T.eq(d.schema, 1, "schema")
  T.eq(d.state[WAIT].keys["*"].value, 2.75, "value on disk")
  T.eq(S.values()[WAIT], 2.75, "applied")
  local ev = tuneEvents(game, "change")
  T.eq(#ev, 1, "one change event")
  T.eq(ev[1].name, WAIT, "event name")
  T.eq(ev[1].old, 3.0, "old")
  T.eq(ev[1].new, 2.75, "new")
  T.eq(ev[1].kind, "stair", "kind")
  -- a shadow param: tuned moves, applied stays
  for _ = 1, 40 do S.record("track", "meet_free_gap", "*", 0.0) end
  local v = S.values()
  T.eq(v.meet_free_gap, 0.6, "applied stays the default in shadow")
  T.ok(v.tuned.meet_free_gap > 0.6, "tuned moved")
  S.record("veto", WAIT, "*", "damage")
  T.ok(S.values()[WAIT] > 2.75, "veto cautious")
  T.eq(S.record("nonsense", WAIT, "*", 1), nil, "unknown kind")
  T.eq(S.record("stair", "nope", "*", "bad"), nil, "unknown name")
end)

T.test("tunestore: the saved file is read back by the next load (a Ctrl+R)", function()
  local game, S = newStore()
  for _ = 1, 3 do S.record("stair", WAIT, "*", "bolder_ok") end
  S.record("track", "meet_free_gap", "*", 0.9)
  local text = game.files[PATH]
  local _, S2 = newStore({file = text})
  T.eq(S2.info().what, "loaded", "loaded")
  T.eq(S2.values()[WAIT], 2.75, "the value survived")
  T.deepEq(S2.state(), S.state(), "the whole state survived")
end)

T.test("tunestore: forget empties the state, saves and logs a reset", function()
  local game, S = newStore()
  for _ = 1, 3 do S.record("stair", WAIT, "*", "bolder_ok") end
  T.ok(S.forget(), "forgotten")
  T.eq(S.values()[WAIT], 3.0, "back to the default")
  T.eq(next(onDisk(game).state), nil, "empty on disk")
  T.eq(#tuneEvents(game, "reset"), 1, "reset logged")
end)

T.test("tunestore: a broken file or a foreign schema -> defaults, kept aside at the first save", function()
  local game, S = newStore({file = "{not json"})
  T.eq(S.info().what, "invalid", "invalid")
  T.eq(S.info().why, "parse", "parse")
  T.eq(S.values()[WAIT], 3.0, "defaults")
  T.eq(game.files[PATH], "{not json", "reading keeps the broken file")
  T.eq(#tuneEvents(game, "invalid"), 1, "invalid logged")
  S.record("stair", WAIT, "*", "bad")
  T.eq(game.files["/fearless/tune.bad.json"], "{not json", "kept aside")
  T.eq(onDisk(game).state[WAIT].keys["*"].value, 3.75, "the new file written")

  local game2, S2 = newStore({file = json.encode({schema = 2, state = {}})})
  T.eq(S2.info().why, "schema", "foreign schema")
  S2.save()
  T.ok(game2.files["/fearless/tune.bad.json"] ~= nil, "the foreign file kept aside")
end)

T.test("tunestore: garbage inside a valid file is cleaned, never an error", function()
  local file = json.encode({schema = 1, state = {[WAIT] = {v = 1, keys = {["*"] = {value = 99, n = 7, hold = 99}}},
    unknown = {v = 1, keys = {}}, standoff_s = {v = 99, keys = {["*"] = {value = 3}}}}})
  local _, S = newStore({file = file})
  T.eq(S.info().what, "loaded", "loaded")
  T.eq(S.values()[WAIT], 6.0, "clamped to the safe maximum")
  T.eq(S.values().standoff_s, 2.0, "an old schema dropped")
end)

T.test("tunestore: a write failure is reported, not raised", function()
  local game, S = newStore()
  rawset(game.genv, "jsonWriteFile", function() return false end)
  T.eq(S.record("stair", WAIT, "*", "bad") ~= nil, true, "the change still returns")
  local ok, why = S.save()
  T.eq(ok, false, "save fails")
  T.eq(why, "write", "why")
end)

T.test("tunestore: loaded with fearless_main and the menu's Forget tuning resets it", function()
  local game = W.gameLikeGE()
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  local S = rawget(game.genv, "fearless_tunestore")
  T.ok(type(S) == "table", "loaded as a dependency of fearless_main")
  for _ = 1, 3 do S.record("stair", WAIT, "*", "bolder_ok") end
  local item
  for _, it in ipairs(rawget(game.genv, "fearless_menu").items()) do
    if it.title == "Forget tuning" then item = it end
  end
  T.ok(item, "menu item")
  T.eq(item.desc, "Resets the driver's tuned thresholds to the defaults", "description")
  local s0 = #game.screen
  item.onSelect(item)
  T.eq(S.values()[WAIT], 3.0, "tuning forgotten")
  T.ok(H.screenHas(game, "tuning forgotten", s0), "notice: " .. tostring(game.screen[#game.screen]))
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)
