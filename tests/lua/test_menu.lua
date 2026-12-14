-- fearless_menu (docs/v0.3-plan.md 2, 4): the quick access page, the
-- settings file and the settings on their way to the car (limit cap,
-- obstacle detection, the driving line drawn by fearless_vdraw).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local H = require("ge_drive")
local json = require("json")

local PATH = "/fearless/settings.json"
local LEVEL = "/root/sandbox/fearless/"

-- core_quickAccess stand-in: addEntry with the game's uniqueID rule, toggle.
local function fakeQuickAccess()
  local qa = {tree = {}, toggles = {}}
  function qa.addEntry(args)
    local list = qa.tree[args.level] or {}
    qa.tree[args.level] = list
    for i, v in ipairs(list) do
      if args.uniqueID and v.uniqueID == args.uniqueID then list[i] = args return true end
    end
    list[#list + 1] = args
    return true
  end
  function qa.toggle(level) qa.toggles[#qa.toggles + 1] = level end
  return qa
end

-- A GE with fearless_menu (and so fearless_main) loaded. opts.settings: the
-- settings file's table; opts.qa = false: no core_quickAccess.
local function newGame(opts)
  opts = opts or {}
  local game = W.gameLikeGE()
  if opts.settings then game.files[PATH] = json.encode(opts.settings) end
  if opts.qa ~= false then
    game.qa = fakeQuickAccess()
    rawset(game.genv, "core_quickAccess", game.qa)
  end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  return game
end

local function main(game) return rawget(game.genv, "fearless_main") end
local function menu(game) return rawget(game.genv, "fearless_menu") end

local function saved(game)
  local s = game.files[PATH]
  return s and json.decode(s) or nil
end

-- The page's items through the registered generator, as the game builds them.
local function page(game)
  local list = game.qa.tree[LEVEL]
  T.ok(list and #list == 1 and type(list[1].generator) == "function", "one generator on the page")
  local entries = {}
  list[1].generator(entries)
  local byTitle, titles = {}, {}
  for _, e in ipairs(entries) do
    titles[#titles + 1] = e.title
    byTitle[e.title] = e
  end
  return byTitle, titles
end

local function select(game, title)
  local items = page(game)
  T.ok(items[title], "menu has '" .. title .. "'")
  return items[title].onSelect(items[title])
end

local function screenHas(game, text)
  for _, m in ipairs(game.screen) do
    if tostring(m):find(text, 1, true) then return true end
  end
  return false
end

local DEFAULTS = {driver = "own", level = 100, obstacles = true, evasion = true, showLine = false,
  line = "full", dataMode = false}

-- Settings file -------------------------------------------------------------------

T.test("menu settings: no file -> defaults, nothing written", function()
  local game = newGame()
  T.deepEq(main(game).getSettings(), DEFAULTS, "defaults")
  T.eq(game.files[PATH], nil, "no settings file written at load")
  T.eq(#E.leaks(game.genv), 0, "no leaks: " .. table.concat(E.leaks(game.genv), ","))
end)

T.test("menu settings: a saved file is restored silently", function()
  local file = {version = 1, driver = "game", level = 120, obstacles = false, evasion = false,
    showLine = true, line = "centre", dataMode = true}
  local game = newGame({settings = file})
  T.deepEq(main(game).getSettings(), {driver = "game", level = 120, obstacles = false,
    evasion = false, showLine = true, line = "centre", dataMode = true}, "restored")
  T.eq(#game.screen, 0, "no notices for a restore")
  T.eq(game.files[PATH], json.encode(file), "the file is not rewritten at load")
end)

T.test("menu settings: invalid values are skipped and logged, out-of-range ones clamped", function()
  local game = newGame({settings = {driver = "bus", level = "fast", obstacles = "yes", evasion = 0,
    showLine = 1, line = "left", dataMode = "on"}})
  local s = main(game).getSettings()
  T.eq(s.driver, "own", "unknown driver skipped")
  T.eq(s.level, 100, "text level skipped")
  T.eq(s.obstacles, true, "non-boolean obstacles skipped")
  T.eq(s.evasion, true, "non-boolean evasion skipped")
  T.eq(s.showLine, false, "non-boolean showLine skipped")
  T.eq(s.line, "full", "unknown line skipped")
  T.eq(s.dataMode, false, "non-boolean dataMode skipped")
  local warned = 0
  for _, l in ipairs(game.logs) do
    if l.level == "W" and l.msg:find(PATH, 1, true) then warned = warned + 1 end
  end
  T.eq(warned, 7, "seven invalid values logged")
  local clamped = newGame({settings = {level = 400}})
  T.eq(main(clamped).getSettings().level, 150, "level clamped to 150%")
  clamped = newGame({settings = {level = 12}})
  T.eq(main(clamped).getSettings().level, 30, "level clamped to 30%")
end)

T.test("menu settings: a broken file keeps the defaults", function()
  local game = W.gameLikeGE()
  game.files[PATH] = "{not json"
  rawset(game.genv, "jsonReadFile", function() error("parse error") end)
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  T.deepEq(main(game).getSettings(), DEFAULTS, "defaults")
end)

T.test("menu settings: every change is written, also from the aggression keys; a new session reads it", function()
  local game = newGame()
  local M = main(game)
  M.setLevel(80)
  T.eq(saved(game).level, 80, "level written")
  T.eq(saved(game).version, 1, "version")
  T.eq(saved(game).cap, nil, "no cap any more")
  T.eq(saved(game).aggression, nil, "no aggression any more")
  M.aggressionUp()
  T.eq(saved(game).level, 90, "the aggression key changes the level")
  M.setDriver("game")
  M.setObstacles(false)
  M.setEvasion(false)
  M.setShowLine(true)
  M.setLine("centre")
  M.toggleDataMode()
  T.deepEq(saved(game), {version = 1, driver = "game", level = 90, obstacles = false,
    evasion = false, showLine = true, line = "centre", dataMode = true}, "all fields")
  local again = newGame({settings = saved(game)})
  T.deepEq(main(again).getSettings(), {driver = "game", level = 90, obstacles = false,
    evasion = false, showLine = true, line = "centre", dataMode = true}, "the next session restores them")
end)

T.test("menu settings: a failing write is logged, the change still applies", function()
  local game = newGame()
  rawset(game.genv, "jsonWriteFile", function() return false end)
  T.ok(main(game).setLevel(90), "setLevel")
  T.eq(main(game).getSettings().level, 90, "level applied")
  local logged = false
  for _, l in ipairs(game.logs) do if l.level == "E" and l.msg:find("cannot write", 1, true) then logged = true end end
  T.ok(logged, "write failure logged")
end)

-- Page ------------------------------------------------------------------------------

T.test("menu page: registered as a sandbox category and a page; own-driver items", function()
  local game = newGame()
  local cats = game.qa.tree["/root/sandbox/"]
  T.ok(cats and #cats == 1 and cats[1]["goto"] == LEVEL and cats[1].title == "Fearless Driver", "category")
  local _, titles = page(game)
  T.deepEq(titles, {"Start AI", "Profile car", "Driver: own AI", "Level - (100%)", "Level + (100%)",
    "Driving line: hidden", "Obstacle detection: on", "Obstacle evasion: on", "Line choice: full road",
    "Profile: 0 runs, 0.0 km", "Forget this car's learning", "Forget tuning"}, "own-driver page")
  menu(game).onRegisterQuickAccessMenus()
  menu(game).onRegisterQuickAccessMenus()
  T.eq(#game.qa.tree["/root/sandbox/"], 1, "re-registering keeps one category")
  T.eq(#game.qa.tree[LEVEL], 1, "re-registering keeps one page")
end)

T.test("menu page: Profile car starts the profiler; Stop profiling while a session runs", function()
  local game = newGame()
  local real = rawget(game.genv, "fearless_profiler")
  local calls = {}
  local active = false
  rawset(game.genv, "fearless_profiler", {active = function() return active end,
    start = function() calls[#calls + 1] = "start" return true end,
    stop = function(why) calls[#calls + 1] = "stop:" .. tostring(why) end})
  local _, titles = page(game)
  T.eq(titles[2], "Profile car", "next to the AI start item")
  T.deepEq(select(game, "Profile car"), {"hide"}, "the page closes")
  T.deepEq(calls, {"start"}, "start called")
  active = true
  _, titles = page(game)
  T.eq(titles[2], "Stop profiling", "label while a session runs")
  T.deepEq(select(game, "Stop profiling"), {"hide"}, "the page closes")
  T.deepEq(calls, {"start", "stop:button"}, "stop(\"button\") called")
  rawset(game.genv, "fearless_profiler", nil)
  select(game, "Profile car")
  T.ok(screenHas(game, "profiling is not available"), "no profiler: a notice, no error")
  rawset(game.genv, "fearless_profiler", real)
end)

-- Codex 0.3.7: between its moves the drive state is manual; the AI item
-- still reads Stop AI while a profiling session runs.
T.test("menu page: the AI item reads Stop AI while a profiling session runs", function()
  local game = newGame()
  local real = rawget(game.genv, "fearless_profiler")
  rawset(game.genv, "fearless_profiler", {active = function() return true end, start = function() return true end,
    stop = function() end})
  local _, titles = page(game)
  T.eq(titles[1], "Stop AI", "Stop AI during profiling")
  rawset(game.genv, "fearless_profiler", real)
  _, titles = page(game)
  T.eq(titles[1], "Start AI", "Start AI again after it")
end)

T.test("menu page: the items change the settings and reload; limits hold", function()
  local game = newGame()
  local M = main(game)
  T.deepEq(select(game, "Level - (100%)"), {"reload"}, "reload after a change")
  T.eq(M.getSettings().level, 90, "level down")
  for _ = 1, 8 do select(game, (string.format("Level - (%d%%)", M.getSettings().level))) end
  T.eq(M.getSettings().level, 30, "level stops at 30%")
  select(game, "Level + (30%)")
  T.eq(M.getSettings().level, 40, "level up")
  T.ok(screenHas(game, "level 40%"), "level notice")
  select(game, "Obstacle evasion: on")
  T.eq(M.getSettings().evasion, false, "evasion off")
  T.ok(screenHas(game, "obstacle evasion off"), "evasion notice")
  T.ok(page(game)["Obstacle evasion: off"], "the title shows the new value")
  select(game, "Line choice: full road")
  T.eq(M.getSettings().line, "centre", "line to the road's centre")
  T.ok(screenHas(game, "driving line road centre"), "line notice")
  T.ok(page(game)["Line choice: road centre"], "the line's title shows the new value")
  select(game, "Driver: own AI")
  T.eq(M.getDriver(), "game", "driver switched")
  local _, titles = page(game)
  T.deepEq(titles, {"Start AI", "Profile car", "Driver: game AI", "Level - (40%)", "Level + (40%)",
    "Driving line: hidden", "Obstacle detection: on", "Profile: 0 runs, 0.0 km", "Forget this car's learning", "Forget tuning"},
    "game-driver page")
  select(game, "Level + (40%)")
  T.eq(M.getSettings().level, 50, "level up (game AI page)")
  select(game, "Driving line: hidden")
  T.eq(M.getSettings().showLine, true, "line shown")
  select(game, "Obstacle detection: on")
  T.eq(M.getSettings().obstacles, false, "obstacles off")
  T.ok(screenHas(game, "obstacle detection off"), "obstacle notice")
  T.deepEq(select(game, "Profile: 0 runs, 0.0 km"), {"hide"}, "the status hides the menu")
  T.ok(screenHas(game, "no grip learned yet"), "profile notice")
  T.eq(saved(game).obstacles, false, "the page's changes are saved")
  T.eq(saved(game).evasion, false, "evasion saved")
  T.eq(saved(game).line, "centre", "line saved")
end)

T.test("menu profile status: the grip line names the confirmed limits per surface (0.4.7)", function()
  local game = newGame()
  local pr = rawget(game.genv, "fearless_profiles")
  T.ok(type(pr) == "table" and type(pr.status) == "function", "fearless_profiles loaded")
  local st = {car = "luxsedan", runs = 7, km = 12.5, own = 40, game_ai = 0, profile = 0, surfaces = 1, bestConf = 0,
    gripText = "1 surface learned: DIRT_DUSTY not yet confirmed"}
  pr.status = function() return st end
  select(game, "Profile: 7 runs, 12.5 km")
  T.ok(screenHas(game, "1 surface learned: DIRT_DUSTY not yet confirmed"), "not yet confirmed, no 0%")
  T.ok(not screenHas(game, "best confidence 0%"), "no 0%")
  st.gripText = "1 surface learned: DIRT_DUSTY 1 confirmed limit (best confidence 10%)"
  select(game, "Profile: 7 runs, 12.5 km")
  T.ok(screenHas(game, "DIRT_DUSTY 1 confirmed limit (best confidence 10%)"), "one confirmed")
  -- a status without the line (an older fearless_profiles): the old text
  st.gripText, st.bestConf = nil, 0.1
  select(game, "Profile: 7 runs, 12.5 km")
  T.ok(screenHas(game, "1 surface learned (best confidence 10%)"), "fallback")
end)

T.test("menu page: Start AI starts a run and hides the menu, then the item reads Stop AI", function()
  local game = newGame()
  W.setGpsRoute(game, {"a", "b", "c"})
  main(game).setDriver("game", true)
  T.deepEq(select(game, "Start AI"), {"hide"}, "hide after start")
  T.eq(main(game).getState().state, "starting", "run starting")
  local items = page(game)
  T.ok(items["Stop AI"], "Stop AI while the run is on")
end)

T.test("menu page: the generator never raises (a broken fearless_main gives no items)", function()
  local game = newGame()
  main(game).getSettings = function() error("boom") end
  local entries = {}
  T.noThrow(function() game.qa.tree[LEVEL][1].generator(entries) end, "generator")
  T.eq(#entries, 0, "no items")
  T.noThrow(function() game.qa.tree[LEVEL][1].generator(entries) end, "again")
  local errors = 0
  for _, l in ipairs(game.logs) do if l.level == "E" and l.msg:find("menu page failed", 1, true) then errors = errors + 1 end end
  T.eq(errors, 1, "logged once")
end)

T.test("menu open: toggles the page; without quick access a notice, no error", function()
  local game = newGame()
  menu(game).open()
  T.deepEq(game.qa.toggles, {LEVEL}, "toggle(LEVEL)")
  local bare = newGame({qa = false})
  T.noThrow(function() menu(bare).open() end, "open without core_quickAccess")
  T.ok(screenHas(bare, "quick access menu is not available"), "notice")
  -- core_quickAccess loaded after the mod: open() registers the page first.
  bare.qa = fakeQuickAccess()
  rawset(bare.genv, "core_quickAccess", bare.qa)
  menu(bare).open()
  T.ok(bare.qa.tree[LEVEL], "registered on open")
  T.deepEq(bare.qa.toggles, {LEVEL}, "then toggled")
end)

-- Settings on the car --------------------------------------------------------------

local function vdraw(game) return rawget(game.venv, "fearless_vdraw") end

-- The fake car's debug draw proxy: counts spheres by radius.
local function drawProxy(game)
  local d = {n = 0, big = 0}
  rawget(game.venv, "obj").debugDrawProxy = {drawSphere = function(_, r, pos, col)
    assert(type(r) == "number" and pos ~= nil and col ~= nil, "drawSphere(r, pos, color)")
    d.n = d.n + 1
    if r >= 0.5 then d.big = d.big + 1 end
  end}
  return d
end

T.test("menu settings on the car: own run at level 120 %, obstacles off and the line shown", function()
  local game = H.newGame()
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  local M = H.main(game)
  M.setLevel(120)
  M.setObstacles(false)
  M.setShowLine(true)
  local starts0 = #game.sent
  H.startOwn(game)
  local start = H.sentCmds(game, "start", starts0 + 1)[1]
  T.ok(start and start.code:find("cap = 1, obstacles = false", 1, true), "start options: " .. tostring(start and start.code))
  T.ok(start and start.code:find("level = 120", 1, true), "the level goes with the start: " .. tostring(start and start.code))
  T.ok(not start.code:find("explore", 1, true), "the car draws the experiments from the level")
  H.stepUntil(game, function(g) return H.vown(g).plan() and H.vown(g).plan().v > 0 end, 300)
  T.near(H.vown(game).plan().f, 0.7, 1e-9, "f = 0.70: the level does not touch the limit share")
  T.eq(H.vown(game).debugState().level, 120, "the car's level")
  T.eq(H.vown(game).debugState().explore.p, 0.6, "experiments from the level (120 %: 0.6 since q162, was 0.5)")
  T.eq(rawget(game.venv, "fearless_vobstacle").debugState().enabled, false, "no obstacle scan")
  T.eq(vdraw(game).isEnabled(), true, "line on in the car")
  local d = drawProxy(game)
  vdraw(game).onDebugDraw()
  T.ok(d.n >= 20, "route points drawn: " .. d.n)
  M.setLevel(100)
  H.step(game)
  H.step(game)
  T.eq(#H.sentCmds(game, "setLevel"), 1, "setLevel sent while driving")
  T.eq(H.vown(game).debugState().level, 100, "the level follows mid-run")
  T.eq(H.vown(game).debugState().explore, nil, "no experiments at 100 %")
  T.near(H.vown(game).plan().f, 0.7, 1e-9, "f stays 0.70")
  M.setShowLine(false)
  H.step(game)
  T.eq(vdraw(game).isEnabled(), false, "line off in the car")
  d = drawProxy(game)
  vdraw(game).onDebugDraw()
  T.eq(d.n, 0, "nothing drawn when off")
end)

T.test("menu settings on the car: default own run scans for obstacles and draws nothing", function()
  local game = H.newGame()
  H.startOwn(game)
  H.stepUntil(game, function(g) return H.vown(g).plan() ~= nil end, 300)
  T.near(H.vown(game).plan().f, 0.7, 1e-9, "f = 0.70 at the default level")
  T.eq(rawget(game.venv, "fearless_vobstacle").debugState().enabled, true, "obstacle scan on")
  T.ok(H.vown(game).debugState().ev ~= nil, "evasion on by default")
  T.eq(vdraw(game).isEnabled(), false, "line off by default")
end)

T.test("menu settings on the car: own run with evasion off scans for obstacles but does not evade", function()
  local game = H.newGame()
  H.main(game).setEvasion(false, true)
  local n0 = #game.sent
  H.startOwn(game)
  local start = H.sentCmds(game, "start", n0 + 1)[1]
  T.ok(start and start.code:find("obstacles = true, evasion = false", 1, true), "start: " .. tostring(start and start.code))
  H.stepUntil(game, function(g) return H.vown(g).plan() ~= nil end, 300)
  T.eq(rawget(game.venv, "fearless_vobstacle").debugState().enabled, true, "obstacle scan on")
  T.eq(H.vown(game).debugState().ev, nil, "no evader")
end)

T.test("menu settings on the car: game AI run with obstacles off; its window line is drawn", function()
  local game = H.newGame({segments = {{len = 300}}})
  local M = H.main(game)
  M.setDriver("game", true)
  M.setObstacles(false, true)
  M.setShowLine(true, true)
  local n0 = #game.sent
  M.toggle()
  local start = H.sentCmds(game, "start", n0 + 1)[1]
  T.ok(start and start.code:find("{aggression = 0.6, obstacles = false, profile = {", 1, true), "start: " .. tostring(start and start.code))
  H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60)
  local scan = rawget(game.venv, "fearless_vobstacle").debugState()
  T.ok(scan and scan.enabled == false and scan.path, "the window arrives, the scan is off")
  local d = drawProxy(game)
  vdraw(game).onDebugDraw()
  T.ok(d.n >= 20, "the game AI's window drawn: " .. d.n)
end)

T.test("vdraw: no run, no path -> nothing drawn and no error", function()
  local game = H.newGame()
  game.gveh:queueLuaCommand('extensions.load("fearless_vdrive")')
  H.step(game)
  vdraw(game).setEnabled(true)
  local d = drawProxy(game)
  T.noThrow(function() vdraw(game).onDebugDraw() end, "draw without a run")
  T.eq(d.n, 0, "nothing drawn")
end)

-- The own driver's traffic in the driving line (0.4.0 10.6) ---------------------------------------

T.test("vdraw: the own driver's traffic: class-coloured boxes, a crossing car's prediction, cross stop and pass", function()
  local FT = require("fake_traffic")
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = 15}})
  local y0, z = game.car.y, game.mapNodes[game.names[1]].pos.z
  local line = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    line[#line + 1] = {p.x, p.y, p.z}
  end
  FT.install(game, {
    {id = 201, path = line, s0 = 90, speed = 12, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 202, path = {{0, y0 + 300, z}, {0, y0 - 400, z}}, speed = 12, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 203, path = {{-200, y0 + 150, z}, {200, y0 + 150, z}}, s0 = 130, speed = 10, offset = 0, len = 4.5, wid = 1.9},
    {id = 204, path = line, s0 = 300, speed = 0, offset = 3.2, parked = true, len = 4.5, wid = 1.9},
  })
  H.main(game).setShowLine(true, true)
  H.startOwn(game)
  local function classes()
    local st = H.vown(game).debugState()
    local out = {}
    for id, tr in pairs(st and st.traffic and st.traffic.tracks or {}) do out[id] = tr.class end
    return out
  end
  T.ok(H.stepUntil(game, function()
    local c = classes()
    return c[201] == "lead" and c[202] == "oncoming" and c[203] == "crossing"
  end, 600), "lead, oncoming and crossing tracked: " .. (function()
    local o = {}
    for id, c in pairs(classes()) do o[#o + 1] = id .. "=" .. tostring(c) end
    return table.concat(o, " ") .. " " .. H.trail(game)
  end)())
  local d = {lines = 0, cols = {}, balls = {}, texts = {}}
  local proxy = {
    drawSphere = function(_, r, pos, col)
      assert(type(r) == "number" and pos ~= nil and col ~= nil, "drawSphere(r, pos, color)")
      d.balls[r] = (d.balls[r] or 0) + 1
    end,
    drawLine = function(_, a, b, col)
      assert(a ~= nil and b ~= nil and col ~= nil, "drawLine(a, b, color)")
      d.lines = d.lines + 1
      d.cols[table.concat({col[1] or col.r, col[2] or col.g, col[3] or col.b}, ",")] = true
    end,
    drawText = function(_, pos, col, txt)
      assert(pos ~= nil and col ~= nil and type(txt) == "string", "drawText(pos, color, text)")
      d.texts[#d.texts + 1] = txt
    end,
  }
  rawget(game.venv, "obj").debugDrawProxy = proxy
  local st = H.vown(game).debugState()
  -- (display only: a crossing stop and a pass set by hand, put back after)
  local cs0, ps0 = st.crossStop, st.pass
  st.crossStop = {stopS = st.path.length * 0.5, id = 203}
  st.pass = {plan = {id = 201}, crossed = true}
  local logs0 = #game.logs
  vdraw(game).onDebugDraw()
  st.crossStop, st.pass = cs0, ps0
  for i = logs0 + 1, #game.logs do
    T.ok(not tostring(game.logs[i].msg):find("draw failed", 1, true), "no draw error: " .. tostring(game.logs[i].msg))
  end
  local nCol = 0
  for _ in pairs(d.cols) do nCol = nCol + 1 end
  T.ok(d.lines >= 4 * 4 + 6, "4 boxes and a prediction line: " .. d.lines)
  T.ok(nCol >= 4, "class colours: " .. nCol)
  T.eq(d.balls[0.7], 1, "the crossing stop ball")
  T.eq(d.texts[1], "pass 201 out", "the pass state as text")
  -- without drawLine / drawText: no boxes, the pass as a ball, no error
  local n = 0
  rawget(game.venv, "obj").debugDrawProxy = {drawSphere = function(_, r) if r == 0.5 then n = n + 1 end end}
  st.pass = {plan = {id = 201}, done = true}
  vdraw(game).onDebugDraw()
  st.pass = ps0
  T.eq(n, 1, "the pass as a ball")
  for i = logs0 + 1, #game.logs do
    T.ok(not tostring(game.logs[i].msg):find("draw failed", 1, true), "no draw error: " .. tostring(game.logs[i].msg))
  end
end)
