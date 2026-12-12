-- q103 phase 1 (docs/briefs/q103_level.md): the one driving level, 30-150 %. fearless/level's table, level 100 =
-- today (data mode off), level 110 = today's data-mode experiments, the level's share and sight scales above
-- that, a level change mid-run (re-drawn experiments; an accepted pass keeps its level), the settings file's
-- migration and the log's level.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local H = require("ge_drive")
local FT = require("fake_traffic")
local FC = require("fake_car")
local json = require("json")

local env = E.newEnv({})
local LV = env.require("fearless/level")

-- The pure table -------------------------------------------------------------------------

T.test("level: the calm side's table at its rows and linear between them", function()
  local rows = {
    [30] = {ceiling = 1.0, gripShare = 0.40, accelShare = 0.4, headway = 1.8, passes = false, sightX = nil},
    [50] = {ceiling = 1.15, gripShare = 0.55, accelShare = 0.55, headway = 1.3, passes = true, sightX = 1.6},
    [70] = {ceiling = 1.4, gripShare = 0.72, accelShare = 0.7, headway = 0.9, passes = true, sightX = 1.3},
    [90] = {ceiling = 2.0, gripShare = 0.90, accelShare = 0.9, headway = 0.6, passes = true, sightX = 1.1},
    [100] = {ceiling = nil, gripShare = 1.0, accelShare = 1.0, headway = 0.5, passes = true, sightX = nil},
  }
  for L, want in pairs(rows) do
    local o = LV.of(L)
    for k, v in pairs(want) do T.eq(o[k], v, string.format("%d %%: %s", L, k)) end
    T.eq(o.explore, nil, L .. " %: no experiments")
    T.eq(o.learning, false, L .. " %: the pass model learned mode")
  end
  T.eq(LV.of(40).passes, false, "40 % never overtakes")
  T.near(LV.of(60).ceiling, 1.28, 0.02, "60 %: between 50 and 70")
  T.near(LV.of(80).gripShare, 0.81, 0.01, "80 %: between 70 and 90")
  T.near(LV.of(60).headway, 1.1, 0.01, "60 %: headway")
end)

T.test("level: above 100 % the experiments: share, sight scale range, the two scales and the bend's extra", function()
  local o = LV.of(110)
  T.deepEq(o.explore, {p = 0.25, kMin = 0.5, kMax = 0.85, optK = {0.8, 0.6}}, "110 % = today's data mode")
  T.eq(o.learning, true, "the pass model learns above 100 %")
  T.eq(o.bendOver, 0.02, "110 %: +2 %")
  o = LV.of(130)
  T.deepEq(o.explore, {p = 0.4, kMin = 0.4, kMax = 0.78, optK = {0.73, 0.5}}, "130 %")
  T.eq(o.bendOver, 0.06)
  o = LV.of(150)
  T.deepEq(o.explore, {p = 0.6, kMin = 0.3, kMax = 0.7, optK = {0.65, 0.4}}, "150 %")
  T.eq(o.bendOver, 0.10)
  o = LV.of(120)
  T.near(o.explore.p, 0.325, 0.006, "120 %: between 110 and 130")
  T.near(o.explore.kMin, 0.45, 1e-9)
  T.near(o.bendOver, 0.04, 1e-9)
end)

T.test("level: values are rounded to a step and clamped; the game AI's aggression follows", function()
  T.eq(LV.valid(100), 100)
  T.eq(LV.valid(104), 100)
  T.eq(LV.valid(105), 110)
  T.eq(LV.valid(0), 30, "below the range")
  T.eq(LV.valid(999), 150, "above the range")
  T.eq(LV.valid("100"), nil, "text refused")
  T.eq(LV.valid(0 / 0), nil, "NaN refused")
  T.eq(LV.valid(math.huge), nil, "infinity refused")
  T.eq(LV.of(nil).level, 100, "no level: the default")
  T.eq(LV.of(12).level, 30)
  T.eq(LV.of(400).level, 150)
  T.eq(LV.step(100, 1), 110)
  T.eq(LV.step(150, 1), 150)
  T.eq(LV.step(30, -1), 30)
  T.eq(LV.aggression(30), 0.3)
  T.eq(LV.aggression(100), 0.6)
  T.eq(LV.aggression(150), 1.0)
  T.near(LV.aggression(60), 0.43, 0.01, "linear between 30 and 100")
  T.near(LV.aggression(130), 0.84, 0.01, "linear between 100 and 150")
end)

T.test("level: an old settings file's level (data mode on = 110, a limit cap = its share, else 100)", function()
  T.eq(LV.fromLegacy({dataMode = true}), 110)
  T.eq(LV.fromLegacy({dataMode = true, cap = 0.5}), 110, "data mode wins")
  T.eq(LV.fromLegacy({cap = 0.7}), 70)
  T.eq(LV.fromLegacy({cap = 0.65}), 70, "rounded to a step")
  T.eq(LV.fromLegacy({cap = 0.5}), 50)
  T.eq(LV.fromLegacy({cap = 1.0}), 100)
  T.eq(LV.fromLegacy({cap = 0.1}), 30, "held at 30")
  T.eq(LV.fromLegacy({aggression = 0.9}), 100, "the own AI ignores the old aggression")
  T.eq(LV.fromLegacy({driver = "own", aggression = 0.9, cap = 0.7}), 70, "own AI: the cap, not the aggression")
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.3}), 30, "game AI: the inverse of the aggression map")
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.6}), 100)
  T.eq(LV.fromLegacy({driver = "game", aggression = 1.0}), 150)
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.45}), 70, "linear, rounded to a step")
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.8}), 130)
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.1}), 30, "held at 30")
  T.eq(LV.fromLegacy({driver = "game", aggression = 2}), 150, "held at 150")
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.9, cap = 0.5}), 140, "the game AI ignores the cap")
  T.eq(LV.fromLegacy({driver = "game", aggression = 0.9, dataMode = true}), 110, "data mode wins")
  T.eq(LV.fromLegacy({driver = "game"}), 100, "no aggression saved")
  T.eq(LV.fromLegacy({driver = "game", aggression = "x"}), 100, "bad aggression")
  T.eq(LV.fromLegacy({}), 100)
  T.eq(LV.fromLegacy(nil), 100)
end)

-- Settings file migration ------------------------------------------------------------------

local PATH = "/fearless/settings.json"

local function menuGame(settings)
  local game = W.gameLikeGE()
  if settings then game.files[PATH] = json.encode(settings) end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  return game
end

local function levelOf(game) return rawget(game.genv, "fearless_main").getSettings().level end

T.test("level settings: migration from an old file; a file with a level keeps it", function()
  T.eq(levelOf(menuGame()), 100, "no file")
  T.eq(levelOf(menuGame({version = 1, dataMode = true, cap = 1.0, aggression = 0.6})), 110, "data mode was on")
  T.eq(levelOf(menuGame({version = 1, dataMode = false, cap = 0.7})), 70, "a limit cap of 70 %")
  T.eq(levelOf(menuGame({version = 1, dataMode = false, cap = 1.0, aggression = 0.9})), 100, "own AI: nothing to carry")
  T.eq(levelOf(menuGame({version = 1, driver = "game", dataMode = false, cap = 1.0, aggression = 0.9})), 140,
    "the game AI's aggression 0.9")
  T.eq(levelOf(menuGame({version = 2, level = 90, dataMode = true})), 90, "a saved level wins")
  local game = menuGame({version = 1, dataMode = true})
  T.eq(game.files[PATH], json.encode({version = 1, dataMode = true}), "the migrated level is not written at load")
  rawget(game.genv, "fearless_main").setLevel(120)
  local saved = json.decode(game.files[PATH])
  T.eq(saved.level, 120, "the next change writes the level")
  T.eq(saved.cap, nil)
  T.eq(saved.aggression, nil)
end)

-- The car: experiments by level -----------------------------------------------------------------

-- A started own run at `level` whose rng returns seq in order (then 0.9).
local function unit(level, seq, setup)
  local game = H.newGame(setup)
  if level then H.main(game).setLevel(level, true) end
  seq = seq or {}
  local n = 0
  rawset(game.venv, "levelTestRng", function() n = n + 1 return seq[n] or 0.9 end)
  local queue = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", rng = levelTestRng, ')))
  end
  H.startOwn(game)
  return game, H.vown(game).debugVeh(), H.vown(game).debugState(), function() return n end
end

T.test("level 100: no experiments and the run drives exactly as without a level (today, data mode off)", function()
  local trace = {}
  for i, strip in ipairs({false, true}) do
    local game = H.newGame()
    if strip then
      local queue = game.gveh.queueLuaCommand
      game.gveh.queueLuaCommand = function(self, code)
        return queue(self, (code:gsub(", level = 100", "")))
      end
    end
    H.startOwn(game)
    local st = H.vown(game).debugState()
    T.eq(st.explore, nil, "no experiments")
    T.eq(st.level, 100)
    local rows = {}
    for _ = 1, 240 do
      H.step(game)
      local plan = H.vown(game).plan()
      rows[#rows + 1] = string.format("%.6f %.6f %s", game.car.y, FC.speed(game.car), plan and tostring(plan.v) or "-")
    end
    trace[i] = rows
  end
  T.eq(#trace[1], 240)
  for k = 1, 240 do
    if trace[1][k] ~= trace[2][k] then T.eq(trace[1][k], trace[2][k], "frame " .. k) break end
  end
end)

T.test("level 110: today's data mode (share 0.25, sight scales 0.8 / 0.6, the same draws)", function()
  local cases = {
    {draw = 0.1, knob = "side", flip = true, p = 0.125},
    {draw = 0.49, knob = "side", flip = true, p = 0.125},
    {draw = 0.6, knob = "k", k = 0.8, p = 0.0625},
    {draw = 0.74, knob = "k", k = 0.8, p = 0.0625},
    {draw = 0.75, knob = "k", k = 0.6, p = 0.0625},
    {draw = 0.99, knob = "k", k = 0.6, p = 0.0625},
  }
  for _, c in ipairs(cases) do
    local _, V, st, calls = unit(110, {0.1, c.draw})
    T.eq(st.explore.p, 0.25)
    V.pnState = {on = 0, open = {"side", "k"}}
    local pol = V.exploreDraw(true)
    T.eq(pol.knob, c.knob, "knob at " .. c.draw)
    T.eq(pol.k, c.k, "k at " .. c.draw)
    T.eq(pol.flip, c.flip)
    T.near(pol.p, c.p, 1e-12, "p at " .. c.draw)
    T.eq(calls(), 2, "two rng calls")
  end
  local _, _, st = unit(110, {})
  T.eq(st.level, 110)
  T.eq(st.explore.optK[1], 0.8)
  T.eq(st.explore.optK[2], 0.6)
end)

T.test("level above 110: the level's share and its sight scales; below 100 no experiments", function()
  local _, V, st = unit(130, {0.35, 0.9})
  T.eq(st.explore.p, 0.4)
  V.pnState = {on = 0, open = {"side", "k"}}
  local pol = V.exploreDraw(true)
  T.eq(pol.knob, "k")
  T.eq(pol.k, 0.5, "130 %: the lower scale")
  T.near(pol.p, 0.4 / 2 / 2, 1e-12)
  _, V, st = unit(150, {0.55, 0.6})
  T.eq(st.explore.p, 0.6)
  V.pnState = {on = 0, open = {"side", "k"}}
  pol = V.exploreDraw(true)
  T.eq(pol.k, 0.65, "150 %: the upper scale")
  for _, below in ipairs({30, 70, 100}) do
    local _, _, s = unit(below, {})
    T.eq(s.explore, nil, below .. " %: no experiments")
    T.eq(s.level, below)
  end
end)

T.test("level: the pass sight scale never lowers the hard minimum sight (boldFits)", function()
  local game = unit(100, {})
  local R = game.venv.require("fearless/reserve")
  local style = {sightTrust = true, trackRange = 400, boldSightSlack = 20, boldSightShare = 0.9}
  local need = 300
  for _, k in ipairs({0.85, 0.5, 0.3}) do
    local ok, nb = R.boldFits(need, 150, 40, style, false, k)
    T.ok(nb >= 150, string.format("k %.2f: the hard minimum 150 holds (nb %s)", k, tostring(nb)))
    if ok then T.ok(nb <= 400, "inside the range") end
  end
end)

-- A level change mid-run -------------------------------------------------------------------------

T.test("level change: the experiments are drawn again; an accepted pass keeps its level to its end", function()
  local game, V, st = unit(110, {0.1, 0.9})
  V.pnState = {on = 0, open = {"side", "k"}}
  st.traffic = st.traffic or {tracks = {}}
  st.traffic.tracks = {[9] = {gen = 1}}
  local first = V.passExplore(9)
  T.ok(type(first) == "table", "an experiment drawn at 110 %")
  st.passWant, st.passObs, st.passPlan = 9, {id = 9}, {id = 9}
  local main = H.main(game)
  main.setLevel(130)
  H.step(game)
  T.eq(st.level, 130, "the car's level")
  T.eq(st.explore.p, 0.4, "the new share")
  T.eq(st.explore.optK[2], 0.5, "the new scales")
  T.eq(st.explore.pass, nil, "the lead's draw is forgotten")
  T.eq(st.passObs, nil, "the candidate not yet accepted is dropped")
  T.eq(st.passPlan, nil)
  T.eq(st.passWant, nil)
  T.ok(#H.events(game, "level") >= 1, "GE logs the change as its own event")
  T.eq(H.events(game, "level")[1].rec.value, 130)
  -- an accepted pass (st.pass) keeps the level and the experiment it started with
  local plan = {id = 9, explore = first}
  st.pass = {id = 9, plan = plan, t0 = st.t}
  main.setLevel(150)
  H.step(game)
  T.eq(st.level, 130, "the level of the accepted pass is kept")
  T.eq(st.explore.p, 0.4, "its experiments are kept")
  T.eq(st.levelPend, 150, "the change waits for the pass's end")
  T.eq(plan.explore, first, "the plan keeps its experiment")
  main.setLevel(100)
  H.step(game)
  T.eq(st.levelPend, 100, "the latest change waits")
  st.pass = nil
  H.step(game)
  T.eq(st.level, 100, "applied once the pass is over")
  T.eq(st.levelPend, nil)
  T.eq(st.explore, nil, "no experiments at 100 %")
  main.setLevel(130)
  H.step(game)
  T.eq(st.explore.p, 0.4, "back above 100 %: experiments again")
end)

T.test("level change: the model's per-car arm, the open encounter, the near window and the open decision (q103 review)", function()
  local game, V, st = unit(110, {0.1, 0.9, 0.1, 0.9, 0.1, 0.9})
  V.pnState = {on = 0, format = 2, open = {"side", "k"}}
  st.traffic = {tracks = {[9] = {gen = 1}}}
  st.t = 5
  local sent = {}
  local c = {send = function(name, _, rec) sent[#sent + 1] = {name = name, rec = rec} end}
  V.passExplore(9)
  T.eq(V.pmArm({id = 9}), "draw", "an experiment drawn at 110 %")
  local old = st.pmLeads[9]
  T.eq(old.arm, "draw", "the car's arm is kept for its track")
  local did = V.passDecisionOpen("pass", 9, 1, c)
  local enc = st.enc
  enc.arm = "draw"
  st.nearWin = {id = 9, t = 1, last = 4}
  V.levelApply(c, 130)
  T.eq(st.level, 130)
  T.eq(st.pmLeads, nil, "the per-car arm is forgotten: the next decision draws under the new level")
  T.eq(st.nearWin, nil, "the near window's timer is reset")
  T.eq(st.enc, nil, "the open encounter ended")
  T.eq(enc.fin, "level", "with the reason 'level'")
  T.eq(st.passDecision, nil, "the open decision is closed")
  local out, encRow, applied
  for _, e in ipairs(sent) do
    if e.name == "dec_out" and e.rec.did == did then out = e.rec end
    if e.name == "enc" then encRow = e.rec end
    if e.name == "level_apply" then applied = e.rec end
  end
  T.ok(out, "the closed decision's outcome is sent")
  T.eq(out and out.level, 110, "its outcome carries the old level")
  T.eq(out and out.res, "gone")
  T.ok(encRow and encRow["end"] == "level", "the encounter summary is sent")
  T.ok(applied and applied.level == 130 and applied.from == 110)
  V.passExplore(9)
  T.eq(V.pmArm({id = 9}), "draw", "a new draw under the new level")
  T.ok(st.pmLeads[9] ~= old, "a new record of the car")
end)

-- The log ------------------------------------------------------------------------------------------

T.test("level log: the run start, the change event and the dec rows carry the level", function()
  local game = H.newGame()
  H.main(game).setLevel(120, true)
  H.startOwn(game)
  local startEv = H.events(game, "ai_start_sent")[1]
  T.eq(startEv.rec.level, 120, "the run start")
  H.step(game)
  H.main(game).setLevel(130)
  local ch = H.events(game, "level")[1]
  T.ok(ch and ch.rec.value == 130 and ch.rec.from == 120, "the change event: value and from")
  H.step(game)
  H.step(game)
  local ap = H.events(game, "level_apply")[1]
  T.ok(ap and ap.rec.level == 130 and ap.rec.from == 120, "the car logs when it applied the level")
  local pn = H.events(game, "passnet")[1]
  T.eq(pn and pn.rec.level, 120, "the run start's passnet event")
end)

local function straightRoad(game)
  for i, name in ipairs(game.names) do
    local node, nextName = game.mapNodes[name], game.names[i + 1]
    node.radius = 3.5
    if nextName then
      local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = name, outNode = nextName}
      node.links[nextName], game.mapNodes[nextName].links[name] = edge, edge
    end
  end
end

T.test("level log: the dec rows and their outcome carry the level the decision started with", function()
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = 20}, setup = straightRoad})
  H.main(game).setLevel(110, true)
  local line = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    line[i] = {p.x, p.y, p.z}
  end
  FT.install(game, {{id = 601, path = line, s0 = 80, speed = 12, offset = 1.75, len = 4.5, wid = 1.9}})
  H.startOwn(game)
  local rows = {}
  while game.t < 25 do
    H.step(game)
    rows = H.events(game, "dec")
    if #rows >= 2 then break end
  end
  T.ok(#rows >= 1, "decision rows logged")
  for _, e in ipairs(rows) do T.eq(e.rec.level, 110, "level on a dec row") end
end)
