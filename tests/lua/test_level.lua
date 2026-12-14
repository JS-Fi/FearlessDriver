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
  T.eq(LV.of(100).gripShare, 1.0, "100 %: unchanged by q162")
  T.eq(LV.of(70).gripShare, 0.72, "70 %: unchanged by q162")
  T.eq(LV.of(40).passes, false, "40 % never overtakes")
  T.near(LV.of(60).ceiling, 1.28, 0.02, "60 %: between 50 and 70")
  T.near(LV.of(80).gripShare, 0.81, 0.01, "80 %: between 70 and 90")
  T.near(LV.of(60).headway, 1.1, 0.01, "60 %: headway")
end)

T.test("level: above 100 % the experiments: share, sight scale range, the two scales and the bend's extra", function()
  local o = LV.of(110)
  T.deepEq(o.explore, {p = 0.5, kMin = 0.5, kMax = 0.85, optK = {0.8, 0.6}}, "110 %: the data mode's scales, share 0.5 (q162)")
  T.eq(o.learning, true, "the pass model learns above 100 %")
  T.eq(o.bendOver, 0.03, "110 %: +3 % (q162)")
  T.eq(o.gripShare, 1.03, "110 %: the permanent bend share (q162)")
  o = LV.of(130)
  T.deepEq(o.explore, {p = 0.7, kMin = 0.4, kMax = 0.78, optK = {0.73, 0.5}}, "130 %")
  T.eq(o.bendOver, 0.09)
  T.eq(o.gripShare, 1.09)
  o = LV.of(150)
  T.deepEq(o.explore, {p = 0.85, kMin = 0.3, kMax = 0.7, optK = {0.65, 0.4}}, "150 %")
  T.eq(o.bendOver, 0.15)
  T.eq(o.gripShare, 1.15, "150 %: the permanent bend share (q162)")
  o = LV.of(120)
  T.near(o.explore.p, 0.6, 0.006, "120 %: between 110 and 130")
  T.near(o.explore.kMin, 0.45, 1e-9)
  T.near(o.bendOver, 0.06, 1e-9)
  T.near(o.gripShare, 1.06, 1e-9, "120 %: between 110 and 130 (q162)")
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
  T.eq(LV.fromLegacy({cap = 0.125}), 30, "held at 30")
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

-- (q103 phase 3) the calm side's helpers: the road pace and the speed ceiling.
T.test("level: road pace is the higher of the limit and the traffic's 60 s median; 80 km/h when neither is known", function()
  T.eq(LV.median({}), nil)
  T.eq(LV.median({3, 1, 2}), 2)
  T.eq(LV.median({4, 1, 2, 3}), 2.5)
  local buf = {}
  T.near(LV.roadPace(buf, nil), 80 / 3.6, 1e-9, "nothing known: 80 km/h")
  T.near(LV.roadPace(buf, 25), 25, 1e-9, "the limit alone")
  for t = 0, 9 do LV.paceAdd(buf, t, 16.7) end
  T.near(LV.roadPace(buf, nil), 16.7, 1e-9, "the traffic's median alone")
  T.near(LV.roadPace(buf, 25), 25, 1e-9, "the higher: the limit")
  T.near(LV.roadPace(buf, 10), 16.7, 1e-9, "the higher: the traffic")
  -- samples older than 60 s drop out
  LV.paceAdd(buf, 100, 30)
  T.eq(#buf, 1, "the old samples are gone")
  T.near(LV.roadPace(buf, nil), 30, 1e-9)
  T.near(LV.ceilingSpeed(30, 16.7), 16.7, 1e-9, "30 %: pace x 1.0")
  T.near(LV.ceilingSpeed(70, 20), 28, 1e-9, "70 %: pace x 1.4")
  T.eq(LV.ceilingSpeed(100, 20), nil, "no ceiling from 100 %")
  T.eq(LV.ceilingSpeed(130, 20), nil)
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

T.test("level 110: the data mode's sight scales (share 0.5 since q162, sight scales 0.8 / 0.6, the same draws)", function()
  local cases = {
    {draw = 0.1, knob = "side", flip = true, p = 0.25},
    {draw = 0.49, knob = "side", flip = true, p = 0.25},
    {draw = 0.6, knob = "k", k = 0.8, p = 0.125},
    {draw = 0.74, knob = "k", k = 0.8, p = 0.125},
    {draw = 0.75, knob = "k", k = 0.6, p = 0.125},
    {draw = 0.99, knob = "k", k = 0.6, p = 0.125},
  }
  for _, c in ipairs(cases) do
    local _, V, st, calls = unit(110, {0.1, c.draw})
    T.eq(st.explore.p, 0.5)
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
  T.eq(st.explore.p, 0.7)
  V.pnState = {on = 0, open = {"side", "k"}}
  local pol = V.exploreDraw(true)
  T.eq(pol.knob, "k")
  T.eq(pol.k, 0.5, "130 %: the lower scale")
  T.near(pol.p, 0.7 / 2 / 2, 1e-12)
  _, V, st = unit(150, {0.55, 0.6})
  T.eq(st.explore.p, 0.85)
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
  T.eq(st.explore.p, 0.7, "the new share")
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
  T.eq(st.explore.p, 0.7, "its experiments are kept")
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
  T.eq(st.explore.p, 0.7, "back above 100 %: experiments again")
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

-- (q103 phase 3) The calm side on the car -------------------------------------------------------------------

local function north(y0, y1) return {{1.75, y0, 0}, {1.75, y1, 0}} end

-- A straight road; the car at v0 with a lead (speed vL, or a function of time) `ahead` m before it, or none. Runs `secs`
-- s at `level` (nil: the run's default, no setLevel). Returns the trace {v = speed, gap = bumper gap, plan = the plan's
-- speed} at each second, and the least gap.
local function calmRun(level, v0, vL, ahead, secs)
  local game = H.newGame({noPass = true, segments = {{len = 3000}}, car = {speed = v0}})
  if level then H.main(game).setLevel(level, true) end
  local F = vL and FT.install(game, {{id = 302, path = north(ahead + 2.25, 4000), speed = vL, len = 4.5, wid = 1.9}})
  H.startOwn(game)
  local r = {v = {}, gap = {}, plan = {}, minGap = math.huge, lim = {}}
  local t0 = game.t
  while game.t - t0 < secs do
    H.step(game)
    local box = F and FT.boxes(F)[302]
    local gap = box and (box.y - box.hl) - (game.car.y + 2.16) or nil
    if gap then r.minGap = math.min(r.minGap, gap) end
    local sec = math.floor(game.t - t0)
    r.v[sec], r.gap[sec] = FC.speed(game.car), gap
    local plan = H.vown(game).plan()
    r.plan[sec] = plan and plan.v
    local st = H.vown(game).debugState()
    r.lim[sec] = st and st.limName and st.limName.vmax
  end
  r.game = game
  return r
end

T.test("level 30: follows a 60 km/h lead at about its speed with a 1.8 s gap; 100 % closes to 0.5 s", function()
  local calm = calmRun(30, 25, 16.7, 110, 70)
  local v, gap = calm.v[69], calm.gap[69]
  T.ok(math.abs(v - 16.7) < 1.2, string.format("30 %%: the lead's speed (%.2f m/s)", v))
  T.ok(gap > 0.9 * 1.8 * 16.7, string.format("30 %%: a gap near 1.8 s (%.1f m = %.2f s)", gap, gap / v))
  T.ok(calm.minGap > 8, "no near contact while slowing to the lead")
  local bold = calmRun(100, 25, 16.7, 110, 70)
  T.ok(bold.gap[69] / bold.v[69] < 1.0, string.format("100 %%: the 0.5 s gap (%.2f s)", bold.gap[69] / bold.v[69]))
  T.ok(calm.gap[69] > bold.gap[69] + 10, "30 % keeps clearly more room than 100 %")
end)

T.test("level 30: alone on the road it holds the road pace (80 km/h with no traffic) as its ceiling; 100 % does not", function()
  local calm = calmRun(30, 15, nil, nil, 60)
  local top = 0
  for s = 20, 59 do top = math.max(top, calm.v[s]) end
  T.ok(top < 80 / 3.6 + 1.0, string.format("30 %%: no faster than 80 km/h (%.2f m/s)", top))
  T.ok(top > 80 / 3.6 - 3.0, string.format("30 %%: but up to it (%.2f m/s)", top))
  local st = H.vown(calm.game).debugState()
  T.eq(st.level, 30)
  T.eq(calm.lim[59], "level", "the plan's top is named after the level's ceiling")
  local bold = calmRun(100, 15, nil, nil, 60)
  T.ok(bold.lim[59] ~= "level", "100 %: never the level's ceiling")
  local top100 = 0
  for s = 20, 59 do top100 = math.max(top100, bold.v[s]) end
  T.ok(top100 > top + 2, string.format("100 %%: not held by a ceiling (%.2f vs %.2f m/s)", top100, top))
end)

T.test("level 100: the drive behind a lead is exactly the default path (level absent from the run start)", function()
  local trace = {}
  for i, strip in ipairs({false, true}) do
    local game = H.newGame({noPass = true, segments = {{len = 3000}}, car = {speed = 22}})
    if strip then
      local queue = game.gveh.queueLuaCommand
      game.gveh.queueLuaCommand = function(self, code)
        return queue(self, (code:gsub(", level = 100", "")))
      end
    end
    FT.install(game, {{id = 302, path = north(80, 4000), speed = 15, len = 4.5, wid = 1.9}})
    H.startOwn(game)
    local rows = {}
    for _ = 1, 600 do
      H.step(game)
      local plan = H.vown(game).plan()
      rows[#rows + 1] = string.format("%.6f %.6f %s", game.car.y, FC.speed(game.car), plan and tostring(plan.v) or "-")
    end
    trace[i] = rows
  end
  for k = 1, 600 do
    if trace[1][k] ~= trace[2][k] then T.eq(trace[1][k], trace[2][k], "frame " .. k) break end
  end
end)

T.test("level 30: the lead's hard stop is met as at 100 % (the stopping capability and the guard are the level's own)", function()
  local res = {}
  for _, L in ipairs({30, 100}) do
    local game = H.newGame({noPass = true, segments = {{len = 3000}}, car = {speed = 20}})
    H.main(game).setLevel(L, true)
    local stopAt = 40
    local F = FT.install(game, {{id = 302, path = north(60 + 2.25, 4000), len = 4.5, wid = 1.9,
      speed = function(t) return t < stopAt and 20 or math.max(0, 20 - 9 * (t - stopAt)) end}})
    H.startOwn(game)
    local t0, hit, stopCap = game.t, false, nil
    while game.t - t0 < 60 do
      H.step(game)
      if #FT.touching(F, {x = game.car.x - math.cos(game.car.th) * 0.14, y = game.car.y - math.sin(game.car.th) * 0.14,
        yaw = game.car.th, hl = 2.3, hw = 0.925}) > 0 then hit = true end
      local st = H.vown(game).debugState()
      if st and st.lim and st.lim.stop then stopCap = st.lim.stop end
    end
    res[L] = {hit = hit, stop = stopCap}
  end
  T.eq(res[30].hit, false, "30 %: no contact when the lead brakes hard")
  T.eq(res[100].hit, false)
  T.ok(res[30].stop ~= nil, "the stopping capability is there")
  T.near(res[30].stop, res[100].stop, 1e-9, "the braking numbers are the level's own: 30 % equals 100 %")
end)

-- (q103 phase 3 review) The calm side's three seams ------------------------------------------------------------

T.test("level 30: the grip share scales the bend speed only; the friction ellipse (the braking in a bend) keeps the real limit", function()
  local lat, ell = {}, {}
  for _, L in ipairs({30, 100}) do
    local game = H.newGame({noPass = true, segments = {{len = 100}, {r = 60, deg = 60}, {len = 300}}, car = {speed = 15}})
    H.main(game).setLevel(L, true)
    local SP = game.venv.package.loaded["fearless/speed"]
    local orig, got = SP.profile, nil
    SP.profile = function(path, opts) got = opts return orig(path, opts) end
    H.startOwn(game)
    for _ = 1, 30 do H.step(game) end
    SP.profile = orig
    T.ok(got and got.aLat, "a profile was built at " .. L)
    lat[L], ell[L] = got.aLat, got.aLatEllipse or got.aLat
  end
  for _, v in ipairs({8, 15, 25}) do
    T.near(ell[30](v), ell[100](v), 1e-9, "the ellipse's limit at " .. v .. " m/s: 30 % equals 100 %")
    T.near(lat[30](v), 0.40 * lat[100](v), 1e-9, "the bend speed's limit at " .. v .. " m/s: the 30 % grip share")
  end
end)

T.test("level 30: leadStop's stop point is the 100 % one; the comfort headway is the calm side's only", function()
  local at = {}
  for _, L in ipairs({30, 100}) do
    local game = H.newGame({noPass = true, segments = {{len = 3000}}, car = {speed = 20}})
    H.main(game).setLevel(L, true)
    FT.install(game, {{id = 302, path = north(120 + 2.25, 4000), speed = 20, len = 4.5, wid = 1.9}})
    H.startOwn(game)
    for _ = 1, 40 do H.step(game) end
    local st = H.vown(game).debugState()
    T.ok(st.leadStopS, "a stop point at " .. L)
    at[L] = st.leadStopS
  end
  T.near(at[30], at[100], 2.0, string.format("the stop point (path s): 30 %% %.1f m, 100 %% %.1f m (a 12 m shift before the fix)", at[30], at[100]))
  -- the calm headway reaches the comfort style, not the stop's time gap
  local game = H.newGame({noPass = true, segments = {{len = 300}}})
  H.main(game).setLevel(30, true)
  H.startOwn(game)
  for _ = 1, 10 do H.step(game) end
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  T.near(V.followT(V.style()), 1.8, 1e-9, "the comfort time gap at 30 %")
  T.ok(V.followT(V.style(), true) < 1.8, "the stop point's time gap is the style's own: " .. tostring(V.followT(V.style(), true)))
  -- an active evasion or a profiling move is no calm drive: the calm numbers are the 100 % ones
  T.ok(V.calmLv(), "an ordinary drive: calm")
  local ev, man = st.ev, st.man
  st.ev = {rec = {}}
  T.eq(V.calmLv(), nil, "an active evasion: no calm headway")
  T.near(V.followT(V.style()), V.followT(V.style(), true), 1e-9, "an evasion keeps the style's time gap")
  st.ev, st.man = ev, true
  T.eq(V.calmLv(), nil, "a profiling move: not calm")
  st.man = man
  T.eq(V.calmLv({race = true}), nil, "a pass profile: not calm")
end)

T.test("level 30: the road pace expires without a new sample; a ceiling change marks the plan dirty", function()
  local buf = {}
  for t = 0, 9 do LV.paceAdd(buf, t, 8) end
  T.near(LV.roadPace(buf, nil, 30), 8, 1e-9, "inside the window")
  T.near(LV.roadPace(buf, nil, 80), 80 / 3.6, 1e-9, "older than 60 s: an empty road is 80 km/h")
  local game = H.newGame({noPass = true, segments = {{len = 300}}})
  H.main(game).setLevel(30, true)
  H.startOwn(game)
  for _ = 1, 10 do H.step(game) end
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  -- a slow car's old pace, the ceiling built from it
  st.paceBuf = {{t = st.t - 59, v = 8}}
  T.near(V.roadPace(), 8, 1e-9, "the old pace holds inside its window")
  st.paceCeil, st.paceT, st.profDirty = 8, st.t - 2, false
  V.paceStep()
  T.eq(st.profDirty, false, "no change: not dirty")
  st.t = st.t + 3 -- the sample is 62 s old now, nothing new on the road
  st.paceT = st.t - 2
  V.paceStep()
  T.near(V.roadPace(), 80 / 3.6, 1e-9, "expired: the empty road's pace")
  T.eq(st.profDirty, true, "the ceiling moved by more than the threshold: the plan is rebuilt")
  -- a small move does not
  st.profDirty, st.paceT = false, st.t - 2
  st.paceCeil = V.LV.ceilingSpeed(30, V.roadPace()) - 0.3
  V.paceStep()
  T.eq(st.profDirty, false, "a 0.3 m/s move: not dirty")
end)

-- (q103 phase B) The calm side's passes -------------------------------------------------------------------

-- A 1500 m straight with a lane each way (as test_vown_pass), the own car at v0, a car at vL in the own lane `ahead` m
-- before it. `strip` drops the level from the run start (the pre-level run). Returns the game and a stepper's result.
local function passGame(level, v0, vL, ahead, strip)
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = v0}, setup = function(g)
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
      g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
    end
  end})
  if level then H.main(game).setLevel(level, true) end
  local line = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    line[#line + 1] = {p.x, p.y, p.z}
  end
  local F = FT.install(game, {{id = 601, path = line, s0 = ahead, speed = vL, offset = 1.75, len = 4.5, wid = 1.9}})
  if strip then
    local queue = game.gveh.queueLuaCommand
    game.gveh.queueLuaCommand = function(self, code) return queue(self, (code:gsub(", level = 100", ""))) end
  end
  H.startOwn(game)
  return game, F
end

-- Runs the scene `secs` s (until 2 s after the pass is done). Returns the pass's start / done records, the abort count
-- and the least gap to the lead.
local function passRun(level, v0, vL, ahead, secs, strip)
  local game, F = passGame(level, v0, vL, ahead, strip)
  local ev0 = #game.events + 1
  local r = {game = game, ev0 = ev0, aborts = 0, minGap = math.huge}
  local t1, doneT, started = game.t + secs, nil, false
  while game.t < t1 do
    H.step(game)
    local st = H.vown(game).debugState()
    local box = FT.boxes(F)[601]
    if st and st.pass then started = true end
    if box and not started then r.minGap = math.min(r.minGap, (box.y - box.hl) - (game.car.y + 2.16)) end
    if st and st.pass and st.pass.done and not doneT then doneT = game.t end
    if doneT and game.t > doneT + 2 then break end
  end
  for _, e in ipairs(H.events(game, "pass", ev0)) do
    if e.rec.phase == "start" and not r.start then r.start = e.rec end
    if e.rec.phase == "done" and not r.done then r.done = e.rec end
    if e.rec.phase == "abort" then r.aborts = r.aborts + 1 end
  end
  r.speed = FC.speed(game.car)
  return r
end

T.test("level pass sight: the extra sight scales a NEW pass's need only; none at 100 %, none for the re-checks", function()
  local game = H.newGame({noPass = true, segments = {{len = 300}}})
  H.main(game).setLevel(70, true)
  H.startOwn(game)
  for _ = 1, 5 do H.step(game) end
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  local plan = {id = 1, pmK = 0.6, explore = {k = 0.7}}
  T.near(V.passSightScale(plan), 1.3, 1e-9, "70 %: a new pass is asked 1.3 x the need, the model's release is off")
  T.eq(V.passSightScale(plan, true), 0.6, "the re-checks of an accepted pass take no level (the plan's own scale)")
  T.eq(V.passSightScale({id = 1}, true), nil, "no scale of the level on a committed plan")
  st.level = 50
  T.near(V.passSightScale(plan), 1.6, 1e-9, "50 %")
  st.level = 100
  T.eq(V.passSightScale({id = 1}), nil, "100 %: no scale")
  T.eq(V.passSightScale(plan), 0.6, "100 %: the model's release as before")
  -- the same sight: a pass the plain need lets start is held by the extra sight (needFits and the sight itself)
  local need, sight = 100, 120
  T.eq(V.passSightOk(sight, need, need, {sightScale = V.LV.of(70).sightX}), nil, "70 %: 120 m < 1.3 x 100 m")
  T.eq(V.passSightOk(sight, need, need, {sightScale = V.LV.of(90).sightX}), "seen", "90 %: 120 m >= 1.1 x 100 m")
  T.eq(V.passSightOk(sight, need, need, {}), "seen", "100 %: 120 m >= 100 m")
  T.eq(V.passSightOk(sight, need, need, {sightScale = 1.3, plainFirst = true}), nil,
    "an enlarged scale is never released by the plain check (plainFirst only shortens)")
  T.eq(V.passSightOk(sight, need, need, {sightScale = 0.6, plainFirst = true}), "seen", "a model release still is")
end)

T.test("level pass: 100 % takes the same pass as a run without a level; 50 to 90 % still pass a free road", function()
  local a = passRun(100, 20, 12, 80, 60, true)
  local b = passRun(100, 20, 12, 80, 60, false)
  T.ok(a.start and a.done, "a pass without a level")
  T.ok(b.start and b.done, "a pass at 100 %")
  for _, k in ipairs({"dPass", "tPass", "marginA", "sight_by", "sight", "need", "needSpawn", "s", "sRet", "age"}) do
    T.eq(b.start[k], a.start[k], "the start's " .. k)
  end
  T.eq(b.done.t, a.done.t, "the pass takes the same time")
  T.eq(b.aborts, 0)
  for _, L in ipairs({50, 70, 90}) do
    local r = passRun(L, 20, 12, 80, 90)
    T.ok(r.start and r.done, L .. " %: the free road is passed")
    T.eq(r.aborts, 0, L .. " %: no abort")
    T.ok(r.minGap > 0, L .. " %: no contact")
  end
end)

T.test("level 30 and 40: a moving 60 km/h car is followed, never passed, and no pass is planned", function()
  for _, L in ipairs({30, 40}) do
    local r = passRun(L, 20, 16.7, 100, 70)
    T.eq(r.start, nil, L .. " %: no pass started")
    T.eq(#H.events(r.game, "pass", r.ev0), 0, L .. " %: not even a pass decision logged")
    T.ok(r.minGap > 5, string.format("%d %%: follows at a distance (%.1f m)", L, r.minGap))
    T.ok(math.abs(r.speed - 16.7) < 2, string.format("%d %%: at the lead's speed (%.2f m/s)", L, r.speed))
  end
  local bold = passRun(100, 20, 16.7, 100, 70)
  T.ok(bold.start, "100 %: the same scene is passed")
end)

T.test("level change during an accepted pass: the pass keeps its scale and its level to its end", function()
  local game = passGame(70, 20, 12, 80)
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  local t1 = game.t + 60
  while game.t < t1 and not (st.pass and not st.pass.done) do H.step(game) end
  T.ok(st.pass and not st.pass.done, "a pass is under way at 70 %")
  local plan = st.pass.plan
  local scale = V.passSightScale(plan)
  T.near(scale, 1.3, 1e-9, "its start was judged at the 70 % scale")
  H.main(game).setLevel(100)
  H.step(game)
  T.eq(st.level, 70, "the level is kept")
  T.eq(st.levelPend, 100, "the change waits")
  T.eq(V.passSightScale(plan), scale, "the scale is the pass's")
  T.eq(V.passSightScale(plan, true), nil, "its re-checks keep the plain need")
  local t2 = game.t + 40
  while game.t < t2 and st.level ~= 100 do H.step(game) end
  T.eq(st.level, 100, "applied once the pass is over")
  T.eq(st.levelPend, nil)
  local aborts = 0
  for _, e in ipairs(H.events(game, "pass")) do if e.rec.phase == "abort" then aborts = aborts + 1 end end
  T.eq(aborts, 0, "the pass was not aborted by the change")
end)

-- (q103 phase B review) A standing car with a moving car 18 m ahead of it: the group of a pass never holds the moving
-- one at 30 / 40 %.
T.test("level 30 and 40: the group of a pass holds standing cars only (plan filter)", function()
  local game = H.newGame({noPass = true, segments = {{len = 300}}})
  H.main(game).setLevel(30, true)
  H.startOwn(game)
  for _ = 1, 5 do H.step(game) end
  local V = H.vown(game).debugVeh()
  local tracks = {[1] = {class = "stopped"}, [2] = {class = "lead"}, [3] = {class = "parked"}}
  local still1 = {cars = {{id = 1, v = 0}}}
  local mixed = {cars = {{id = 1, v = 0}, {id = 2, v = 10}}}
  T.eq(V.passStillOnly(still1, tracks), still1, "a standing car alone is kept")
  T.eq(V.passStillOnly({cars = {{id = 1, v = 0}, {id = 3, v = 0.1}}}, tracks) ~= nil, true, "a standing queue is kept")
  T.eq(V.passStillOnly(mixed, tracks), nil, "a moving car in the group: no plan")
  local alt = {cars = {{id = 1, v = 0}}, gap = true}
  mixed.alts = {{cars = {{id = 1, v = 0}, {id = 2, v = 10}}}, alt}
  T.eq(V.passStillOnly(mixed, tracks), alt, "the fallback over the standing car alone is taken")
  T.eq(V.passNoMoving(), true, "30 %: no moving car is passed")
  H.vown(game).debugState().level = 50
  T.eq(V.passNoMoving(), false, "50 %: passes")
  H.vown(game).debugState().level = 100
  T.eq(V.passNoMoving(), false, "100 %")
end)

T.test("level 30: a standing car and a moving car 18 m ahead of it: the moving one is not passed; 100 % passes", function()
  local function scene(level)
    local game = H.newGame({segments = {{len = 1500}}, car = {speed = 20}, setup = function(g)
      for i = 1, #g.names - 1 do
        local a, b = g.names[i], g.names[i + 1]
        local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
        g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
      end
    end})
    H.main(game).setLevel(level, true)
    local line = {}
    for i = 1, #game.names do
      local p = game.mapNodes[game.names[i]].pos
      line[#line + 1] = {p.x, p.y, p.z}
    end
    local F = FT.install(game, {
      {id = 601, path = line, s0 = 120, speed = 0, offset = 1.75, len = 4.5, wid = 1.9},
      {id = 602, path = line, s0 = 142, speed = 10, offset = 1.75, len = 4.5, wid = 1.9}})
    H.startOwn(game)
    local ev0, maxIds, ahead, t1 = #game.events + 1, 0, false, game.t + 40
    while game.t < t1 do
      H.step(game)
      local box = FT.boxes(F)[602]
      if box and game.car.y > box.y then ahead = true end
    end
    for _, e in ipairs(H.events(game, "pass", ev0)) do
      if e.rec.phase == "start" then maxIds = math.max(maxIds, e.rec.ids or 0) end
    end
    return maxIds, ahead
  end
  for _, L in ipairs({30, 40}) do
    local ids, ahead = scene(L)
    T.ok(ids <= 1, string.format("%d %%: a pass takes the standing car only (%d cars)", L, ids))
    T.eq(ahead, false, L .. " %: the moving car stays ahead")
  end
  local ids100, ahead100 = scene(100)
  T.ok(ids100 >= 1 or ahead100, "100 %: the same scene is passed")
end)

-- A one-way road of two lanes (as test_vown_lane's): a car at vL `ahead` m before the own car (20 m/s) in its lane.
local function laneScene(level, ahead, vL)
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = 20}, setup = function(g)
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local edge = {drivability = 1, oneWay = true, lanes = "++", inNode = a, outNode = b}
      g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
    end
  end})
  H.main(game).setLevel(level, true)
  local line = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    line[#line + 1] = {p.x, p.y, p.z}
  end
  local F = FT.install(game, {{id = 611, path = line, s0 = ahead, speed = vL, offset = -1.75, len = 4.5, wid = 1.9}})
  H.startOwn(game)
  local ev0, minGap, t1 = #game.events + 1, math.huge, game.t + 30
  while game.t < t1 do
    H.step(game)
    local box = FT.boxes(F)[611]
    if box and box.y > game.car.y then minGap = math.min(minGap, (box.y - box.hl) - (game.car.y + 2.16)) end
  end
  local goes, passed = 0, FT.boxes(F)[611].y < game.car.y
  for _, e in ipairs(H.events(game, "lane", ev0)) do
    if e.rec.phase == "go" or e.rec.phase == "back" then goes = goes + 1 end
  end
  return goes, passed, minGap
end

T.test("level 30 and 40: no lane change past a moving car on a one-way road of two lanes; 100 % changes", function()
  for _, L in ipairs({30, 40}) do
    local goes, passed, gap = laneScene(L, 70, 5)
    T.eq(goes, 0, L .. " %: no lane change")
    T.eq(passed, false, L .. " %: the car is not passed")
    T.ok(gap > 3, string.format("%d %%: follows at a distance (%.1f m)", L, gap))
  end
  local goes100, passed100 = laneScene(100, 70, 5)
  T.ok(goes100 >= 1 and passed100, "100 %: a lane change past it (reference)")
end)

T.test("level 30: a standing car in the own lane of a one-way road is still gone round by a lane change", function()
  local goes, passed = laneScene(30, 150, 0)
  T.ok(goes >= 1 and passed, "30 %: the standing car is gone round")
end)

T.test("level 70: the side choice's clear oncoming lane asks the level's scaled need (nearClear)", function()
  local game = H.newGame({noPass = true, segments = {{len = 300}}})
  H.main(game).setLevel(70, true)
  H.startOwn(game)
  for _ = 1, 5 do H.step(game) end
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  local plan = {mode = "oncoming", need = 100}
  st.sightDist = 110
  T.eq(V.nearClear(plan), false, "70 %: 110 m is under 1.3 x 100 m: the near side is evaluated")
  st.sightDist = 135
  T.eq(V.nearClear(plan), true, "70 %: 135 m clears the scaled need")
  st.level = 90
  st.sightDist = 105
  T.eq(V.nearClear(plan), false, "90 %: 105 m < 1.1 x 100 m")
  st.level = 100
  T.eq(V.nearClear(plan), true, "100 %: the plain need, as before")
  st.level = 30
  T.eq(V.nearClear(plan), true, "30 %: no scale")
end)

-- (q165) the lane-change lateral acceleration's share
T.test("level: laneShare is 0.70 / 0.85 / 1.00 / 1.15 at 30 / 70 / 100 / 150 %, linear between", function()
  T.near(LV.of(30).laneShare, 0.70, 1e-9, "30 %")
  T.near(LV.of(70).laneShare, 0.85, 1e-9, "70 %")
  T.near(LV.of(100).laneShare, 1.00, 1e-9, "100 %")
  T.near(LV.of(150).laneShare, 1.15, 1e-9, "150 %")
  T.near(LV.of(50).laneShare, 0.775, 0.006, "50 % (rounded to 0.01)")
  T.near(LV.of(125).laneShare, 1.09, 1e-9, "125 -> rounded step 130: 1.09")
  T.near(LV.of("bad").laneShare, 1.00, 1e-9, "a bad value is the default")
end)
