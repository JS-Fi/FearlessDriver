-- q163: the level's boldness knobs, signed round 100 % (sight scale above 100 only; bold floor, near strip, model hold
-- both ways).
local T = require("testlib")
local H = require("ge_drive")
local FT = require("fake_traffic")

local function route(game)
  local pts = {}
  for i = 1, #game.names do
    local node = game.mapNodes[game.names[i]].pos
    pts[i] = {node.x, node.y, node.z}
  end
  return pts
end

-- A two-way road, the car at 20 m/s behind a car at 15 m/s 80 m ahead, at `level`. sight: the scan's result.
-- Returns the first pass start, the first sight hold and the vehicle.
local function drive(level, share)
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = 20}, setup = function(g)
    for i, name in ipairs(g.names) do
      local node, nextName = g.mapNodes[name], g.names[i + 1]
      node.radius = 3.5
      if nextName then
        local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = name, outNode = nextName}
        node.links[nextName], g.mapNodes[nextName].links[name] = edge, edge
      end
    end
  end})
  H.main(game).setLevel(level, true)
  FT.install(game, {{id = 601, path = route(game), s0 = 80, speed = 15, offset = 1.75, len = 4.5, wid = 1.9}})
  local queue = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", explore = {p = 0}, ')))
  end
  H.startOwn(game)
  local V = H.vown(game).debugVeh()
  V.STYLE.fearless.sightTrust = false
  H.vown(game).debugState().lvSty = nil -- (the level's style copy was made before this edit of the base one)
  -- (the sight is `share` x the need the check is asked, whenever the pass is asked: the start's moment varies)
  local ok = V.passSightOk
  V.passSightOk = function(_, need, needSpawn, o) return ok(share * need, need, needSpawn, o) end
  local r = {game = game, V = V}
  while game.t < 10 do
    H.step(game)
    for _, e in ipairs(H.events(game, "pass")) do
      if e.rec.phase == "start" then r.start = r.start or e.rec end
      if e.rec.phase == "skip" and e.rec.why == "sight" then r.hold = r.hold or e.rec end
    end
    if r.start then break end
  end
  return r
end

T.test("q163 scenario: a sight of 0.8 x the need starts the pass at 150 and holds it at 100", function()
  -- (the scaled need 0.75 x need + the start's 10 m margin is under 0.8 x need from a need of 200 m)
  local free, hi, lo = drive(100, 2), drive(150, 0.8), drive(100, 0.8)
  T.ok(free.start, "100 % starts with ample sight")
  T.ok(hi.start, "150 % starts on 0.8 x need")
  T.eq(lo.start, nil, "100 % does not")
  T.ok(lo.hold, "100 % holds on sight")
  T.eq(hi.start.sight_by, "seen", "150 %: by the scaled need")
end)

-- A started run whose level is set in the state (unit frames: no driving).
local function unitVeh(level)
  local game = H.newGame({})
  H.startOwn(game)
  local own = H.vown(game)
  local st, V = own.debugState(), own.debugVeh()
  st.level = level
  return V, st, game
end

T.test("q163 unit: the signed level factor is 0 at 100 and +-1 at 150 / 30", function()
  local V, st = unitVeh(100)
  for _, c in ipairs({{100, 0}, {150, 1}, {125, 0.5}, {200, 1}, {30, -1}, {65, -0.5}, {70, -30 / 70}}) do
    st.level = c[1]
    T.near(V.levelF(), c[2], 1e-9, "level " .. c[1])
  end
end)

T.test("q163 unit: passSightScale 0.75 at 150 without an experiment, nil at 100 and 70, an experiment's k wins", function()
  local V, st = unitVeh(150)
  T.near(V.passSightScale({}), 0.75, 1e-9, "150 %")
  T.near(V.passSightScale({}, true), 0.75, 1e-9, "150 %, a committed round")
  T.near(V.passSightScale({}, false) , 0.75, 1e-9, "150 %, a new pass")
  st.level = 125
  T.near(V.passSightScale({}), 0.875, 1e-9, "125 %")
  st.level = 150
  T.near(V.passSightScale({explore = {k = 0.4}}), 0.4, 1e-9, "an experiment's own k")
  T.near(V.passSightScale({pmK = 0.6}), 0.6, 1e-9, "the model's")
  T.near(V.passSightScale({explore = {}}), 0.75, 1e-9, "an experiment without k: the level's")
  st.level = 100
  T.eq(V.passSightScale({}), nil, "100 %")
  T.eq(V.passSightScale({}, true), nil, "100 %, committed")
  st.level = 70
  T.eq(V.passSightScale({}, true), nil, "70 %, committed: the calm side's sightX only, not doubled")
  T.eq(V.passSightScale({}), V.LV.of(70).sightX, "70 %, a new pass: sightX")
  T.eq(V.passPlainFirst({}), false, "70 %")
  st.level = 150
  T.eq(V.passPlainFirst({}), true, "150 %: the plain need first")
  T.eq(V.passPlainFirst({explore = {k = 0.4}}), false, "an experiment keeps its extra conditions")
end)

T.test("q163 unit: the bold floor's share and slack by level; 100 % is the base style itself", function()
  local V, st = unitVeh(100)
  local base = st.traffic.style
  T.ok(V.style() == base, "100 %: the very same table")
  local share, slack = base.boldSightShare, base.boldSightSlack
  T.ok(share and slack, "the style has both")
  local cases = {{150, 1}, {125, 0.5}, {30, -1}, {70, -30 / 70}}
  for _, c in ipairs(cases) do
    st.level = c[1]
    local s = V.style()
    T.near(s.boldSightShare, share * (1 - 0.3 * c[2]), 1e-9, "share at " .. c[1])
    T.near(s.boldSightSlack, slack + 60 * c[2], 1e-9, "slack at " .. c[1])
    T.eq(s.boldViewT, base.boldViewT, "view time unchanged at " .. c[1])
    T.eq(s.boldSightSlackStill, base.boldSightSlackStill, "still slack unchanged at " .. c[1])
    T.eq(s.followT, base.followT, "following time unchanged at " .. c[1])
    T.eq(s.headway, base.headway, "headway unchanged at " .. c[1])
    T.eq(s.passDividerT, base.passDividerT, "divider time unchanged at " .. c[1])
  end
  st.level = 150
  T.ok(V.style() == V.style(), "cached")
  T.near(V.RS.boldFloor(1000, V.style()), math.min(1000 - (slack + 60), 1000 * share * 0.7), 1e-9, "the floor at 150 %")
  T.near(V.RS.boldFloor(1000, base), math.min(1000 - slack, 1000 * share), 1e-9, "the floor at 100 %")
  st.level = 30
  T.near(V.style().boldSightShare, share * 1.3, 1e-9, "30 %: 1.3 x the share")
  T.near(V.style().boldSightSlack, slack - 60, 1e-9, "30 %: slack - 60")
end)

T.test("q163 unit: the near side's opts and the model's hold by level; 100 % is today's", function()
  local V, st = unitVeh(100)
  T.near(V.pmHoldS(), 6, 1e-9, "100 %")
  for _, c in ipairs({{150, 3}, {30, 9}, {125, 4.5}}) do
    st.level = c[1]
    T.near(V.pmHoldS(), c[2], 1e-9, "model hold at " .. c[1])
  end
  st.level = 100
  T.eq(V.passSightScale({}), nil)
end)

T.test("q163 unit: nearInputs asks the strip, side and surplus by level; 100 % leaves the planner's defaults", function()
  local V, st, game = unitVeh(100)
  local P = game.venv.require("fearless/path")
  local keys = {"win", "traffic", "rhd", "edgeMap", "level"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(function()
    local pts = {}
    for i = 0, 30 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 5} end
    local win = P.build(pts, {smoothIter = 0, smoothZIter = 0})
    for _, p in ipairs(win.pts) do p.dev, p.hw = 0, 5 end
    st.win, st.rhd, st.edgeMap = win, false, nil
    st.traffic = {tracks = {[601] = {id = 601, x = 0.1, y = 60, z = 0, vx = 0, vy = 8, speed = 8, cosPsi = 1, len = 4.5,
      wid = 1.9, t = st.t, class = "lead"}}}
    local plan = {ids = {601}, sRet = 90, path = win, cars = {{id = 601, s = 60, d = 1.85, v = 8, hl = 2.25, hw = 0.95}}}
    local pw = P.project(win, 0, 10, nil, 0)
    local D = V.SH.DEFAULT
    local function opts(level)
      st.level = level
      local _, _, _, o = V.nearInputs(plan, pw, 20)
      return o
    end
    local o = opts(100)
    T.eq(o.strip, nil, "100 %: no strip asked")
    T.eq(o.side, nil, "100 %: no side asked")
    T.eq(o.surplus, nil, "100 %: no surplus asked")
    for _, c in ipairs({{150, 1}, {125, 0.5}, {30, -1}, {70, -30 / 70}}) do
      o = opts(c[1])
      T.near(o.strip, D.strip - 0.3 * c[2], 1e-9, "strip at " .. c[1])
      T.near(o.side, D.side - 0.1 * c[2], 1e-9, "side at " .. c[1])
      T.near(o.surplus, D.surplus - 3 * c[2], 1e-9, "surplus at " .. c[1])
    end
    o = opts(150)
    T.near(o.strip, 2.5, 1e-9)
    T.near(o.side, 0.4, 1e-9)
    T.near(o.surplus, 7, 1e-9)
    o = opts(30)
    T.near(o.strip, 3.1, 1e-9)
    T.near(o.side, 0.6, 1e-9)
    T.near(o.surplus, 13, 1e-9)
    T.eq(V.SH.DRIFT, 0.4, "the drift limit is not the level's")
  end)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)
