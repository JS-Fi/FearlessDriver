-- fearless/lanes and fearless/style (docs/v0.4-traffic-plan.md 3.8, 10.8,
-- 3.1), the lane counts through fearless/window, and GE's window end to
-- end: map edges' lanes -> the car's window points (lf, lb) and the driving
-- side; an older command without lanes still drives.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")

local env = E.newEnv({})
local LN = env.require("fearless/lanes")
local STY = env.require("fearless/style")
local WIN = env.require("fearless/window")

local H = require("ge_drive")
local main, vown, geState, newGame, step, stepUntil, sentCmds, startOwn =
  H.main, H.vown, H.geState, H.newGame, H.step, H.stepUntil, H.sentCmds, H.startOwn

local function near(a, b, tol, msg)
  T.ok(math.abs(a - b) <= tol, string.format("%s: %.4f vs %.4f", msg, a, b))
end

T.test("lanes: \"-+\" the same both ways, one lane each", function()
  T.eq(LN.forTravel("-+", "a", "a"), "-+", "from inNode")
  T.eq(LN.forTravel("-+", "a", "b"), "-+", "from outNode: reversed and swapped")
  local lf, lb, mixed = LN.count("-+")
  T.eq(lf, 1, "lf") T.eq(lb, 1, "lb") T.eq(mixed, false, "standard")
end)

T.test("lanes: asymmetric 2+1 \"-++\": in -> out lf 2 lb 1, reversed lf 1 lb 2", function()
  local lf, lb = LN.count(LN.forTravel("-++", "a", "a"))
  T.eq(lf, 2, "in -> out lf") T.eq(lb, 1, "in -> out lb")
  T.eq(LN.forTravel("-++", "a", "b"), "--+", "out -> in string")
  lf, lb = LN.count(LN.forTravel("-++", "a", "b"))
  T.eq(lf, 1, "out -> in lf") T.eq(lb, 2, "out -> in lb")
  local _, _, mixed = LN.count("+-+")
  T.eq(mixed, true, "\"+-+\" is not two blocks: counts only")
  T.eq(LN.forTravel(nil, "a", "b"), nil, "no lanes string")
  lf, lb = LN.count("0-+0")
  T.eq(lf + lb, 2, "\"0\" counts for neither")
end)

T.test("lanes: divider -hw + lb * 2hw/(lf+lb), rhd mirrors, one way none", function()
  near(LN.divider(1, 1, 3.5, false), 0, 1e-9, "-+ centre")
  near(LN.divider(2, 1, 5.25, false), -1.75, 1e-9, "2+1 right-hand traffic: oncoming lane on the left")
  near(LN.divider(2, 1, 5.25, true), 1.75, 1e-9, "2+1 left-hand traffic: mirrored")
  near(LN.divider(1, 2, 5.25, false), 1.75, 1e-9, "1+2: two oncoming lanes")
  T.eq(LN.divider(2, 0, 3.5, false), nil, "one way")
  T.eq(LN.divider(1, 1, nil, false), nil, "no width")
end)

T.test("lanes: from the node radii as the game (one way and two way)", function()
  T.eq(LN.fromRadius(3.5, 3.5, false, false), "-+", "r 3.5: 2 lanes, one each way")
  T.eq(LN.fromRadius(3.5, 3.5, false, true), "+-", "left-hand traffic")
  T.eq(LN.fromRadius(3.5, 4, true, false), "++", "one way: all lanes along")
  T.eq(LN.fromRadius(7, 8, false, false), "--++", "r 7: 4 lanes")
  T.eq(LN.fromRadius(1, nil, false, false), "-+", "narrow: still one each way")
  T.eq(LN.fromRadius(1, 1, true, false), "+", "narrow one way")
end)

T.test("style: the fearless table, unknown names give it, every value a number but the sight trust switch", function()
  local f = STY.get("fearless")
  T.ok(f == STY.fearless, "fearless")
  T.ok(STY.get("nope") == f and STY.get(nil) == f and STY.get("get") == f, "unknown -> fearless")
  -- (passGain 1: 0.4.6 G, the customer's decision 29.11.)
  local want = {minGap = 4, headway = 0.5, leadDecelMax = 10, obsDelay = 0.1, passGain = 1, passGap = 5,
    passMargin = 30, vAssume = 25, sightRays = 8, sideGap = 0.5, crossPad = 1, crossGap = 0.8, laneSightT = 6,
    laneSightMin = 120, laneSightMax = 400, laneHold = 3, narrowMeet = 12, trackRange = 600, parkRange = 400,
    passReach = 600} -- (600: pass-047 round 2, the plan's reach)
  for k, v in pairs(want) do T.eq(f[k], v, k) end
  -- (sightTrust: the one switch, 0.4.3 5f "Kyllä, luota")
  T.eq(f.sightTrust, true, "sightTrust on")
  for k, v in pairs(f) do
    if k ~= "sightTrust" then T.eq(type(v), "number", k .. " is a number") end
  end
end)

T.test("window: cut carries lf, lb; Earth's tail the previous, the car's place the first", function()
  local route = {{x = 0, y = 0, z = 0, hw = 3.5}}
  for i = 1, 40 do
    local p = {x = 0, y = i * 5, z = 0, hw = 3.5}
    if i <= 20 then p.lf, p.lb = 2, 1 elseif i <= 30 then p.lf, p.lb = 1, 1 end
    route[#route + 1] = p
  end
  local w = WIN.cut(route, 150)
  T.eq(w.pts[1].lf, 2, "the back point takes the first known")
  T.eq(w.pts[2].lf, 2, "the car's place (no node) takes the first known")
  for _, p in ipairs(w.pts) do
    if p.y > 1 and p.y <= 100 then T.eq(p.lf * 10 + p.lb, 21, "2+1 at y " .. p.y) end
    if p.y > 100 and p.y <= 150 then T.eq(p.lf * 10 + p.lb, 11, "1+1 at y " .. p.y) end
  end
  local last = w.pts[#w.pts]
  T.eq(last.lf, 1, "the cut point: the segment's start")
  local w2 = WIN.cut(route, 190)
  T.eq(w2.pts[#w2.pts].lf * 10 + w2.pts[#w2.pts].lb, 11, "points without lanes carry the previous")
  local plain = WIN.cut({{x = 0, y = 0}, {x = 0, y = 400}}, 300)
  T.eq(plain.pts[2].lf, nil, "no lanes anywhere: none")
  T.eq(WIN.packLanes(plain.pts), nil, "nothing to pack")
end)

T.test("window: packLanes runs round trip, unknown -1, older commands without lanes", function()
  local pts = {}
  for i = 1, 10 do pts[i] = {x = 0, y = i} end
  for i = 1, 4 do pts[i].lf, pts[i].lb = 2, 1 end
  for i = 7, 10 do pts[i].lf, pts[i].lb = 1, 1 end
  local runs = WIN.packLanes(pts)
  T.deepEq(runs, {4, 2, 1, 2, -1, -1, 4, 1, 1}, "runs")
  local flat = {}
  for i = 1, 10 do flat[#flat + 1], flat[#flat + 2], flat[#flat + 3], flat[#flat + 4] = 0, i, 0, 3.5 end
  local back = WIN.unpackLanes(WIN.unpack(flat), runs)
  for i = 1, 10 do
    T.eq(back[i].lf, pts[i].lf, "lf " .. i)
    T.eq(back[i].lb, pts[i].lb, "lb " .. i)
  end
  local old = WIN.unpackLanes(WIN.unpack(flat), nil)
  T.eq(old[1].lf, nil, "no lanes: none")
  T.noThrow(function() WIN.unpackLanes(WIN.unpack(flat), {50, 1, 1}) end, "a run longer than the points")
end)

-- GE end to end -----------------------------------------------------------------------

-- Links the track's nodes: the first half's edges along the route ("-++",
-- inNode first), the second half's reversed (inNode = the farther node).
local function linkTrack(g, rhd)
  local names = {}
  for i = 1, 200 do
    local n = "t" .. i
    if not g.mapNodes[n] then break end
    names[i] = n
  end
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local forward = g.mapNodes[a].pos.y < 300
    local edge = {drivability = 1, oneWay = false, lanes = "-++", inNode = forward and a or b,
      outNode = forward and b or a}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
  if rhd then g.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
end

local function checkPoints(pts, what)
  local n21, n12 = 0, 0
  for _, p in ipairs(pts) do
    if p.y > 5 and p.y < 295 then
      T.eq(p.lf * 10 + p.lb, 21, what .. ": 2+1 along the inNode -> outNode edges at y " .. p.y)
      n21 = n21 + 1
    elseif p.y > 305 and p.y < 590 then
      T.eq(p.lf * 10 + p.lb, 12, what .. ": 1+2 on the reversed edges at y " .. p.y)
      n12 = n12 + 1
    end
  end
  return n21, n12
end

T.test("GE window: map edges' lanes reach the car's points with the driving side", function()
  local game = newGame({setup = function(g) linkTrack(g, true) end})
  local from = #game.sent + 1
  startOwn(game)
  local start = sentCmds(game, "start", from)[1]
  T.ok(start and start.code:find("rhd = true", 1, true), "the start command says left-hand traffic")
  local VT = rawget(game.venv, "fearless_vtraffic")
  local centre, rhd = VT.debugCentre()
  T.eq(rhd, true, "the car's run knows the driving side")
  local a21, a12 = checkPoints(centre, "start window")
  T.ok(a21 > 10, "start window: the 2+1 half seen " .. a21)
  -- later windows until one reaches the reversed half (y > 305)
  local seen12, cmd = 0, nil
  for _ = 1, 40 do
    local n0 = #sentCmds(game, "setPath")
    if not stepUntil(game, function(g) return #sentCmds(g, "setPath") > n0 end, 200) then break end
    step(game)
    step(game)
    cmd = sentCmds(game, "setPath")[#sentCmds(game, "setPath")].code
    local _, b12 = checkPoints(VT.debugCentre(), "setPath window")
    seen12 = math.max(seen12, b12)
    if seen12 > 10 then break end
  end
  -- (the driving side, then the junction list: 0.4.0 10.5)
  T.ok(cmd and (cmd:find(", true, nil%) end$") or cmd:find(", true, %b{}%) end$")),
    "setPath ends with the driving side and the junctions: " .. tostring(cmd and cmd:sub(-40)))
  T.ok(seen12 > 10, "a setPath window carries the reversed 1+2 half: " .. seen12)
  T.eq(geState(game), "driving", "the run drives")
end)

T.test("GE window: no lane data and right-hand traffic by default; an older setPath without lanes drives", function()
  local game = newGame()
  local from = #game.sent + 1
  local id = startOwn(game)
  local start = sentCmds(game, "start", from)[1]
  T.ok(start.code:find("lanes = nil, rhd = false", 1, true), "no lanes, right-hand traffic")
  local VT = rawget(game.venv, "fearless_vtraffic")
  local centre, rhd = VT.debugCentre()
  T.eq(rhd, false, "right-hand traffic")
  T.eq(centre[3].lf, nil, "no lanes on the points")
  -- an older GE's command: four arguments only
  local seq = vown(game).debugState().seq + 1000000
  local pts = {}
  for i = 0, 120 do pts[#pts + 1] = string.format("0,%d,0,3.5", i * 5 - 10) end
  game.vehQueue[#game.vehQueue + 1] = string.format('fearless_vdrive.setPath(%q, %d, {%s}, nil)', id, seq,
    table.concat(pts, ","))
  for _ = 1, 30 do step(game) end
  T.eq(geState(game), "driving", "still driving")
  T.ok(vown(game).debugState().seq >= seq, "the older window was taken")
  centre = VT.debugCentre()
  T.eq(centre[3].lf, nil, "its points have no lanes")
end)

-- (q112) A single-sided map as BeamNG's (map.lua convertToSingleSided): each
-- edge on its outNode only, links[inNode] ---------------------------------------------

-- The track's edges with the string lanes, kept on one node; back: inNode is
-- the farther node (driven out -> in); upTo: only the first upTo edges.
local function singleTrack(g, lanes, oneWay, back, rhd, from, upTo)
  for i = from or 1, upTo or #g.names - 1 do
    local a, b = g.names[i], g.names[i + 1]
    if back then a, b = b, a end
    g.mapNodes[b].links[a] = {drivability = 1, oneWay = oneWay, lanes = lanes, inNode = a, outNode = b}
  end
  if rhd then g.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
end

local function centreOf(setup)
  local game = newGame({setup = setup})
  startOwn(game)
  return rawget(game.venv, "fearless_vtraffic").debugCentre(), game
end

T.test("GE window, single-sided map: one-way and two-way edges found from both ends, both driving sides", function()
  for _, c in ipairs({
    {"++", true, false, false, 2, 0, "one-way, its own way"}, {"++", true, true, false, 0, 2, "one-way, the wrong way"},
    {"++", true, false, true, 2, 0, "one-way, left-hand traffic"},
    {"-+", false, false, false, 1, 1, "two-way in -> out"}, {"-+", false, true, false, 1, 1, "two-way out -> in"},
    {"-++", false, false, false, 2, 1, "2+1 in -> out"}, {"-++", false, true, false, 1, 2, "2+1 out -> in"},
    {"++-", false, false, true, 2, 1, "left-hand 2+1 in -> out"}, {"++-", false, true, true, 1, 2, "left-hand 2+1 out -> in"},
  }) do
    local pts = centreOf(function(g) singleTrack(g, c[1], c[2], c[3], c[4]) end)
    local n, bad = 0, 0
    for _, p in ipairs(pts) do
      if p.y > 0 and p.y < 250 then
        n = n + 1
        if p.lf ~= c[5] or p.lb ~= c[6] then bad = bad + 1 end
      end
    end
    T.ok(n > 10 and bad == 0, string.format("%s: %d of %d points wrong", c[7], bad, n))
  end
end)

T.test("GE window, single-sided map: the car's own two-way segment keeps its lanes before a one-way road", function()
  local pts = centreOf(function(g)
    singleTrack(g, "-+", false, false, false, 1, 1)
    singleTrack(g, "++", true, false, false, 2)
  end)
  for _, p in ipairs(pts) do
    if p.y < 4.9 then T.eq(p.lb, 1, "two-way at y " .. p.y) end
    if p.y > 5.1 and p.y < 100 then T.eq(p.lb, 0, "one-way at y " .. p.y) end
  end
end)

T.test("window: one-way counts fill a gap between one-way points, not the unknown road before or after", function()
  local route = {}
  for i = 0, 10 do route[#route + 1] = {x = 0, y = i * 10, z = 0, hw = 4} end
  route[3].lf, route[3].lb, route[6].lf, route[6].lb = 2, 0, 2, 0
  local at = {}
  for _, p in ipairs(WIN.cut(route, 200).pts) do at[p.y] = p end
  T.eq(at[0].lf, nil, "before: unknown")
  T.eq(at[30].lf, 2, "the gap: lf") T.eq(at[30].lb, 0, "the gap: lb")
  T.eq(at[60].lf, nil, "after: unknown")
end)

T.test("window: a repaired stretch (laneNone, q110) between one-way points stays unknown, also when cut again", function()
  local route = {}
  for i = 0, 10 do route[#route + 1] = {x = 0, y = i * 10, z = 0, hw = 4, laneNone = i >= 4 and i <= 6 or nil} end
  for _, i in ipairs({2, 9}) do route[i].lf, route[i].lb = 2, 0 end
  local pts = WIN.cut(route, 200).pts
  for _ = 1, 2 do
    local at = {}
    for _, p in ipairs(pts) do at[p.y] = p end
    for y = 20, 70, 10 do T.eq(at[y].lf, nil, "unknown at " .. y) end
    T.eq(at[10].lb, 0, "its own") T.eq(at[80].lb, 0, "its own")
    pts = WIN.cut(pts, 200).pts
  end
end)

-- A one-way "++" road of half-width 4 m over a crest at y 250, a lead at 15
-- m/s in the right lane (x 2): a lane pass without any sight condition, the
-- body stays on the carriageway.
T.test("own driver, single-sided map: a one-way road driven its own way -> past by a lane change (q115), no pass", function()
  local FT, R = require("fake_traffic"), require("fake_rays")
  for _, rhd in ipairs({false, true}) do
    local side = rhd and -1 or 1
    local function ground(_, y)
      local u = (y - 250) / 150
      return math.abs(u) < 1 and 6 * (1 - u * u) or 0
    end
    local game = newGame({segments = {{len = 2000}}, car = {speed = 20, world = R.newWorld({ground = ground})},
      setup = function(g)
        for _, n in pairs(g.mapNodes) do n.radius = 4 end
        singleTrack(g, "++", true, false, rhd)
      end})
    local line = {}
    for i, n in ipairs(game.names) do
      local p = game.mapNodes[n].pos
      line[i] = {p.x, p.y, p.z}
    end
    local F = FT.install(game, {{id = 601, path = line, s0 = 80, speed = 15, offset = 2 * side, len = 4.5, wid = 1.9}},
      {rhd = rhd})
    startOwn(game)
    local hit, wide, t1, passed = false, 0, game.t + 40, false
    while game.t < t1 and not passed do
      step(game)
      local c = game.car
      local box = {x = c.x, y = c.y - 0.14, yaw = c.th, hl = 2.3, hw = 0.925}
      hit = hit or #FT.touching(F, box) > 0
      wide = math.max(wide, math.abs(c.x) + 0.925)
      passed = c.y > FT.boxes(F)[601].y + 15
    end
    -- (q115: a lane change, no pass)
    local start, go = nil, 0
    for _, e in ipairs(H.events(game, "pass")) do if e.rec.phase == "start" then start = e.rec end end
    for _, e in ipairs(H.events(game, "lane")) do if e.rec.phase == "go" then go = go + 1 end end
    local label = rhd and "left-hand: " or "right-hand: "
    T.ok(not start and go <= 1, label .. "at most one lane change, no pass: " .. go)
    T.ok(passed and not hit, label .. "passed without contact")
    T.ok(wide <= 4, string.format("%sthe body on the carriageway: %.2f m", label, wide))
    print(string.format("one-way lane change %s%d, widest %.2f m, passed at y %.0f", label, go, wide, game.car.y))
  end
end)

-- (q114) A road off the track's node J to a node "side" dx, dy m from it
-- (half-width r), its edge kept on the side node (away) or on J; seen: the
-- game's graph with both ends of every edge (map.getGraphpath).
local function sideRoad(g, J, dx, dy, r, away, seen)
  local n = g.names[J]
  local q = g.mapNodes[n].pos
  g.mapNodes.side = {pos = W.vec3(q.x + dx, q.y + dy, q.z), radius = r, links = {}}
  local a, b = n, "side"
  if not away then a, b = b, a end
  g.mapNodes[b].links[a] = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
  if not seen then return end
  local graph = {}
  for name in pairs(g.mapNodes) do graph[name] = {} end
  for name, nd in pairs(g.mapNodes) do
    for m in pairs(nd.links) do graph[name][m], graph[m][name] = {}, {} end
  end
  g.genv.map.getGraphpath = function() return {graph = graph} end
end

T.test("GE window, single-sided map: a T junction's side road is found whichever node keeps the edges", function()
  for _, away in ipairs({false, true}) do
    local game = newGame({setup = function(g)
      singleTrack(g, "-+", false, false, false)
      sideRoad(g, 21, 60, 0, 3, away, true) -- the node at y 100
    end})
    local from = #game.sent + 1
    startOwn(game)
    local code = sentCmds(game, "start", from)[1].code
    local list = {}
    for e in (code:match("junctions = (%b{})") or ""):sub(2, -2):gmatch("%b{}") do
      local v = {}
      for x in e:sub(2, -2):gmatch("[^,]+") do v[#v + 1] = tonumber(x) end
      list[#list + 1] = v
    end
    T.eq(#list, 1, "one junction, only at the T")
    local v = list[1] or {}
    near(v[3] or -1, 100, 0.05, "its place")
    T.eq(#v, 6, "one crossing leg besides the route's two")
    near(v[4] or 0, 1, 0.01, "heading east")
  end
end)

T.test("window: a main crossing is a crossing leg as wide as the road driven, or unknown (q114)", function()
  local function at(legs, hw, all)
    local pts = {}
    for i = 1, 9 do pts[i] = {x = 0, y = i * 10, z = 0, hw = hw or 4, junction = all or nil, jlegs = all and legs} end
    pts[5].hw, pts[5].junction, pts[5].jlegs = 3.2, true, legs -- (the node's radius: the roads' average)
    return WIN.mainCrossing(pts, 5)
  end
  local main, leg, own = at({0, 50, 1, 0, 2.5})
  T.eq(main, false, "a farm road") T.eq(leg, 2.5, "its width") T.eq(own, 4, "the road's, not the node's")
  T.eq((at({0, 50, 1, 0, 3.5})), false, "a narrower side road")
  T.eq((at({0, 50, 1, 0, 3.7})), true, "as wide but for the noise")
  T.eq((at({0, 50, 1, 0, 2, -1, 0, 5})), true, "the widest leg decides")
  T.eq((at({{0, 50, 1, 0, 2}, {0, 48, -1, 0, 4}})), true, "two junctions in one point")
  T.eq((at({0, 50, 0, -1, 4, 1, 0, 2.5})), false, "the car's own road behind it is no crossing")
  T.eq((at({0, 50, 0.2, 0.98, 4})), false, "nor a ramp leaving along the road")
  T.eq((at({0, 50})), false, "no leg but the route's")
  T.eq((at({0, 50, 1, 0, 2.5}, 4, true)), false, "a farm road at every node")
  T.eq((at(nil)), true, "unknown legs")
  T.eq((at({0, 50, 1, 0, 2.5}, -1)), true, "an unknown road width")
end)

-- A straight of half-width hw on a single-sided map, a side road off its
-- node at y 150 (nodes 5 m apart) with the edge on the side node; a lead at
-- 15 m/s 80 m ahead unless c.alone. Returns the first pass start, its y, the
-- junction skips, the game; stops when the lead is passed.
local JY = 150
local function junctionDrive(c)
  local FT = require("fake_traffic")
  local game = newGame({segments = c.segments or {{len = 1500}}, car = {speed = 20}, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = c.hw end
    singleTrack(g, c.lanes, c.oneWay == true, false, false)
    g.mapNodes[g.names[JY / 5 + 1]].radius = c.node or c.hw
    sideRoad(g, JY / 5 + 1, c.dx or 60, c.dy or 0, c.leg, true, c.seen ~= false)
  end})
  local line = {}
  for i, n in ipairs(game.names) do
    local p = game.mapNodes[n].pos
    line[i] = {p.x, p.y, p.z}
  end
  local cars = {}
  if not c.alone then
    cars[1] = {id = 601, path = line, s0 = 80, speed = 15, offset = c.hw / 2, len = 4.5, wid = 1.9}
  end
  if c.cross then
    cars[#cars + 1] = {id = 701, path = {{200, JY, 0}, {-200, JY, 0}}, s0 = c.cross, speed = 10, offset = 0, len = 4.5,
      wid = 1.9}
  end
  local F = FT.install(game, cars)
  startOwn(game)
  local r = {game = game, skips = {}, v = {}, why = {}}
  local t1, seen = game.t + (c.maxS or 40), 0
  while game.t < t1 and not r.passed do
    step(game)
    local o = game.car
    r.v[#r.v + 1] = {s = o.y, v = require("fake_car").speed(o)}
    r.hit = r.hit or #FT.touching(F, {x = o.x, y = o.y - 0.14, yaw = o.th, hl = 2.3, hw = 0.925}) > 0
    local ev = H.events(game, "pass")
    for i = seen + 1, #ev do
      local e = ev[i].rec
      r.why[#r.why + 1] = string.format("%s:%s@%.0f", tostring(e.phase), tostring(e.why), o.y)
      if e.phase == "start" and not r.start then r.start, r.y, r.t = e, o.y, game.t end
      if e.why == "junction" then r.skips[#r.skips + 1] = e end
    end
    seen = #ev
    r.passed = not c.alone and o.y > FT.boxes(F)[601].y + 15
  end
  r.crossEv = H.events(game, "cross")
  return r
end

T.test("own driver, single-sided map: passes over a ramp's and a side road's junction, not over a main crossing (q114)",
  function()
    for _, c in ipairs({
      {"a lane change over a ramp (q115), no pass", nil, false, lanes = "++", oneWay = true, hw = 4, leg = 4, dx = 40, dy = 40},
      {"an oncoming pass over a side road", "oncoming", false, lanes = "-+", hw = 3.5, leg = 2.5, node = 3},
      {"an equally wide crossing", "oncoming", true, lanes = "-+", hw = 3.5, leg = 3.5},
    }) do
      local r = junctionDrive(c)
      local log = c[1] .. ": " .. table.concat(r.why, " ")
      T.ok(r.passed and not r.hit, "passed without contact, " .. log)
      T.eq(r.start and r.start.mode, c[2], "the mode, " .. log)
      if c[3] then
        T.ok(#r.skips > 0 and (r.y or 0) > JY, "refused before it, " .. log)
        local e = r.skips[1] or {}
        T.eq(e.jleg, 3.5, "the leg logged") T.eq(e.jown, 3.5, "the road logged")
      else
        T.ok(#r.skips == 0 and (not c[2] or (r.y or JY) < JY), "started before it, " .. log)
      end
      print(string.format("q114 %s: start at y %.0f, %d junction skips", c[1], r.y or -1, #r.skips))
    end
  end)

T.test("own driver, single-sided map: along the road over a side road nobody is on -> never slower than unseen (q114)",
  function()
    for _, c in ipairs({{3}, {4.5}, {3, {{len = 130}, {r = 70, deg = 60}, {len = 400}}},
      {4.5, {{len = 130}, {r = 70, deg = 60}, {len = 400}}}}) do
      local runs = {}
      for k, seen in ipairs({false, true}) do
        runs[k] = junctionDrive({lanes = "-+", hw = 3.5, leg = 2.5, node = c[1], segments = c[2], alone = true,
          seen = seen, maxS = 12})
      end
      local a, b, worst, vMin = runs[1].v, runs[2].v, 0, 1e9
      for i = 1, math.min(#a, #b) do worst, vMin = math.min(worst, b[i].v - a[i].v), math.min(vMin, b[i].v) end
      T.ok(a[#a].s > JY + 30, "driven over it: y " .. a[#a].s)
      local label = string.format("node radius %.1f%s", c[1], c[2] and ", in a bend" or "")
      T.ok(worst > -0.05, string.format("%s: %.3f m/s slower at most", label, -worst))
      T.eq(#runs[2].crossEv, 0, "no yield")
      print(string.format("q114 along the road, %s: worst %.3f m/s, least v %.2f, end y %.1f vs %.1f", label, worst, vMin,
        b[#b].s, a[#a].s))
    end
  end)

T.test("own driver, single-sided map: a tracked car crossing from the side road stops or delays the pass (q114)",
  function()
    local base = {lanes = "-+", hw = 3.5, leg = 2.5, node = 3}
    local free = junctionDrive(base)
    for _, s0 in ipairs({120, 140, 160}) do
      local r = junctionDrive(setmetatable({cross = s0}, {__index = base}))
      local log = string.format("crossing from %d m: %s", 200 - s0, table.concat(r.why, " "))
      T.ok(not r.hit, "no contact, " .. log)
      -- (from 80 m it reaches the road behind the pass)
      if s0 > 120 then T.ok(#r.crossEv > 0 and (not r.start or r.t > free.t + 0.5), "yielded, delayed, " .. log) end
      print(string.format("q114 crossing car from %d m: start y %.0f (free %.0f), %d cross events", 200 - s0, r.y or -1,
        free.y or -1, #r.crossEv))
    end
  end)
