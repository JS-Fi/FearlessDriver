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
