-- BeamNG.Earth's living GPS route (the 0.4.2 play test, docs/briefs/
-- v0.4.2-playtest-route.md): Earth switches routePlanner.path between the
-- map nodes (below ~23 m/s) and its OSRM polyline (above ~25 m/s, a point
-- every 15 m, 1-2.5 m beside the road, jitter and kinks, no wp, no width).
-- The route only says "this way": the driving line's geometry and width
-- come from the loaded road graph (fearless/snap), so the switch must not
-- move the line under the car nor brake it on a straight; a sharp-cornered
-- line at a junction is driven as an arc on the road's width.
local T = require("testlib")
local FC = require("fake_car")
local W = require("fake_world")

local H = require("ge_drive")
local SNAP = require("env").newEnv({}).require("fearless/snap")
local main, vown, geState, newGame, step, events, trail, startOwn =
  H.main, H.vown, H.geState, H.newGame, H.step, H.events, H.trail, H.startOwn

local abs, max, min, sqrt = math.abs, math.max, math.min, math.sqrt

local function brakeInput(game)
  local e = rawget(game.venv, "electrics")
  return e and e.values and e.values.brake or 0
end

T.test("Earth route switch nodes <-> line by speed: no jump, no braking on the straights, widths kept", function()
  -- 1200 m north, a 90 degree right bend (r 50: the car slows below 23 m/s, the nodes
  -- come back), 900 m east
  local game = newGame({segments = {{len = 1200}, {r = 50, deg = 90, right = true}, {len = 900}}, links = true})
  local line = H.lineRoute(game, game.names)
  local switch = H.speedSwitch(game, line)
  main(game).setObstacles(false, true)
  startOwn(game)
  local p0 = #events(game, "path")
  local bendEndX = 50
  local worstDrop, worstJump, fullBrake, curveOnStraight, frames = 0, 0, 0, 0, 0
  local topA, topB, peak = 0, 0, {}
  local n = 0
  while n < 60 * 200 do
    local nSw = switch()
    step(game)
    n = n + 1
    local st, plan = vown(game).debugState(), vown(game).plan()
    local x, y, v = game.car.x, game.car.y, FC.speed(game.car)
    -- the straights away from the bend's and the goal's braking (400 m)
    local zone = (y > 60 and y < 800 and "A") or (x > bendEndX + 60 and x < bendEndX + 900 - 400 and "B") or nil
    if zone and plan and plan.mode == "drive" and nSw > 0 then
      frames = frames + 1
      peak[zone] = max(peak[zone] or 0, plan.v or 0)
      worstDrop = max(worstDrop, peak[zone] - (plan.v or 0))
      if st and st.jumpLat then worstJump = max(worstJump, st.jumpLat) end
      if brakeInput(game) > 0.9 then fullBrake = fullBrake + 1 end
      if plan.lim == "curve" then curveOnStraight = curveOnStraight + 1 end
      if zone == "A" then topA = max(topA, v) else topB = max(topB, v) end
    end
    if geState(game) == "parked" or geState(game) == "manual" then break end
  end
  local nSw = switch()
  local lineWins, lineWp, lineHw, kinds, ms, msMax, msN = 0, 0, 0, {}, 0, 0, 0
  local evs = events(game, "path")
  for i = p0 + 1, #evs do
    local r = evs[i].rec
    kinds[tostring(r.route_kind)] = (kinds[tostring(r.route_kind)] or 0) + 1
    if r.route_kind == "snapped" then
      lineWins = lineWins + 1
      if (r.wp_n or 0) > 0 then lineWp = lineWp + 1 end
      if (r.hw_n or 0) > 0 then lineHw = lineHw + 1 end
    end
    if r.route_ms then ms, msMax, msN = ms + r.route_ms, max(msMax, r.route_ms), msN + 1 end
  end
  local kl = {}
  for k, c in pairs(kinds) do kl[#kl + 1] = k .. " " .. c end
  table.sort(kl)
  print(string.format("route switch: %d switches, straights %d frames: plan.v drop %.2f m/s, jumpLat %.3f m,"
    .. " full brake %d, lim curve %d, top %.1f / %.1f m/s; windows %s; route %.2f ms mean, %.2f max (fake map)",
    nSw, frames, worstDrop, worstJump, fullBrake, curveOnStraight, topA, topB, table.concat(kl, ", "),
    msN > 0 and ms / msN or -1, msMax))
  T.eq(geState(game), "parked", "parked at the goal; " .. trail(game))
  T.ok(nSw >= 3, "the route switched to the line, back to the nodes in the bend and to the line again: " .. nSw)
  T.ok(frames > 600, "the straights were driven: " .. frames)
  T.ok(worstDrop <= 2, "plan.v never drops more than 2 m/s on the straights: " .. worstDrop)
  T.ok(worstJump < 0.3, "the driving line never jumps at the car (jumpLat < 0.3 m): " .. worstJump)
  T.eq(fullBrake, 0, "no full brake on the straights")
  T.ok(lineWins > 0 and lineWp == lineWins and lineHw == lineWins,
    "line windows snapped to the graph, each with map nodes and widths: " .. lineWins .. " " .. lineWp .. " " .. lineHw)
  -- 0.4.3 logging: a route_kind change dumps the window (at most one extra dump every 2 s)
  local dumps, lastT = 0, nil
  for _, d in ipairs(events(game, "win_dump")) do
    if d.rec.why == "kind" then
      dumps = dumps + 1
      if lastT then T.ok(d.rec.ge_t - lastT >= 2 - 1e-6, "extra dumps 2 s apart") end
      lastT = d.rec.ge_t
    end
  end
  T.ok(dumps > 0, "a win_dump on a route_kind change")
end)

T.test("Earth line on a side road 15 m from the loaded graph's road -> not snapped (fallback to the line)", function()
  -- the car on the side road's line (Earth's route) 15 m left of the graph's road
  local game = newGame({segments = {{len = 600}}, links = true, car = {x = -15, y = 0}})
  local line = H.lineRoute(game, game.names, {off = function() return 15 end, noise = 0})
  W.setGpsRoute(game, line())
  main(game).setObstacles(false, true)
  local p0 = #events(game, "path")
  startOwn(game)
  for _ = 1, 90 do step(game) end
  local evs, kinds = events(game, "path"), {}
  for i = p0 + 1, #evs do kinds[tostring(evs[i].rec.route_kind)] = true end
  T.ok(#evs > p0, "windows were built")
  T.ok(kinds.line and not kinds.snapped, "the route stays Earth's line: " .. tostring(next(kinds)))
end)

-- A 90 degree junction: north 150 m to a junction node, east 300 m, a branch on north;
-- the nodes have the junction's sharp corner and Earth's line a sharp corner too.
-- Driven with Earth's map-node route ("graph") or its line beside the road
-- ("line"): v min through the corner, turned east, the route kinds of the
-- windows built in the corner (y > 100, x < 60), the car's lateral grip limit.
local function junctionRun(kind)
  local game = newGame({segments = {{len = 150}}, links = true, setup = function(g)
    local corner = g.names[#g.names]
    local prev = corner
    for i = 1, 60 do -- east, every 5 m
      local name = "e" .. i
      g.mapNodes[name] = {pos = W.vec3(5 * i, 150, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      g.names[#g.names + 1] = name
      prev = name
    end
    prev = corner
    for i = 1, 30 do -- the branch on north
      local name = "n" .. i
      g.mapNodes[name] = {pos = W.vec3(0, 150 + 5 * i, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      prev = name
    end
    g.goal = g.mapNodes[g.names[#g.names]].pos
  end})
  if kind == "line" then
    -- Earth's line: 15 m points 1.5 m beside the road, its corner at the junction
    W.setGpsRoute(game, H.lineRoute(game, game.names, {off = function() return 1.5 end, noise = 0})())
  else
    W.setGpsRoute(game, game.names)
  end
  main(game).setObstacles(false, true)
  startOwn(game)
  local vMin, turned, kinds, lim = math.huge, false, {}, nil
  local seen = #events(game, "path")
  for _ = 1, 60 * 90 do
    step(game)
    local x, y, v = game.car.x, game.car.y, FC.speed(game.car)
    local evs = events(game, "path")
    for i = seen + 1, #evs do
      if y > 100 and x < 60 then kinds[tostring(evs[i].rec.route_kind)] = true end
    end
    seen = #evs
    if y > 120 and x < 40 then vMin = min(vMin, v) end
    if x > 40 then turned = true end
    if not lim and v > 5 then lim = vown(game).debugLimits(10) end
    if geState(game) == "parked" or geState(game) == "manual" then break end
  end
  return vMin, turned, kinds, lim and lim.lat or 0, trail(game)
end

T.test("junction: a sharp-cornered Earth line through a 90 degree junction -> driven like the graph route, no stop", function()
  local vGraph, turnedG, kindsG = junctionRun("graph")
  local vLine, turned, kinds, aLat, tr = junctionRun("line")
  -- the arc that fits a 90 degree corner of half-width w (outer edges, inner corner):
  -- R = 2 w / (1 - 1/sqrt 2); w = the line's usable half-width on the 3.5 m road (1.325 m)
  local R = 2 * 1.325 / (1 - 1 / sqrt(2))
  print(string.format("junction: v min %.2f m/s (line, snapped) vs %.2f m/s (graph route); arc on the line's width"
    .. " %.2f m/s (R %.1f m, a_lat %.2f m/s^2)", vLine, vGraph, sqrt(aLat * R), R, aLat))
  T.ok(turnedG and kindsG.graph and not kindsG.line, "the graph route: turned east on map nodes")
  T.ok(turned, "turned east at the junction; " .. tr)
  T.ok(kinds.snapped and not kinds.line, "every window of the line in the corner was snapped to the graph")
  T.ok(vLine >= 3, "no stop at the junction: " .. vLine)
  T.ok(vLine >= 0.95 * vGraph, "no slower than the graph route through the corner: " .. vLine .. " vs " .. vGraph)
end)

-- stop-047 P-M2: the GPS route on map nodes north up to the junction, then
-- a line east without nodes: the snapped part starts at the junction node.
-- Its crossing legs (the car commands' junction entries at (0, 150)) are the
-- branch north only, not the route's own in leg (south) or out leg (east):
-- those made the corner wait stop 39.5 m early.
T.test("junction: a snapped part starting at a junction node -> the route's own links are not its crossing legs",
  function()
  local game = newGame({segments = {{len = 150}}, links = true, setup = function(g)
    local corner = g.names[#g.names]
    local prev = corner
    for i = 1, 60 do
      local name = "e" .. i
      g.mapNodes[name] = {pos = W.vec3(5 * i, 150, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      prev = name
    end
    prev = corner
    for i = 1, 30 do
      local name = "n" .. i
      g.mapNodes[name] = {pos = W.vec3(0, 150 + 5 * i, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      prev = name
    end
    g.goal = W.vec3(300, 150, 0)
  end})
  local path = {}
  for _, nm in ipairs(game.names) do path[#path + 1] = nm end
  for x = 15, 300, 15 do path[#path + 1] = {pos = W.vec3(x, 150, 0)} end
  W.setGpsRoute(game, path)
  main(game).setObstacles(false, true)
  local from = #game.sent + 1
  startOwn(game)
  for _ = 1, 60 * 6 do step(game) end
  local seen, kinds, bad = 0, {}, {}
  for _, e in ipairs(events(game, "path")) do kinds[tostring(e.rec.route_kind)] = true end
  for _, name in ipairs({"start", "setPath"}) do
    for _, cmd in ipairs(H.sentCmds(game, name, from)) do
      for e in cmd.code:gmatch("{%d+,[^{}]*}") do
        local nums = {}
        for n in e:sub(2, -2):gmatch("[^,]+") do nums[#nums + 1] = tonumber(n) end
        if abs(nums[2]) < 0.05 and abs(nums[3] - 150) < 0.05 then
          seen = seen + 1
          for k = 4, #nums - 2, 3 do
            if not (abs(nums[k]) < 0.05 and abs(nums[k + 1] - 1) < 0.05) then
              bad[#bad + 1] = string.format("%s (%.3f, %.3f)", name, nums[k], nums[k + 1])
            end
          end
        end
      end
    end
  end
  print(string.format("junction at the snapped part's start: %d entries, legs other than the branch north: %s; "
    .. "route kinds %s", seen, #bad > 0 and table.concat(bad, " ") or "none", (function()
      local o = {}
      for k in pairs(kinds) do o[#o + 1] = k end
      table.sort(o)
      return table.concat(o, ",")
    end)()))
  T.ok(kinds.snapped, "the line was snapped to the graph")
  T.ok(seen > 0, "the junction's entries with legs sent")
  T.eq(#bad, 0, "only the branch north: " .. table.concat(bad, " "))
end)

-- stop-047 Q-M1: the snapped part ends at a junction node (the road the
-- route takes on from it steps 4 m up at its first node: the chain cannot
-- continue there) and Earth's line runs 2 m beside the road, its first point
-- past the junction 4 m on (straight) or at the turn (turn: the route goes
-- east at the junction). The own continuation was told by the vector node ->
-- that point (27 / 45 deg off): it took the 14 deg side road for the own
-- continuation (straight) or kept the own out leg as a crossing one (turn).
-- The legs sent for the junction at (0, 150), as {dx, dy} each.
local function chainEndLegs(turn)
  local SIN, COS = math.sin(math.rad(14)), math.cos(math.rad(14))
  local game = newGame({segments = {{len = 150}}, links = true, setup = function(g)
    local corner = g.names[#g.names]
    local function road(prefix, n, dx, dy, z1)
      local prev = corner
      for i = 1, n do
        local name = prefix .. i
        g.mapNodes[name] = {pos = W.vec3(5 * i * dx, 150 + 5 * i * dy, z1 or 0), radius = H.HW, links = {}}
        local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
        g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
        prev = name
      end
    end
    if turn then
      road("e", 60, 1, 0, 4)
      road("n", 30, 0, 1)
    else
      road("n", 40, 0, 1, 4)
      road("s", 20, SIN, COS)
    end
    g.goal = turn and W.vec3(300, 152, 0) or W.vec3(2, 300, 0)
  end})
  local path = {}
  for y = 0, 150, 15 do path[#path + 1] = {pos = W.vec3(2, y, 0)} end
  if turn then
    path[#path + 1] = {pos = W.vec3(2, 152, 0)}
    for x = 6, 300, 15 do path[#path + 1] = {pos = W.vec3(x, 152, 0)} end
  else
    for y = 154, 300, 15 do path[#path + 1] = {pos = W.vec3(2, y, 0)} end
  end
  W.setGpsRoute(game, path)
  main(game).setObstacles(false, true)
  local from = #game.sent + 1
  startOwn(game)
  for _ = 1, 60 * 4 do step(game) end
  local kinds, legs, seen = {}, {}, 0
  for _, e in ipairs(events(game, "path")) do kinds[tostring(e.rec.route_kind)] = true end
  for _, name in ipairs({"start", "setPath"}) do
    for _, cmd in ipairs(H.sentCmds(game, name, from)) do
      for e in cmd.code:gmatch("{%d+,[^{}]*}") do
        local nums = {}
        for n in e:sub(2, -2):gmatch("[^,]+") do nums[#nums + 1] = tonumber(n) end
        if abs(nums[2]) < 0.05 and abs(nums[3] - 150) < 0.05 then
          seen = seen + 1
          for k = 4, #nums - 2, 3 do legs[#legs + 1] = {nums[k], nums[k + 1]} end
        end
      end
    end
  end
  local o = {}
  for _, l in ipairs(legs) do o[#o + 1] = string.format("(%.3f, %.3f)", l[1], l[2]) end
  print(string.format("junction at the snapped part's end (%s): %d entries, legs %s", turn and "turn" or "straight",
    seen, #o > 0 and table.concat(o, " ") or "none"))
  T.ok(kinds.snapped, "the line was snapped to the graph")
  T.ok(seen > 0, "the junction's entries with legs sent")
  return legs, table.concat(o, " "), SIN, COS
end

T.test("junction: a snapped part ending at a junction, the GPS line 2 m beside -> the 14 deg side road is a leg,"
  .. " the own continuation is not (stop-047 Q-M1)", function()
  local legs, txt, SIN, COS = chainEndLegs(false)
  local side, own = 0, 0
  for _, l in ipairs(legs) do
    if abs(l[1] - SIN) < 0.02 and abs(l[2] - COS) < 0.02 then side = side + 1 end
    if abs(l[1]) < 0.02 and abs(l[2] - 1) < 0.02 then own = own + 1 end
  end
  T.ok(side > 0, "the side road is a leg: " .. txt)
  T.eq(own, 0, "the own continuation is no leg: " .. txt)
  T.eq(side, #legs, "only the side road: " .. txt)
end)

T.test("junction: a snapped part ending at a junction where the route turns 90 deg, the GPS line 2 m beside -> the"
  .. " own out leg is no leg, the branch on is (stop-047 Q-M1)", function()
  local legs, txt = chainEndLegs(true)
  local north, east = 0, 0
  for _, l in ipairs(legs) do
    if abs(l[1]) < 0.02 and abs(l[2] - 1) < 0.02 then north = north + 1 end
    if abs(l[1] - 1) < 0.02 and abs(l[2]) < 0.02 then east = east + 1 end
  end
  T.ok(north > 0, "the branch north is a leg: " .. txt)
  T.eq(east, 0, "the own out leg east is no leg: " .. txt)
  T.eq(north, #legs, "only the branch north: " .. txt)
end)

-- An overpass (the play test's "the route hits a bridge above"): the car's
-- road runs north under a bridge road 6 m higher crossing it at 30 degrees
-- (its nodes within a few metres of the lower road's in xy, both roads'
-- nodes linked). Earth's line runs beside the lower road but its height near
-- the crossing is the bridge deck's. The snapped chain stays on the car's
-- level: no point of the windows near the crossing is up on the bridge, the
-- line does not jump, the car does not brake for it.
T.test("overpass: Earth's line at the bridge deck's height over the car's road -> the chain stays at the car's level", function()
  local Y0, DZ = 300, 6
  local game = newGame({segments = {{len = 700}}, links = true, setup = function(g)
    local prev
    for i = -20, 20 do -- the bridge road, every 5 m, 30 degrees off north
      local name = "u" .. (i + 21)
      g.mapNodes[name] = {pos = W.vec3(0.5 * 5 * i, Y0 + 0.866 * 5 * i, DZ), radius = H.HW, links = {}}
      if prev then
        local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
        g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      end
      prev = name
    end
  end})
  local pts = H.lineRoute(game, game.names, {off = function() return 1.5 end})()
  for _, e in ipairs(pts) do -- Earth's height near the crossing: the deck's
    if abs(e.pos.y - Y0) < 25 then e.pos = W.vec3(e.pos.x, e.pos.y, DZ) end
  end
  W.setGpsRoute(game, pts)
  main(game).setObstacles(false, true)
  startOwn(game)
  local nSent, worstZ, worstJump, fullBrake, peak, worstDrop, kinds = #game.sent, 0, 0, 0, 0, 0, {}
  local seen = #events(game, "path")
  for _ = 1, 60 * 60 do
    step(game)
    local y = game.car.y
    for _, c in ipairs(H.sentCmds(game, "setPath", nSent + 1)) do
      for _, q in ipairs(H.parsePts(c.code)) do
        if abs(q.y - Y0) < 30 then worstZ = max(worstZ, abs(q.z)) end
      end
    end
    nSent = #game.sent
    local evs = events(game, "path")
    for i = seen + 1, #evs do kinds[tostring(evs[i].rec.route_kind)] = true end
    seen = #evs
    local st, plan = vown(game).debugState(), vown(game).plan()
    if y > Y0 - 150 and y < Y0 + 60 and plan and plan.mode == "drive" then
      peak = max(peak, plan.v or 0)
      worstDrop = max(worstDrop, peak - (plan.v or 0))
      if st and st.jumpLat then worstJump = max(worstJump, st.jumpLat) end
      if brakeInput(game) > 0.9 then fullBrake = fullBrake + 1 end
    end
    if y > Y0 + 60 then break end
  end
  print(string.format("overpass: window z near the crossing max %.2f m, jumpLat %.3f m, full brake %d, plan.v drop %.2f m/s"
    .. " (peak %.1f)", worstZ, worstJump, fullBrake, worstDrop, peak))
  T.ok(game.car.y > Y0 + 60, "drove under the bridge; " .. trail(game))
  T.ok(kinds.snapped, "the line was snapped to the graph")
  T.ok(worstZ < 1, "the windows stay at the car's level under the bridge: " .. worstZ)
  T.ok(worstJump < 0.3, "the driving line never jumps at the car: " .. worstJump)
  T.eq(fullBrake, 0, "no full brake under the bridge")
  T.ok(worstDrop <= 2, "plan.v drops at most 2 m/s: " .. worstDrop)
end)

-- The loaded graph ends 250 m north (the snapped chain is cut there), Earth's
-- line goes on north. Beyond the chain the window keeps Earth's points, its
-- height Earth's from the chain's last height on, at most SNAP.GRADE_MAX per
-- metre from the previous point's (0.4.2 re-review 1).
-- zOf(y): Earth's line height (nil: the road's); returns the largest
-- |z - ref(y)| of the windows' points with near(y, the car's y) and the
-- number of them;
-- secs: how long the car drives (default 4 s); onPath(pts): each window sent;
-- ground(y): the road the car drives on (default flat: Earth's line over a
-- deck; a real climb the car drives up must be its ground too, since a line
-- window starts at the car's height, 0.4.3 re-review).
-- The road lies at z BEYOND_Z (all heights here relative to it): a z of 0 is
-- Earth's "no height" (SNAP.heights, 0.4.3).
local BEYOND_Z = 10
local function beyondChain(zOf, near, ref, secs, onPath, ground)
  local YEND = 250
  local R = require("fake_rays")
  local game = newGame({segments = {{len = 700}}, links = true,
    car = {world = R.newWorld({ground = function(_, y) return BEYOND_Z + (ground and ground(y) or 0) end})}})
  local pts = H.lineRoute(game, game.names, {off = function() return 1.5 end, noise = 0})()
  for _, e in ipairs(pts) do
    local z = zOf(e.pos.y)
    if z then e.pos = W.vec3(e.pos.x, e.pos.y, z + BEYOND_Z) end
  end
  -- the graph loaded only to YEND
  for name, n in pairs(game.mapNodes) do
    if n.pos.y > YEND + 1e-6 then game.mapNodes[name] = nil end
  end
  for _, n in pairs(game.mapNodes) do
    for other in pairs(n.links or {}) do if not game.mapNodes[other] then n.links[other] = nil end end
  end
  W.setGpsRoute(game, pts)
  main(game).setObstacles(false, true)
  startOwn(game)
  local nSent, worstZ, nNear, kinds, seen = #game.sent, 0, 0, {}, #events(game, "path")
  for _ = 1, 60 * (secs or 4) do
    step(game)
    for _, c in ipairs(H.sentCmds(game, "setPath", nSent + 1)) do
      local qs = H.parsePts(c.code)
      for _, q in ipairs(qs) do q.z = q.z - BEYOND_Z end
      for _, q in ipairs(qs) do
        if near(q.y, game.car.y) then worstZ, nNear = max(worstZ, abs(q.z - ref(q.y))), nNear + 1 end
      end
      if onPath then onPath(qs) end
    end
    nSent = #game.sent
    local evs = events(game, "path")
    for i = seen + 1, #evs do kinds[tostring(evs[i].rec.route_kind)] = true end
    seen = #evs
  end
  return worstZ, nNear, kinds
end

-- A bridge deck right after the truncated chain (Earth's line 6 m up at
-- y 275..325, 300 m north): no longer told apart as another level (0.4.2
-- re-review 1, the simplification), the step is bounded to a ramp of at most
-- SNAP.GRADE_MAX per metre in the window's far part: no point beyond the
-- chain's end is higher than that grade from it, no step between points.
T.test("beyond the snapped chain: Earth's line at a bridge deck's height -> bounded to a ramp, no step", function()
  local Y0, DZ, YEND, G = 300, 6, 250, SNAP.GRADE_MAX
  local worstOver, worstStep, nBeyond = -math.huge, 0, 0
  local worstZ, nNear, kinds = beyondChain(function(y) return abs(y - Y0) < 25 and DZ or nil end,
    function(y) return abs(y - Y0) < 30 end, function() return 0 end, 4, function(qs)
      for i, q in ipairs(qs) do
        if q.y > YEND then
          worstOver, nBeyond = max(worstOver, abs(q.z) - G * (q.y - YEND)), nBeyond + 1
        end
        local p = qs[i - 1]
        if p and p.y > YEND - 5 then
          worstStep = max(worstStep, abs(q.z - p.z) - G * sqrt((q.x - p.x) ^ 2 + (q.y - p.y) ^ 2))
        end
      end
    end)
  print(string.format("beyond the chain: window z near the bridge max %.2f m (%d points); beyond the chain's end"
    .. " |z| over %.0f %% of the distance from it at most %.3f m (%d points), a step over the grade at most %.3f m",
    worstZ, nNear, 100 * G, worstOver, nBeyond, worstStep))
  T.ok(kinds.snapped, "the line was snapped to the graph (up to its end)")
  T.ok(nNear > 0, "the windows reached the bridge")
  T.ok(nBeyond > 0 and worstOver <= 0.05, "bounded by the grade from the chain's end: " .. worstOver)
  T.ok(worstStep <= 0.05, "no step: " .. worstStep)
  -- a real 2 % climb beyond the chain's end keeps Earth's heights
  local function hill(y) return y > 250 and 0.02 * (y - 250) or 0 end
  local errHill, nHill = beyondChain(hill, function(y) return y > 255 end, hill)
  print(string.format("beyond the chain: a 2 %% climb, window z off Earth's at most %.2f m (%d points)", errHill, nHill))
  T.ok(nHill > 0 and errHill < 0.3, "the climb is kept: " .. errHill)
end)

-- 0.4.2 review 3: a real hill beyond the truncated chain. The chain's end is
-- flat, Earth's line climbs 10 % from there on (under SNAP.GRADE_MAX):
-- followed from the chain's end on (the level test of 0.4.2 review 3 made
-- the window flat for good, z 2 m where the road is at 44 m).
T.test("beyond the snapped chain: a real 10 % climb from the chain's end -> followed", function()
  local function hill(y) return y > 250 and 0.1 * (y - 250) or 0 end
  local errFar, nFar = beyondChain(hill, function(y) return y > 340 end, hill, 20, nil, hill)
  local errNear = beyondChain(hill, function(y) return y > 250 and y <= 340 end, hill, 20, nil, hill)
  print(string.format("beyond the chain: a 10 %% climb, window z off Earth's at most %.2f m past 340 m (%d points), "
    .. "%.2f m over the first 90 m", errFar, nFar, errNear))
  T.ok(nFar > 10, "the windows reached the climb: " .. nFar)
  T.ok(errFar < 0.5, "the climb is followed: " .. errFar)
  T.ok(errNear < 3, "a short transition: " .. errNear)
  -- Earth's height 4.5 m up from the chain's end on, for good: a ramp, then
  -- Earth's
  local function up(y) return y > 255 and 4.5 or 0 end
  local errUp, nUp = beyondChain(up, function(y) return y > 520 end, up, 20, nil, up)
  print(string.format("beyond the chain: 4.5 m up for good, window z off Earth's at most %.2f m past 520 m (%d points)",
    errUp, nUp))
  T.ok(nUp > 0 and errUp < 0.5, "joined after a ramp: " .. errUp)
end)

-- 0.4.2 re-review 1 (Codex): a hump beyond the truncated chain, 100 m of
-- +10 % from the chain's end, 100 m of -10 %, then flat. The level test took
-- the descent for another level and held the climb's grade (16.6 m off).
T.test("beyond the snapped chain: a hump (+10 % then -10 %) -> followed", function()
  local function hump(y)
    if y <= 250 then return 0 end
    if y <= 350 then return 0.1 * (y - 250) end
    if y <= 450 then return 10 - 0.1 * (y - 350) end
    return 0
  end
  -- the reference: Earth's heights between its points (every 15 m from y 0)
  local function earth(y)
    local a = math.floor(y / 15) * 15
    return hump(a) + (hump(a + 15) - hump(a)) * (y - a) / 15
  end
  -- while the car is on the chain (past its end the window is the line's)
  local maxY = 0
  local err, n = beyondChain(hump, function(y, carY)
    if y > 250 and carY < 240 then maxY = max(maxY, y) return true end
  end, earth, 20)
  print(string.format("beyond the chain: a hump, window z off Earth's at most %.2f m (%d points, up to y %.0f m)",
    err, n, maxY))
  T.ok(n > 10 and maxY > 460, "the windows reached past the hump: " .. n .. ", " .. maxY)
  T.ok(err <= 0.5, "the hump is followed: " .. err)
  -- Earth's heights NaN over 300..330 m: the previous height kept, never a
  -- non-finite one, Earth's again after it (the 2 % climb)
  local function nanHill(y)
    if y > 300 and y < 330 then return 0 / 0 end
    return y > 250 and 0.02 * (y - 250) or 0
  end
  local bad = 0
  local errNan, nNan = beyondChain(nanHill, function(y, carY) return y > 335 and carY < 240 end, nanHill, 8,
    function(qs)
    for _, q in ipairs(qs) do if not (q.z == q.z and abs(q.z) < 1e6) then bad = bad + 1 end end
  end)
  T.eq(bad, 0, "no non-finite height in the windows")
  T.ok(nNan > 0 and errNan < 0.5, "Earth's heights after the gap: " .. errNan)
end)

-- The 0.4.2 play test's "AI lost control, stopping" at 29 and 33 m/s on a
-- straight: the game's getPointToPointPath from a place inside an edge
-- begins with that edge's node behind it (graphpath's start link). Next to
-- the car's start that node projected onto the route's first point and
-- became the chain's second point: the window folded back under the car (its
-- tangent there far off the car's heading); farther than snap's TOL behind
-- it ended the chain ("short": the line, the windows flipping snapped <->
-- line). A real straight's nodes lie tens of metres apart: here every 25 m,
-- Earth's line 1.5 m beside the road from the start.
T.test("Earth line over sparse road nodes (25 m apart) -> snapped from the car on, no lost control, no short chain", function()
  local game = newGame({segments = {{len = 1500}}, links = true, setup = function(g)
    local keep = {}
    for i = 1, #g.names, 5 do keep[#keep + 1] = g.names[i] end
    if keep[#keep] ~= g.names[#g.names] then keep[#keep + 1] = g.names[#g.names] end
    local nodes = {}
    for i, name in ipairs(keep) do
      local n = g.mapNodes[name]
      nodes[name] = {pos = n.pos, radius = n.radius, links = {}}
      local prev = keep[i - 1]
      if prev then
        local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
        nodes[prev].links[name], nodes[name].links[prev] = e, e
      end
    end
    for name in pairs(g.mapNodes) do if not nodes[name] then g.mapNodes[name] = nil end end
    for name, n in pairs(nodes) do g.mapNodes[name] = n end
    g.names = keep
  end})
  local line = H.lineRoute(game, game.names, {off = function() return 1.5 end, noise = 0})
  W.setGpsRoute(game, line())
  main(game).setObstacles(false, true)
  startOwn(game)
  local seen, kinds, short, vMax = #events(game, "path"), {}, 0, 0
  for _ = 1, 60 * 60 do
    step(game)
    local evs = events(game, "path")
    for i = seen + 1, #evs do
      local r = evs[i].rec
      kinds[tostring(r.route_kind)] = (kinds[tostring(r.route_kind)] or 0) + 1
      if r.snap_why == "short" then short = short + 1 end
    end
    seen = #evs
    vMax = max(vMax, FC.speed(game.car))
    if game.car.y > 1000 or geState(game) ~= "driving" then break end
  end
  print(string.format("sparse nodes: windows snapped %d, line %d (short %d), v max %.1f m/s, y %.0f m",
    kinds.snapped or 0, kinds.line or 0, short, vMax, game.car.y))
  T.eq(#events(game, "stopping"), 0, "no stop; " .. trail(game))
  T.ok(game.car.y > 1000, "drove the straight: " .. game.car.y)
  T.ok(vMax > 25, "at the play test's speeds: " .. vMax)
  T.ok((kinds.snapped or 0) > 0 and not kinds.line, "every window snapped (no short chain): "
    .. (kinds.snapped or 0) .. " " .. (kinds.line or 0) .. " short " .. short)
end)

-- 0.4.2 review: the sight never reaches past the window's end, so the car
-- asks for a window over the tracking's range while a pass's sight is
-- wanted (win_want); GE holds the want 2 s, len 0 drops it.
T.test("GE window: a win_want lengthens the window, held 2 s; len 0 back to the speed's length", function()
  local game = newGame({segments = {{len = 2000}}})
  main(game).setObstacles(false, true)
  local id = startOwn(game)
  local function lastLen(n)
    for _ = 1, n do step(game) end
    local evs = events(game, "path")
    return evs[#evs] and evs[#evs].rec.len or -1
  end
  local base = lastLen(60)
  T.ok(base > 250 and base < 450, "the speed's window: " .. base)
  local M = main(game)
  M.onVehicleMessage({kind = "win_want", run_id = id, veh_id = W.VEH_ID, vframe = 1, len = 700})
  local wanted = lastLen(60)
  T.ok(abs(wanted - 710) < 15, "the wanted 700 m ahead: " .. wanted)
  T.eq(#events(game, "win_want"), 1, "the want logged once")
  M.onVehicleMessage({kind = "win_want", run_id = id, veh_id = W.VEH_ID, vframe = 2, len = 700})
  T.eq(#events(game, "win_want"), 1, "a repeat not logged")
  T.ok(abs(lastLen(150) - base) < 60, "not repeated for 2.5 s: back to the speed's length")
  M.onVehicleMessage({kind = "win_want", run_id = id, veh_id = W.VEH_ID, vframe = 3, len = 700})
  T.ok(lastLen(60) > 650, "wanted again")
  M.onVehicleMessage({kind = "win_want", run_id = id, veh_id = W.VEH_ID, vframe = 4, len = 0})
  T.ok(abs(lastLen(60) - base) < 60, "len 0: dropped at once")
end)

-- Codex 0.4.2 review: the car repeats its want every second of simulation
-- time, GE held it 2 s of real time: at 1/4 speed the window flipped
-- ~700 -> 300 -> 700 m between the repeats, mid-pass. Held in simulation time now.
T.test("GE window: in slow motion (1/4) a win_want is held 2 s of simulation time, not of real time", function()
  local game = newGame({segments = {{len = 2000}}})
  main(game).setObstacles(false, true)
  local id = startOwn(game)
  local function lens(n)
    local out = {}
    for _ = 1, n do
      step(game)
      local evs = events(game, "path")
      out[#out + 1] = evs[#evs] and evs[#evs].rec.len or -1
    end
    return out
  end
  local base = lens(60)
  base = base[#base]
  game.vehDtScale = 0.25
  local M = main(game)
  local least = math.huge
  -- the car's repeat every simulated second: every 4 s of real time (240 frames)
  for i = 1, 3 do
    M.onVehicleMessage({kind = "win_want", run_id = id, veh_id = W.VEH_ID, vframe = i, len = 700})
    local got = lens(240)
    for j = 120, #got do least = math.min(least, got[j]) end -- (from 2 s on: a real-time hold's end)
  end
  T.ok(least > 650, "held between the repeats: the least window " .. least)
  -- no repeat: dropped 2 s of simulation time (8 s real) after the last
  local after = lens(600)
  T.ok(abs(after[#after] - base) < 60, "not repeated: back to the speed's length " .. after[#after])
  game.vehDtScale = 1
end)

-- 0.4.3 (docs/briefs/v0.4.3-radar-z.md 2): Earth's raw heights of the route
-- points with no map node (a line window's, the route beyond a snapped chain):
-- a bridge deck's one or two points at a 2D crossing (J) and 0 where Earth has
-- not loaded the heights (A2) must not become the window's height, a real hump
-- or slope must stay. SNAP.heights on points every `step` m north, z = zOf(y).
local function heightsLine(step, len, zOf, free)
  local pts, fr = {}, {}
  for i = 0, math.floor(len / step) do
    local y = i * step
    pts[#pts + 1] = {x = 0, y = y, z = zOf(y)}
    fr[#pts] = free == nil or free(y)
  end
  return pts, fr
end

local function worstOff(pts, ref, from, to)
  local worst = 0
  for _, p in ipairs(pts) do
    if p.y >= (from or -math.huge) and p.y <= (to or math.huge) then worst = max(worst, abs(p.z - ref(p.y))) end
  end
  return worst
end

T.test("SNAP.heights: a deck's points (8 m up within 20 m) on a line -> the road's height", function()
  local road = function() return 10 end
  for _, step in ipairs({15, 5}) do
    for _, deck in ipairs({{300, 300}, {300, 315}}) do
      local a, b = deck[1], deck[2]
      local pts, free = heightsLine(step, 600, function(y)
        if step == 15 and y >= a and y <= b then return 18 end
        if step == 5 and y >= a and y <= a + (b - a) / 3 then return 18 end -- one or two points 8 m up
        return 10
      end)
      SNAP.heights(pts, free)
      local err = worstOff(pts, road)
      print(string.format("SNAP.heights deck: step %d m, deck y %d..%d: off the road at most %.2f m", step, a, b, err))
      T.ok(err <= 0.3, "no step at the deck: " .. err)
    end
  end
end)

T.test("SNAP.heights: a real hump (4 m, 60 m long) and a steady 12 % slope are kept", function()
  local function hump(y) return 10 + (abs(y - 300) < 30 and 2 * (1 + math.cos(math.pi * (y - 300) / 30)) or 0) end
  local function slope(y) return 10 + 0.12 * y end
  for _, step in ipairs({15, 5}) do
    for _, case in ipairs({{"hump", hump}, {"slope", slope}}) do
      local pts, free = heightsLine(step, 600, case[2])
      SNAP.heights(pts, free)
      local err = worstOff(pts, case[2])
      print(string.format("SNAP.heights %s: step %d m, off at most %.3f m", case[1], step, err))
      T.ok(err <= 0.5, case[1] .. " kept: " .. err)
    end
  end
end)

T.test("SNAP.heights: a z 0 tail continues the previous grade, not a ramp towards 0", function()
  local function road(y) return 50 + 0.02 * y end
  -- beyond a chain (the first 200 m trusted), with the chain's rate clamp
  local pts, free = heightsLine(10, 800, function(y) return y > 400 and 0 or road(y) end,
    function(y) return y > 200 end)
  SNAP.heights(pts, free, SNAP.GRADE_MAX)
  local err = worstOff(pts, road, 400)
  print(string.format("SNAP.heights z 0 tail: off the 2 %% road beyond y 400 at most %.3f m", err))
  T.ok(err <= 0.3, "continued at the grade: " .. err)
  -- a non-finite height too; and leading missing heights take the first height
  pts, free = heightsLine(10, 300, function(y) return (y < 30 and 0) or (y > 150 and 0 / 0) or road(y) end)
  SNAP.heights(pts, free)
  T.near(pts[1].z, road(30), 1e-9, "leading: the first height")
  T.ok(worstOff(pts, road, 150) <= 0.3, "non-finite: continued at the grade")
  -- no height at all (the fake world's z 0 road): nothing changes
  pts, free = heightsLine(10, 300, function() return 0 end)
  SNAP.heights(pts, free)
  T.eq(worstOff(pts, function() return 0 end), 0)
end)

-- The same through GE: a line window (Earth's line 15 m beside the loaded
-- graph's road: not snapped) on a road at z 10 with a deck's two points 8 m up
-- (y 300, 315) and Earth's heights 0 from y 450 on; and the path event's
-- lanes_n (a line window has no lane counts).
T.test("GE line window: a deck's points and a z 0 tail -> the window at the road's height; lanes_n logged", function()
  local R = require("fake_rays")
  local world = R.newWorld({ground = function() return 10 end})
  local game = newGame({segments = {{len = 700}}, links = true, car = {x = -15, y = 0, world = world}})
  local pts = H.lineRoute(game, game.names, {off = function() return 15 end, noise = 0})()
  for _, e in ipairs(pts) do
    local y = e.pos.y
    if abs(y - 300) < 1 or abs(y - 315) < 1 then e.pos = W.vec3(e.pos.x, y, 18) end
    if y > 450 then e.pos = W.vec3(e.pos.x, y, 0) end
  end
  W.setGpsRoute(game, pts)
  main(game).setObstacles(false, true)
  local p0, nSent = #events(game, "path"), #game.sent
  startOwn(game)
  local worst, n = 0, 0
  for _ = 1, 90 do
    step(game)
    for _, c in ipairs(H.sentCmds(game, "setPath", nSent + 1)) do
      for _, q in ipairs(H.parsePts(c.code)) do worst, n = max(worst, abs(q.z - 10)), n + 1 end
    end
    nSent = #game.sent
  end
  local evs, kinds, lanesN = events(game, "path"), {}, true
  for i = p0 + 1, #evs do
    kinds[tostring(evs[i].rec.route_kind)] = true
    if evs[i].rec.lanes_n ~= 0 then lanesN = false end
  end
  print(string.format("GE line window: z off the road at most %.2f m (%d points)", worst, n))
  T.ok(#evs > p0 and kinds.line and not kinds.snapped, "line windows: " .. tostring(next(kinds)))
  T.ok(n > 0 and worst <= 0.3, "no deck step, no ramp to 0: " .. worst)
  T.ok(lanesN, "lanes_n = 0 in every line window's path event")
end)

-- Beyond the snapped chain on a road climbing 2 % from z 10 (the graph loaded
-- to y 250), Earth's heights 0 from y 300 on (A2): continued at the grade.
T.test("beyond the snapped chain: Earth's heights 0 (not loaded) -> continued at the grade, not ramped to 0", function()
  local R = require("fake_rays")
  local function road(y) return 10 + 0.02 * y end
  local world = R.newWorld({ground = function(_, y) return road(y) end})
  local game = newGame({segments = {{len = 700}}, links = true, car = {world = world}})
  local pts = H.lineRoute(game, game.names, {off = function() return 1.5 end, noise = 0})()
  for _, e in ipairs(pts) do if e.pos.y > 300 then e.pos = W.vec3(e.pos.x, e.pos.y, 0) end end
  for name, nd in pairs(game.mapNodes) do if nd.pos.y > 250 + 1e-6 then game.mapNodes[name] = nil end end
  for _, nd in pairs(game.mapNodes) do
    for other in pairs(nd.links or {}) do if not game.mapNodes[other] then nd.links[other] = nil end end
  end
  W.setGpsRoute(game, pts)
  main(game).setObstacles(false, true)
  local p0, nSent = #events(game, "path"), #game.sent
  startOwn(game)
  local worst, n = 0, 0
  for _ = 1, 8 * 60 do
    step(game)
    for _, c in ipairs(H.sentCmds(game, "setPath", nSent + 1)) do
      for _, q in ipairs(H.parsePts(c.code)) do
        if q.y > 300 then worst, n = max(worst, abs(q.z - road(q.y))), n + 1 end
      end
    end
    nSent = #game.sent
  end
  local evs, snapped, lanesN = events(game, "path"), false, nil
  for i = p0 + 1, #evs do
    if evs[i].rec.route_kind == "snapped" then snapped = true end
    lanesN = evs[i].rec.lanes_n
  end
  print(string.format("beyond the chain: z 0 tail, off the 2 %% road past y 300 at most %.2f m (%d points); lanes_n %s",
    worst, n, tostring(lanesN)))
  T.ok(snapped, "the line was snapped to the graph (up to its end)")
  T.ok(n > 0 and worst <= 0.5, "continued at the grade: " .. worst)
  T.ok(type(lanesN) == "number" and lanesN > 0, "lanes_n in the path event (the chain's lane counts)")
end)

-- 0.4.3 re-review (Codex): the plain median ignored the local slope and was
-- outvoted at the window's ends, and the fill took a height the clamp changed
-- afterwards. SNAP.heights' points along x (y 0) feed the radar (fearless/
-- obstacle M.scan over the fake rays world) like a window: the hits over 10
-- phases. Before the fix: the 30 % rise's first point 10 -> 14.5 m and 0 hits
-- at the box (80 now); the decks 8 m up and 80 phantom hits at either end; the
-- tail 36.83 m high at 200 m.
local OBS = require("env").newEnv({}).require("fearless/obstacle")
local function obsRng(seed)
  return function() seed = seed * 16807 % 2147483647 return (seed - 1) / 2147483646 end
end
local function xLine(step, len, zOf)
  local pts, free = {}, {}
  for i = 0, math.floor(len / step) do pts[#pts + 1] = {x = i * step, y = 0, z = zOf(i * step)} free[#pts] = true end
  return pts, free
end
local function scanHits(world, pts, from, to)
  local R = require("fake_rays")
  local function at(s)
    local z = pts[#pts].z
    for i = 2, #pts do
      if s <= pts[i].x then
        local a, b = pts[i - 1], pts[i]
        z = a.z + (b.z - a.z) * (s - a.x) / (b.x - a.x)
        break
      end
    end
    return {x = s, y = 0, z = z, tx = 1, ty = 0}
  end
  local n = 0
  for i = 0, 9 do
    n = n + #OBS.scan(at, from, to, R.caster(world), {phase = i * 0.5, rng = obsRng(7 + i), surface = {}})
  end
  return n
end
local function xWorst(pts, ref, from)
  local w = 0
  for _, p in ipairs(pts) do if p.x >= (from or -math.huge) then w = max(w, abs(p.z - ref(p.x))) end end
  return w
end

T.test("SNAP.heights: a 30 % rise at 15 m spacing is kept at the window's start, the box on it still hit", function()
  local R = require("fake_rays")
  local road = function(x) return 10 + 0.3 * x end
  local pts, free = xLine(15, 300, road)
  SNAP.heights(pts, free)
  local world = R.newWorld({ground = road})
  R.addBox(world, {min = {x = 6, y = -2, z = road(6) - 1}, max = {x = 8, y = 2, z = road(8) + 1}})
  local err, hits = xWorst(pts, road), scanHits(world, pts, 0, 60)
  print(string.format("SNAP.heights 30 %% rise: first point %.2f m (road 10), off at most %.2f m, box hits %d",
    pts[1].z, err, hits))
  T.ok(err <= 0.3, "the rise kept: " .. err)
  T.ok(hits > 0, "the box is hit")
end)

-- A deck's two points (8 m up) at the window's start or its far end over a road
-- at z 10 at 15 m spacing, a railing-like box on the deck (z 18..19).
local function deckCase(atEnd, carZ)
  local R = require("fake_rays")
  local pts, free = xLine(15, 300, function(x)
    if (not atEnd and x <= 15) or (atEnd and x >= 285) then return 18 end
    return 10
  end)
  if carZ then pts[1].z, free[1] = carZ, false end -- GE's line window: its first point at the car's height
  SNAP.heights(pts, free)
  local world = R.newWorld({ground = function() return 10 end})
  local x0 = atEnd and 270 or -15
  R.addBox(world, {min = {x = x0, y = -8, z = 17.5}, max = {x = x0 + 50, y = 8, z = 18}})
  R.addBox(world, {min = {x = x0 + 20, y = -2, z = 18}, max = {x = x0 + 22, y = 2, z = 19}})
  local from = atEnd and 250 or 0
  return xWorst(pts, function() return 10 end), scanHits(world, pts, from, from + 50)
end

T.test("SNAP.heights: a deck's two points at the window's start (car at road level) or far end -> the road, no phantom", function()
  local errStart, hitsStart = deckCase(false, 10)
  local errEnd, hitsEnd = deckCase(true, nil)
  print(string.format("SNAP.heights deck at the start (car's height trusted): off %.2f m, %d hits; at the far end: "
    .. "off %.2f m, %d hits", errStart, hitsStart, errEnd, hitsEnd))
  T.ok(errStart <= 0.3, "start: the road's height: " .. errStart)
  T.eq(hitsStart, 0, "start: no phantom hits")
  T.ok(errEnd <= 0.3, "far end: the road's height: " .. errEnd)
  T.eq(hitsEnd, 0, "far end: no phantom hits")
end)

-- Trusted (-80, 10), (0, 10), a free point at (10, 18) the rate clamps to 11.5,
-- then Earth's heights 0 to 200 m: the tail continues from the clamped height
-- (the kept heights' grade: flat), not from 18 and not at the clamped point's
-- grade.
T.test("SNAP.heights: a clamped excursion before a z 0 tail -> the tail continues from the clamped height", function()
  local pts, free = {{x = -80, y = 0, z = 10}, {x = 0, y = 0, z = 10}, {x = 10, y = 0, z = 18}}, {false, false, true}
  for x = 20, 200, 10 do pts[#pts + 1] = {x = x, y = 0, z = 0} free[#pts] = true end
  SNAP.heights(pts, free, SNAP.GRADE_MAX)
  local clamped = pts[3].z
  local drift, road = xWorst(pts, function() return clamped end, 20), xWorst(pts, function() return 10 end, 20)
  print(string.format("SNAP.heights clamped excursion + z 0 tail: clamped %.2f m, at 200 m %.2f m, off the clamped "
    .. "height at most %.2f m, off the road %.2f m", clamped, pts[#pts].z, drift, road))
  T.near(clamped, 10 + SNAP.GRADE_MAX * 10, 1e-9, "the excursion clamped")
  T.ok(drift <= 1, "the tail continues from the clamped height: " .. drift)
  T.ok(road <= SNAP.GRADE_MAX * 10 + 1, "the tail within 1 m of the clamped start's offset: " .. road)
end)

-- The window build stays cheap: 300 points at 5 m and 15 m (a deck every 97 m).
T.test("SNAP.heights: 300 points well under 2 ms", function()
  for _, stepM in ipairs({5, 15}) do
    local t0, N = os.clock(), 50
    for _ = 1, N do
      local pts, free = xLine(stepM, 299 * stepM, function(x) return 10 + 2 * math.sin(x / 40) + (x % 97 < 8 and 8 or 0) end)
      SNAP.heights(pts, free)
    end
    local ms = (os.clock() - t0) / N * 1000
    print(string.format("SNAP.heights time: 300 points at %d m: %.3f ms", stepM, ms))
    T.ok(ms < 2, "cheap: " .. ms)
  end
end)

-- Through GE: a line window (Earth's line 15 m beside the loaded graph's road,
-- not snapped) whose points around the car are 8 m up (a deck over the car's
-- road, z 10): the window's first point at the car's height, the deck's points
-- outvoted.
T.test("GE line window: a deck's points at the window's start -> the car's height, no step", function()
  local R = require("fake_rays")
  local world = R.newWorld({ground = function() return 10 end})
  local game = newGame({segments = {{len = 700}}, links = true, car = {x = -15, y = 0, world = world}})
  local pts = H.lineRoute(game, game.names, {off = function() return 15 end, noise = 0})()
  for _, e in ipairs(pts) do
    if e.pos.y <= 20 then e.pos = W.vec3(e.pos.x, e.pos.y, 18) end
  end
  W.setGpsRoute(game, pts)
  main(game).setObstacles(false, true)
  local nSent = #game.sent
  startOwn(game)
  local worst, n, firstSent = 0, 0, nil
  for _ = 1, 30 do
    step(game)
    for _, c in ipairs(H.sentCmds(game, "setPath", nSent + 1)) do
      local qs = H.parsePts(c.code)
      firstSent = firstSent or qs[1]
      for _, q in ipairs(qs) do worst, n = max(worst, abs(q.z - 10)), n + 1 end
    end
    nSent = #game.sent
  end
  print(string.format("GE line window, deck at the start: z off the road at most %.2f m (%d points), first z %s",
    worst, n, firstSent and string.format("%.2f", firstSent.z) or "-"))
  T.ok(n > 0 and worst <= 0.3, "the window at the road (the car's height): " .. worst)
end)

-- 0.4.3 re-review (Codex): the excursion test lowered a real crest (the line
-- through its neighbours cuts below it) and the error carried on to the next
-- points. Only a step steeper than SNAP.EXC_GRADE is corrected now. Before the
-- gate: a 9 m cosine crest at 15 m spacing 19 -> 14.5 m and the box on it 80 ->
-- 0 hits; a 20 % triangular hill at 20 m spacing 26 / 26 / 22 -> 20 / 19.33 /
-- 17.11.
T.test("SNAP.heights: a real 9 m cosine crest at 15 m spacing is kept, the box on it still hit", function()
  local R = require("fake_rays")
  local road = function(x)
    if x > 105 and x < 195 then return 10 + 4.5 * (1 + math.cos(math.pi * (x - 150) / 45)) end
    return 10
  end
  local pts, free = xLine(15, 300, road)
  pts[1].z, free[1] = 10, false -- the trusted start
  SNAP.heights(pts, free)
  local world = R.newWorld({ground = road})
  R.addBox(world, {min = {x = 148, y = -2, z = road(148) - 1}, max = {x = 150, y = 2, z = road(150) + 1}})
  local crest = 0
  for _, p in ipairs(pts) do if p.x == 150 then crest = p.z end end
  local err, hits = xWorst(pts, road), scanHits(world, pts, 100, 160)
  print(string.format("SNAP.heights 9 m cosine crest: crest %.2f m (road 19), off at most %.2f m, box hits %d",
    crest, err, hits))
  T.ok(err <= 0.3, "the crest kept: " .. err)
  T.ok(hits > 0, "the box on the crest is hit")
end)

T.test("SNAP.heights: a real 20 % triangular hill at 20 m spacing is kept at every point", function()
  local road = function(x)
    -- the peak (28 m) between two points: 180, 200 and 220 m at 26 / 26 / 22 m
    if x > 100 and x <= 190 then return 10 + 0.2 * (x - 100) end
    if x > 190 and x < 280 then return 28 - 0.2 * (x - 190) end
    return 10
  end
  local pts, free = xLine(20, 400, road)
  pts[1].z, free[1] = 10, false
  SNAP.heights(pts, free)
  local err = xWorst(pts, road)
  print(string.format("SNAP.heights 20 %% triangular hill: off at most %.2f m", err))
  T.ok(err <= 0.3, "the hill kept: " .. err)
end)

-- 0.4.3 5a: the snap hysteresis (SNAP.MIN_LEN_KEEP while the previous window
-- was snapped) follows every window sent, the start window included, and a
-- new run's start window snaps afresh (not from the previous run's kind).
T.test("snap hysteresis: a start window snaps without the last run's kind, the first update keeps its kind", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  local line = H.lineRoute(game, game.names, {off = function() return 1 end, noise = 0})
  W.setGpsRoute(game, line())
  main(game).setObstacles(false, true)
  local snap = game.genv.package.loaded["fearless/snap"]
  T.ok(type(snap) == "table" and type(snap.snap) == "function", "GE's snap module")
  local orig, calls = snap.snap, {}
  snap.snap = function(out, first, map, opts)
    calls[#calls + 1] = (opts and opts.minLen) or false
    return orig(out, first, map, opts)
  end
  local function run(label)
    local n0, e0 = #calls, #game.events
    startOwn(game)
    for _ = 1, 60 do step(game) end
    local st = events(game, "ai_start_sent", e0 + 1)[1]
    T.eq(st and st.rec.route_kind, "snapped", label .. ": the start window snapped")
    T.eq(calls[n0 + 1], false, label .. ": the start window snapped with the default MIN_LEN")
    T.eq(calls[n0 + 2], SNAP.MIN_LEN_KEEP, label .. ": the first update keeps the start window's kind")
  end
  run("run 1")
  main(game).toggle()
  for _ = 1, 30 do step(game) end
  T.ok(geState(game) ~= "driving", "run 1 released: " .. tostring(geState(game)))
  run("run 2")
end)

-- 0.4.3 5j-B (docs/briefs/v0.4.3-nohw.md, the play test's "line centre why
-- hw_missing"): when the snap fails ("short"), the window is Earth's line with
-- no map node and so no width: the car kept the centre and took the bends
-- slowly. The line's points now take the width of the map road they run
-- along (SNAP.nearWidths); a route leaving the road keeps none; a snapped
-- window is as before. GE's snap is forced to "short" here (the play test's
-- graph disagreed with the route for under MIN_LEN; the fake graph agrees).
local function geSnap(game) return game.genv.package.loaded["fearless/snap"] end

-- A run on Earth's line off(s) m (or `off` m) beside a linked 1500 m road; force: the snap
-- fails "short"; near: replaces SNAP.nearWidths (nil: the real one, counted).
-- Returns the windows' points (parsePts), the path events and nearWidths' calls.
-- opts (optional): setup(game), car as newGame's, edit(entries): changes Earth's
-- route entries before they are set.
local function nearRun(off, force, near, frames, opts)
  opts = opts or {}
  local game = newGame({segments = {{len = 1500}}, links = true, setup = opts.setup, car = opts.car})
  local offFn = type(off) == "function" and off or function() return off end
  local line = H.lineRoute(game, game.names, {off = offFn, noise = 0})
  local entries = line()
  if opts.edit then opts.edit(entries) end
  W.setGpsRoute(game, entries)
  local SN = geSnap(game)
  T.ok(type(SN.nearWidths) == "function", "SNAP.nearWidths exists")
  if force then SN.snap = function() return nil, "short" end end
  local calls, real = 0, SN.nearWidths
  SN.nearWidths = function(...)
    calls = calls + 1
    return (near or real)(...)
  end
  main(game).setObstacles(false, true)
  local cmd0 = #game.sent
  startOwn(game)
  for _ = 1, frames or 240 do step(game) end
  local wins = {}
  for _, c in ipairs(H.sentCmds(game, "setPath", cmd0 + 1)) do wins[#wins + 1] = H.parsePts(c.code) end
  return wins, events(game, "path"), calls, game
end

T.test("GE window: a short-snap line 1 m beside the map road -> the road's width there, r - d (within 5 cm), logged hw_near", function()
  local wins, paths, calls, game = nearRun(1.0, true)
  T.ok(#wins >= 3, "windows sent: " .. #wins)
  T.ok(calls >= #paths - 1 and calls > 0, "nearWidths ran on the short windows: " .. calls)
  for _, e in ipairs(paths) do
    T.eq(e.rec.route_kind, "line", "a line window")
    T.eq(e.rec.snap_why, "short", "short")
    T.ok((e.rec.hw_near or 0) > 0 and e.rec.hw_near == e.rec.hw_n, "every width from the road beside: "
      .. tostring(e.rec.hw_near) .. "/" .. tostring(e.rec.hw_n) .. " of " .. tostring(e.rec.route_n))
  end
  local bad = 0
  for _, pts in ipairs(wins) do
    for _, p in ipairs(pts) do if not (p.hw and abs(p.hw - (H.HW - abs(p.x))) <= 0.05) then bad = bad + 1 end end
  end
  T.eq(bad, 0, "every window point given the road's radius " .. H.HW .. " - its offset (1 m)")
  local missing = 0
  for _, e in ipairs(events(game, "line")) do if e.rec.why == "hw_missing" then missing = missing + 1 end end
  T.eq(missing, 0, "the car never kept the centre for hw_missing")
end)

T.test("GE window: a short-snap line leaving the road (8 m off it after 60 m) -> no width there, as before", function()
  -- the car starts on the road (the line 1.5 m beside it), the line then runs 8 m off
  -- it: beyond the road's radius + NEAR_REACH (3.5 + 1 m)
  local wins, _, calls = nearRun(function(s) return s < 60 and 1.5 or 8 end, true)
  T.ok(#wins >= 3 and calls > 0, "windows sent, nearWidths ran: " .. #wins .. " " .. calls)
  local off, given = 0, 0
  for _, pts in ipairs(wins) do
    for _, p in ipairs(pts) do
      if p.x < -6 then
        off = off + 1
        if p.hw then given = given + 1 end
      end
    end
  end
  T.ok(off > 20, "window points off the road: " .. off)
  T.eq(given, 0, "none of them with a given width")
end)

T.test("GE window: a snapped window is bit for bit as without nearWidths (never called)", function()
  local winsA, pathsA, callsA = nearRun(1.5, false, nil, 300)
  local winsB = nearRun(1.5, false, function() return 0 end, 300)
  T.eq(callsA, 0, "nearWidths never called while snapped")
  for _, e in ipairs(pathsA) do T.eq(e.rec.route_kind, "snapped", "snapped") end
  T.eq(#winsA, #winsB, "as many windows")
  local diff = 0
  for i = 1, math.min(#winsA, #winsB) do
    local a, b = winsA[i], winsB[i]
    if #a ~= #b then diff = diff + 1 else
      for k = 1, #a do
        local p, q = a[k], b[k]
        if p.x ~= q.x or p.y ~= q.y or p.z ~= q.z or p.hw ~= q.hw then diff = diff + 1 end
      end
    end
  end
  T.eq(diff, 0, "identical windows")
end)

-- 0.4.3 5j-B review round 1 (1): BeamNG keeps an edge on one of its nodes
-- only (map.lua convertToSingleSided: nodes[outNode].links[inNode]), and
-- findBestRoad's pair may come in either order: GE's one-way check must find
-- the edge both ways round, else a one-way road driven the wrong way counts
-- as two-way and gives its width.
local function oneWayGraph(inNorth)
  return function(g)
    local list = {}
    for name, nd in pairs(g.mapNodes) do
      for m, e in pairs(nd.links) do list[#list + 1] = {name, m, e} end
    end
    for _, l in ipairs(list) do -- the track's links: name -> m; keep one side only
      local a, b, e = l[1], l[2], l[3]
      local north = g.mapNodes[a].pos.y > g.mapNodes[b].pos.y and a or b
      local south = north == a and b or a
      e.oneWay, e.inNode = true, inNorth and north or south
      e.outNode = e.inNode == north and south or north
      g.mapNodes[a].links[b] = nil
      g.mapNodes[e.outNode].links[e.inNode] = e
    end
    -- findBestRoad's pair as (inNode, outNode): never the node the edge is kept on first
    local fb = g.genv and g.genv.map and g.genv.map.findBestRoad
    local function swapped(pos, dir)
      local a, b, d = W.findBestRoad(g, pos, dir)
      if a == nil then return nil end
      local ea = g.mapNodes[a] and g.mapNodes[a].links[b]
      if ea then return b, a, d end
      return a, b, d
    end
    g.findBestRoadSwapped = swapped
    if fb then g.genv.map.findBestRoad = swapped end
  end
end

T.test("GE window: a short-snap line along a one-way road kept on one node (as BeamNG) -> its own way a width, the wrong way none", function()
  local wins, paths, calls, game = nearRun(1.0, true, nil, 120, {setup = function(g)
    oneWayGraph(true)(g) -- driven south: the route (north) is the wrong way
  end})
  if game.genv.map.findBestRoad ~= game.findBestRoadSwapped then game.genv.map.findBestRoad = game.findBestRoadSwapped end
  T.ok(#wins >= 2 and calls > 0, "windows sent, nearWidths ran: " .. #wins .. " " .. calls)
  local given = 0
  for _, e in ipairs(paths) do given = given + (e.rec.hw_near or 0) end
  T.eq(given, 0, "the wrong way: no width from the road")
  local wins2, paths2 = nearRun(1.0, true, nil, 120, {setup = oneWayGraph(false)})
  local near2 = 0
  for _, e in ipairs(paths2) do near2 = near2 + (e.rec.hw_near or 0) end
  T.ok(#wins2 >= 2 and near2 > 0, "its own way (north): widths from the road: " .. near2)
end)

-- 0.4.3 5j-B review round 1 (3): the width lookup runs on the window's final
-- heights (SNAP.heights): a point whose Earth height is a deck's (8 m over
-- the road at 10 m) is put back on the road's level first and keeps its width.
T.test("GE window: a short-snap line point with a deck's Earth height gets the road's width once its height is fixed", function()
  local at = nil
  local R = require("fake_rays")
  local world = R.newWorld({ground = function() return 10 end})
  local wins = nearRun(1.0, true, nil, 60, {car = {world = world}, edit = function(entries)
    local p = entries[6].pos -- 75 m ahead
    at = {x = p.x, y = p.y}
    entries[6].pos = W.vec3(p.x, p.y, p.z + 8)
  end})
  T.ok(#wins >= 1, "a window sent: " .. #wins)
  local hit = nil
  for _, p in ipairs(wins[1]) do
    if abs(p.x - at.x) < 0.05 and abs(p.y - at.y) < 0.05 then hit = p end
  end
  T.ok(hit ~= nil, "the point is in the window")
  T.ok(hit and abs(hit.z - 10) < 0.5, "its height fixed to the road's: " .. tostring(hit and hit.z))
  T.ok(hit and hit.hw and abs(hit.hw - (H.HW - 1.0)) <= 0.05, "and the road's width r - d: " .. tostring(hit and hit.hw))
end)

-- 0.4.3 5j-B review round 1 (4, 7): a point nearWidths found beside no road
-- goes to the car marked (fearless/window HW_NONE_LIT): the car's own fills
-- (fillHoles: a 30 m hole between two given widths) leave it without one.
T.test("GE window: a short-snap line point 8 m off the road goes to the car marked: no borrowed width there", function()
  local game = nil
  local wins, _, calls
  wins, _, calls, game = nearRun(function(s) return (s > 50 and s < 70) and 8 or 1.0 end, true, nil, 60)
  T.ok(#wins >= 1 and calls > 0, "a window sent, nearWidths ran")
  local WIN = game.genv.package.loaded["fearless/window"]
  local cmd = H.sentCmds(game, "setPath")[1]
  local lit = cmd and cmd.code:match('setPath%(%s*"[^"]*"%s*,%s*%d+%s*,%s*(%b{})')
  local flat = {}
  for n in (lit or ""):gmatch("[^,{}%s]+") do flat[#flat + 1] = tonumber(n) end
  local pts = WIN.unpack(flat)
  local off, marked = 0, 0
  for _, p in ipairs(pts) do
    if p.x < -6 then
      off = off + 1
      if p.hwNone then marked = marked + 1 end
    end
  end
  T.ok(off >= 1, "the point off the road is in the window: " .. off)
  T.eq(marked, off, "marked beside no road")
  WIN.fillHoles(pts, WIN.HOLE_MAX)
  local given = 0
  for _, p in ipairs(pts) do if p.x < -6 and p.hw then given = given + 1 end end
  T.eq(given, 0, "the car's hole fill gives it no width")
end)

-- PE 28.11. (the EV's stop 2-3 m before a junction): the GPS planner's path
-- had dropped the car's own segment, its first point was the junction node
-- ~10 m ahead and its first leg ran at 90 deg to the car; the window from it
-- clamped the car to s = 0 and the heading check stopped it (lost_control).
-- windowRoute puts the car's place first (route_head = the distance to the
-- planner's first point). headStart: the route starts at the corner, 10 m
-- ahead of the car (else at the car's node).
local function headRun(headStart)
  local game = newGame({segments = {{len = 150}}, links = true, car = {y = 140}, setup = function(g)
    local corner = g.names[#g.names]
    local prev, route = corner, {}
    route[1] = headStart and corner or nil
    if not headStart then for i = 29, #g.names do route[#route + 1] = g.names[i] end end
    for i = 1, 60 do -- east from the corner, every 5 m
      local name = "e" .. i
      g.mapNodes[name] = {pos = W.vec3(5 * i, 150, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      route[#route + 1] = name
      prev = name
    end
    g.goal = g.mapNodes[prev].pos
    W.setGpsRoute(g, route)
  end})
  local p1 = game.genv.core_groundMarkers.routePlanner.path[1].pos
  main(game).setObstacles(false, true)
  local cmd0, ev0 = #game.sent, #events(game, "path")
  startOwn(game)
  for _ = 1, 30 do step(game) end
  local wins = {}
  for i = cmd0 + 1, #game.sent do
    local c = game.sent[i].code
    if c:find("fearless_vdrive.setPath(", 1, true) or c:find("fearless_vdrive.start(", 1, true) then
      wins[#wins + 1] = H.parsePts(c)
    end
  end
  return wins, events(game, "path", ev0 + 1), p1, game
end

-- The first leg's heading (deg from north, +y) of a window's points: from the
-- first point to the first one at least 2 m from it.
local function firstLegDeg(pts)
  local a = pts[1]
  for i = 2, #pts do
    local dx, dy = pts[i].x - a.x, pts[i].y - a.y
    if sqrt(dx * dx + dy * dy) >= 2 then return math.deg(math.atan2(dx, dy)) end
  end
  return nil
end

T.test("GE window route head: the planner's route starting at a junction 10 m ahead with a 90 deg leg -> the window "
  .. "starts at the car, its first leg along the car's heading; route_head logged; no lost_control", function()
  local wins, paths, p1, game = headRun(true)
  T.ok(abs(p1.y - 150) < 0.01 and abs(p1.x) < 0.01, "the planner's first point is the corner")
  T.ok(#wins >= 2, "windows sent: " .. #wins)
  for k, pts in ipairs(wins) do
    if k > 3 then break end
    local a = pts[1]
    T.ok(a and abs(a.x) < 0.5 and a.y < 147, string.format("window %d starts at the car: (%.2f, %.2f)", k,
      a and a.x or -1, a and a.y or -1))
    local deg = firstLegDeg(pts)
    T.ok(deg and abs(deg) <= 5, string.format("window %d: first leg %.1f deg off the heading", k, deg or 999))
  end
  T.ok(#paths >= 1, "path events")
  local rh = paths[1] and paths[1].rec.route_head
  T.ok(rh and rh >= 8 and rh <= 11, "route_head ~10 m: " .. tostring(rh))
  T.ok(not trail(game):find("lost_control", 1, true), "no lost_control: " .. trail(game))
end)

T.test("GE window route head: a route starting at the car -> unchanged, no route_head", function()
  local wins, paths, p1 = headRun(false)
  T.ok(abs(p1.y - 140) < 0.6, "the planner's first point at the car: " .. p1.y)
  T.ok(#wins >= 2, "windows sent: " .. #wins)
  for _, e in ipairs(paths) do T.eq(e.rec.route_head, nil, "no route_head") end
  local deg = firstLegDeg(wins[1])
  T.ok(deg and abs(deg) <= 5, "first leg along the road: " .. tostring(deg))
end)

T.test("GE window route head: a route starting 30 m ahead of the car -> not joined from the car, off_route as before",
  function()
  local game = newGame({segments = {{len = 150}}, links = true, car = {y = 120}, setup = function(g)
    local route = {}
    for i = 31, #g.names do route[#route + 1] = g.names[i] end
    local prev = g.names[#g.names]
    for i = 1, 20 do
      local name = "e" .. i
      g.mapNodes[name] = {pos = W.vec3(5 * i, 150, 0), radius = H.HW, links = {}}
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      route[#route + 1] = name
      prev = name
    end
    g.goal = g.mapNodes[prev].pos
    W.setGpsRoute(g, route)
  end})
  main(game).setObstacles(false, true)
  main(game).toggle()
  for _ = 1, 60 do step(game) end
  T.ok(trail(game):find("off_route", 1, true) ~= nil, "refused off_route: " .. trail(game))
  for _, e in ipairs(events(game, "path")) do T.eq(e.rec.route_head, nil, "no route_head") end
end)

-- PE fix 1 (Codex): a detached parallel road starting 14 m ahead and 6 m
-- beside the car (within the head's reach and angle) is not reached along the
-- car's own road: no head across the ground between the roads, off_route as
-- before the head.
T.test("GE window route head: a detached parallel road 14 m ahead and 6 m aside -> no head, off_route", function()
  local game = newGame({segments = {{len = 150}}, links = true, car = {y = 120}, setup = function(g)
    local route, prev = {}, nil
    for i = 0, 30 do -- north from (6, 134), every 5 m, linked only to each other
      local name = "p" .. i
      g.mapNodes[name] = {pos = W.vec3(6, 134 + 5 * i, 0), radius = H.HW, links = {}}
      if prev then
        local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
        g.mapNodes[prev].links[name], g.mapNodes[name].links[prev] = e, e
      end
      route[#route + 1] = name
      prev = name
    end
    g.goal = g.mapNodes[prev].pos
    W.setGpsRoute(g, route)
  end})
  local p1 = game.genv.core_groundMarkers.routePlanner.path[1].pos
  T.ok(abs(p1.x - 6) < 0.01 and abs(p1.y - 134) < 0.01, string.format("the planner's first point (%.1f, %.1f)",
    p1.x, p1.y))
  main(game).setObstacles(false, true)
  main(game).toggle()
  for _ = 1, 60 do step(game) end
  T.ok(trail(game):find("off_route", 1, true) ~= nil, "refused off_route: " .. trail(game))
  for _, e in ipairs(events(game, "path")) do T.eq(e.rec.route_head, nil, "no route_head") end
end)

-- Route identity in the log is independent of the driving line above.
do
  local T = require("testlib")
  local E = require("env")
  local H = require("ge_drive")
  local W = require("fake_world")

  local function newGame(fake)
    return H.newGame({setup = function(game)
      if fake then
        rawset(game.genv, "beamngEarth_api", {
          gps = function() return fake.gps end,
          pose = function() return fake.pose end,
        })
      end
    end})
  end

  local function fakeRoute()
    return {
      gps = {lat = 60.1234567, lon = 24.7654321, name = "Goal", remaining = 600, routeVersion = 1},
      pose = {lat = 60, lon = 24, x = 10, y = 20},
    }
  end

  local function routes(game) return H.events(game, "route") end

  local function steps(game, n)
    for _ = 1, n do H.step(game) end
  end

  local function period(game) steps(game, 122) end

  T.test("route: no API or GPS destination produces no row", function()
    local noApi = newGame()
    local noGps = newGame({pose = {lat = 60, lon = 24}})
    period(noApi)
    period(noGps)
    T.eq(#routes(noApi), 0)
    T.eq(#routes(noGps), 0)
  end)

  T.test("route: only a new destination logs again, even across a rebase", function()
    local fake = fakeRoute()
    local game = newGame(fake)
    local row = routes(game)[1].rec
    T.eq(row.why, "first")
    T.eq(row.dest_lat, 60.123457)
    T.eq(row.dest_lon, 24.765432)
    T.eq(row.dest_name, "Goal")
    T.eq(row.start_lat, 60)
    T.eq(row.start_lon, 24)
    T.eq(row.remaining, 600)

    fake.pose.x, fake.pose.y = 10010, -9980
    fake.gps.remaining, fake.gps.routeVersion = 500, 2
    period(game)
    T.eq(#routes(game), 1)

    fake.gps.lat = 60.12355 -- about 10 m; same route version
    period(game)
    T.eq(#routes(game), 1)
    fake.gps.lat = 60.124
    period(game)
    T.eq(#routes(game), 2)
    T.eq(routes(game)[2].rec.why, "dest")

    fake.gps.lat, fake.gps.routeVersion = 60.1241, 3
    period(game)
    T.eq(#routes(game), 3)
    T.eq(routes(game)[3].rec.why, "dest")
  end)

  T.test("route: run start and run reset force rows for the same destination", function()
    local fake = fakeRoute()
    local game = newGame(fake)
    H.main(game).toggle()
    steps(game, 5)
    T.eq(#routes(game), 2)
    T.eq(routes(game)[2].rec.why, "run")
    T.eq(routes(game)[2].rec.drv, "own")

    fake.pose.lat = 60.1 -- Earth still reports the lap's end at reset time.
    W.resetVehicle(game)
    steps(game, 5)
    local stop = H.events(game, "stopped")[1].rec
    T.eq(stop.reason, "reset")
    E.hook(game.genv, "onVehicleResetted", routes(game)[2].rec.veh_id)
    steps(game, 59)
    T.eq(#routes(game), 2, "the reset pose is still pending")

    fake.pose.lat = 60.001
    steps(game, 3)
    T.eq(#routes(game), 3)
    local reset = routes(game)[3].rec
    T.eq(reset.why, "reset")
    T.eq(reset.start_lat, 60.001)
    T.ok(reset.ge_t - stop.ge_t >= 1 and reset.ge_t - stop.ge_t <= 1.12, "waits one second of GE time")
    period(game)
    T.eq(#routes(game), 3, "the vehicle message and GE hook produce one reset row")
  end)

  T.test("route: watch reset forces a row after w_stop", function()
    local game = newGame(fakeRoute())
    rawset(game.genv, "gameplay_traffic", {getState = function() return "on" end})
    H.main(game).toggleWatch()
    steps(game, 5)
    W.resetVehicle(game)
    steps(game, 5)
    local stop = H.events(game, "w_stop")[1]
    T.eq(stop.rec.why, "reset")
    T.eq(#routes(game), 1)
    steps(game, 62)
    T.eq(#routes(game), 2)
    T.eq(routes(game)[2].rec.why, "reset")
  end)

  T.test("route: the player reset hook also covers manual driving without a watch", function()
    local fake = fakeRoute()
    local game = newGame(fake)
    local vid = routes(game)[1].rec.veh_id
    T.ok(vid ~= nil)
    E.hook(game.genv, "onVehicleResetted", vid + 1)
    period(game)
    T.eq(#routes(game), 1)
    E.hook(game.genv, "onVehicleResetted", vid)
    steps(game, 59)
    T.eq(#routes(game), 1)
    fake.pose.lat = 60.002
    steps(game, 3)
    T.eq(#routes(game), 2)
    T.eq(routes(game)[2].rec.why, "reset")
    T.eq(routes(game)[2].rec.start_lat, 60.002)
  end)

  T.test("route: reopening the log clears the last destination and pending reset", function()
    local game = newGame(fakeRoute())
    E.hook(game.genv, "onVehicleResetted", routes(game)[1].rec.veh_id)
    E.hook(game.genv, "onClientStartMission")
    steps(game, 1)
    T.eq(#routes(game), 2)
    T.eq(routes(game)[2].rec.why, "first")
    period(game)
    T.eq(#routes(game), 2)
  end)

  T.test("route: errors in GPS or pose are ignored and the poll recovers", function()
    local fake = fakeRoute()
    fake.gps = nil
    local game = newGame(fake)
    local api = rawget(game.genv, "beamngEarth_api")
    local gps, pose = api.gps, api.pose
    local function fail() error("unavailable") end
    api.gps = fail
    period(game)
    T.eq(#routes(game), 0)
    fake.gps = fakeRoute().gps
    api.gps, api.pose = gps, fail
    period(game)
    T.eq(#routes(game), 0)
    api.pose = pose
    period(game)
    T.eq(#routes(game), 1)
  end)
end

-- q110: on a road, stay on the road ------------------------------------------------------
do
  local FE = require("fake_earth")

  -- The road of the 534 m leg's case: 100 m north to (0, 0) and on, then a right bend of
  -- radius R about (R, 100), the straight chord from (0, 0) across its inside.
  local R = 600
  local function roadAt(s)
    if s <= 100 then return 0, s, 0, 1 end
    local a = (s - 100) / R
    return R - R * math.cos(a), 100 + R * math.sin(a), math.sin(a), math.cos(a)
  end
  local function offBend(x, y)
    if y < 100 then return abs(x) end
    return abs(sqrt((x - R) ^ 2 + (y - 100) ^ 2) - R)
  end
  -- off(x, y): distance from the paved road's centre; hw its half width
  local function terrain(g, off, hw, z)
    local tb = {getMaterialIdxWs = function(_, p) return off(p.x, p.y) <= hw and 1 or 0 end,
      getMaterial = function() return nil end,
      getMaterialName = function(_, i) return i == 1 and "ASPHALT_OLD" or "GRASS" end}
    rawset(g.genv, "scenetree", {findClassObjects = function() return {"tb"} end, findObject = function() return tb end})
    rawset(g.genv, "core_terrain", {getTerrainHeight = function() return z end})
  end
  local function worstGap(a, b, x, y, reach)
    local worst = 0
    for _, p in ipairs(a) do
      local far = sqrt((p.x - x) ^ 2 + (p.y - y) ^ 2)
      if far <= reach then
        local best = math.huge
        for i = 1, #b - 1 do
          local ax, ay, dx, dy = b[i].x, b[i].y, b[i + 1].x - b[i].x, b[i + 1].y - b[i].y
          local t = max(0, min(1, ((p.x - ax) * dx + (p.y - ay) * dy) / max(dx * dx + dy * dy, 1e-9)))
          best = min(best, sqrt((ax + dx * t - p.x) ^ 2 + (ay + dy * t - p.y) ^ 2))
        end
        worst = max(worst, best)
      end
    end
    return worst
  end

  -- paved: the road's surface is in the terrain; side: Earth's line this far right of it
  local function bendRun(paved, side)
    local pl = {}
    for s = -100, 1000, 20 do
      local x, y, ux, uy = roadAt(s)
      pl[#pl + 1] = {x + uy * side, y - ux * side}
    end
    local e = FE.new()
    FE.setRoute(e, pl)
    local game = newGame({segments = {{len = 20}}, links = true, setup = function(g)
      rawset(g.genv, "beamngEarth_api", e.api)
      if paved then terrain(g, offBend, 3.2, 0.01) end
      for k in pairs(g.mapNodes) do g.mapNodes[k] = nil end
      local fx, fy = roadAt(600)
      g.mapNodes.n1 = {pos = W.vec3(0, 0, 0), radius = 3, links = {}}
      g.mapNodes.n2 = {pos = W.vec3(fx, fy, 0), radius = 3, links = {}}
      local l = {drivability = 1, oneWay = false, inNode = "n1", outNode = "n2"}
      g.mapNodes.n1.links.n2, g.mapNodes.n2.links.n1 = l, l
      W.setGpsRoute(g, {"n1", "n2"})
    end})
    -- the game replans to the same leg all the time, from the car
    local fx, fy = roadAt(600)
    local function replan()
      W.setGpsRoute(game, {{pos = W.vec3(0, 0, 0)}, {pos = W.vec3(fx, fy, 0), wp = "n2", distToTarget = 5000}})
    end
    replan()
    main(game).setObstacles(false, true)
    local cmd0 = #game.sent
    startOwn(game)
    local worst, places, seen = 0, {}, 0
    for _ = 1, 60 * 18 do
      replan()
      step(game)
      worst = max(worst, offBend(game.car.x, game.car.y))
      local n = #H.sentCmds(game, "setPath", cmd0 + 1)
      if n > seen then seen, places[n] = n, {game.car.x, game.car.y} end
      if geState(game) ~= "driving" then break end
    end
    local wins = {}
    for i, c in ipairs(H.sentCmds(game, "setPath", cmd0 + 1)) do wins[i] = H.parsePts(c.code) end
    return game, worst, wins, places
  end

  T.test("q110 GE: a 534 m leg across the country -> the car follows the sensed road, the same line in every window", function()
    local game, worst, wins, places = bendRun(true, 2.5)
    T.eq(geState(game), "driving", "still driving; " .. trail(game))
    T.ok(game.car.x > 60, "well into the bend: " .. game.car.x)
    T.ok(worst < 3, "the car never left the road: " .. worst)
    local evs, look, ms = events(game, "path"), 0, 0
    for _, ev in ipairs(evs) do
      local r = ev.rec
      T.ok((r.route_fix or 0) > 10 and r.route_kind == "fixed", "repaired: " .. tostring(r.route_kind))
      T.ok((r.fix_w or 0) > 5, "centred: " .. tostring(r.fix_w))
      look, ms = max(look, r.fix_look or 0), max(ms, r.route_ms or 0)
    end
    T.ok(look <= 500, "lookups a window: " .. look)
    local gap, line = 0, 0
    for i = 2, #wins do
      local p = places[i]
      if p then
        local ahead = {} -- (without the window's back part, straight back from the car)
        for k = 2, #wins[i] do ahead[k - 1] = wins[i][k] end
        gap = max(gap, worstGap(ahead, wins[i - 1], p[1], p[2], i > 4 and 150 or 60))
        for _, q in ipairs(wins[i]) do
          if sqrt((q.x - p[1]) ^ 2 + (q.y - p[2]) ^ 2) < 80 and q.y > 0 then line = max(line, offBend(q.x, q.y)) end
        end
      end
    end
    print(string.format("q110 repaired windows: %d, max %d lookups, route %.2f ms max (fake map), window to window %.3f m,"
      .. " line off the road's centre %.2f m, car %.2f m", #wins, look, ms, gap, line, worst))
    T.ok(gap < 0.05, "no jitter between windows: " .. gap)
    T.ok(line < 0.6, "the line is the road's centre: " .. line)
  end)

  T.test("q110 GE: the same leg without paved material -> Earth's own line, no stop", function()
    local game, worst = bendRun(false, 1)
    T.eq(geState(game), "driving", "still driving; " .. trail(game))
    T.ok(game.car.x > 60 and worst < 3.5, "along the road: " .. worst)
    T.eq(events(game, "path")[3].rec.fix_w, 0, "nothing centred")
  end)

  T.test("q110 GE: a repaired route running to Earth's end -> the window ends at the goal", function()
    local e = FE.new()
    FE.setRoute(e, {{0, -100}, {0, 247}})
    local game = newGame({segments = {{len = 600}}, setup = function(g) rawset(g.genv, "beamngEarth_api", e.api) end})
    W.setGpsRoute(game, {{pos = W.vec3(12, 0, 0)}, {pos = W.vec3(12, 30, 0)}, {pos = W.vec3(12, 60, 0)},
      {pos = W.vec3(90, 120, 0), distToTarget = 900}})
    startOwn(game)
    local r = events(game, "ai_start_sent")[1].rec
    T.eq(r.fix_why, "aside", "why")
    T.ok(r.goal_dist and abs(r.goal_dist - 257) < 2, "goal_dist: " .. tostring(r.goal_dist))
  end)

  -- The car on a 2 km road; after `at` frames the local path hops to a road `hop` m to the
  -- right for `frames` frames, then back. opts.route: Earth's line along the car's road.
  local function hopRun(opts)
    local e = FE.new()
    if opts.route then FE.setRoute(e, {{0, -100}, {0, 4000}}) end
    local game = newGame({segments = {{len = 2000}}, links = true, setup = function(g)
      if not opts.noApi then rawset(g.genv, "beamngEarth_api", e.api) end
      for i = 0, 150 do
        g.mapNodes["h" .. i] = {pos = W.vec3(opts.hop or 10, 15 * i, 0), radius = 2.4, links = {}}
      end
    end})
    if opts.init then opts.init(game) end
    main(game).setObstacles(false, true)
    startOwn(game)
    for _ = 1, 60 * 8 do step(game) end
    if opts.before then opts.before(game, e) end
    local ev0, t0 = #events(game, "path"), game.t
    for _ = 1, opts.frames do
      local list, i0 = {}, math.floor(game.car.y / 15)
      for i = i0, i0 + 50 do list[#list + 1] = {pos = W.vec3(opts.hop or 10, 15 * i, 0), wp = "h" .. i} end
      list[#list].distToTarget = opts.noApi and 0 or 5000
      W.setGpsRoute(game, list)
      step(game)
      if geState(game) ~= "driving" then break end
    end
    local tHop = game.t - t0
    local out = {}
    for i, ev in ipairs(events(game, "path")) do if i > ev0 then out[#out + 1] = ev.rec end end
    if opts.back then
      W.setGpsRoute(game, game.names)
      for _ = 1, 120 do step(game) end
    end
    return game, out, tHop
  end

  T.test("q110 GE: the local path hops to a road 10 m aside, Earth's route goes on -> repaired, the car drives on", function()
    local game, recs = hopRun({route = true, frames = 240, back = true})
    T.eq(geState(game), "driving", "no off_road; " .. trail(game))
    T.ok(abs(game.car.x) < 2.5, "on its road: " .. game.car.x)
    T.ok(#recs >= 6, "windows: " .. #recs)
    for i = 2, #recs do T.ok(recs[i].fix_why == "aside" and not recs[i].route_hold, "repaired, not held") end
    local whys = {}
    for _, d in ipairs(events(game, "win_dump")) do whys[d.rec.why or ""] = true end
    T.ok(whys.fix and whys.fix_end, "the repair's start and end are dumped")
  end)

  T.test("q110 GE: a repaired stretch between one-way nodes is marked: its lanes stay unknown", function()
    local game = hopRun({route = true, frames = 1})
    local y, out = game.car.y, {}
    for i, q in ipairs({{0, 0}, {0, 15}, {0, 30}, {60, 150}, {0, 300}, {0, 330}, {0, 360}}) do
      out[i] = {x = q[1], y = y + q[2], z = 0, hw = 3, lf = 2, lb = 0}
    end
    local res, _, info = main(game).fix.route(out, {}, 300, game.gveh)
    T.ok(info.fixed and info.rejoin == 5 and info.first == 4, "repaired: " .. tostring(info.reason))
    for i, p in ipairs(res) do
      local run = i >= info.first - 1 and i <= info.last
      T.ok((p.laneNone == true) == run and (p.lf == nil) == run, "point " .. i)
    end
  end)

  T.test("q110 GE: the same hop without Earth's route -> the last route is held; back as soon as the path is", function()
    local game, recs = hopRun({frames = 180, back = true})
    T.eq(geState(game), "driving", "no off_road; " .. trail(game))
    T.ok(abs(game.car.x) < 2.5, "on its road: " .. game.car.x)
    for i = 2, #recs do
      local h = recs[i].route_hold
      T.ok(h and h.why == "aside" and h.d > 6 and h.t <= 8, "held")
    end
    local evs = events(game, "path")
    T.eq(evs[#evs].rec.route_hold, nil, "the local path again")
  end)

  T.test("q110 GE: a hold ends after 8 s or 100 m before the route's end; then the new path as before", function()
    local game, recs, t = hopRun({frames = 60 * 12})
    local held, after = 0, 0
    for _, r in ipairs(recs) do
      if r.route_hold then
        T.eq(after, 0, "no second hold")
        held = held + 1
      elseif held > 0 then
        after = after + 1
      end
    end
    T.ok(held >= 4 and t <= 9.5, string.format("held %d windows, ended after %.1f s", held, t))
    T.ok(after >= 1 or geState(game) ~= "driving", "the hopped path was sent")
  end)

  T.test("q110 GE: a new destination or a car put elsewhere -> no hold", function()
    local _, recs = hopRun({frames = 40, before = function(_, e) e.routeVersion = e.routeVersion + 1 end})
    for _, r in ipairs(recs) do T.eq(r.route_hold, nil, "a new destination is taken at once") end
    T.ok(#recs >= 1, "windows")
    local _, recs2 = hopRun({frames = 40, before = function(g) main(g).onVehicleResetted(W.VEH_ID) end})
    T.ok(#recs2 >= 1 and recs2[1].route_hold == nil, "after a reset")
  end)

  T.test("q110 GE: a map without Earth -> every command as without the repair and the hold", function()
    local function cmds(init)
      local out = {}
      local game = hopRun({noApi = true, frames = 60, hop = 5, init = init})
      for _, c in ipairs(game.sent) do
        -- (the run id and the window's seq are the clock's)
        if c.code:find("pts = ", 1, true) then
          out[#out + 1] = c.code:match("pts = .*")
        elseif c.code:find("setPath(", 1, true) then
          out[#out + 1] = c.code:match("setPath%b()"):gsub('^setPath%(.-, %d+, ', "")
        end
      end
      return out, game
    end
    local real, game = cmds()
    local plain = cmds(function(g)
      main(g).fix.route = function(o, w) return o, w, {fixed = false} end
      main(g).routeHold = function(w) return w end
    end)
    T.eq(#real, #plain, "the same windows")
    for i = 1, #real do T.ok(real[i] == plain[i] and #real[i] > 50, "command " .. i .. " byte for byte") end
    for _, ev in ipairs(events(game, "path")) do
      T.ok(ev.rec.route_fix == nil and ev.rec.route_hold == nil, "untouched")
    end
    local M0 = main(game)
    T.ok(#real > 10, "windows: " .. #real)
    local same, w2 = {}, {}
    local o, w, info = M0.fix.route(same, w2, 300, game.gveh)
    T.ok(o == same and w == w2 and info.reason == "no_api", "the route's own tables")
    local win = {pts = {{x = 0, y = 0, z = 0}, {x = 0, y = 50, z = 0}}}
    T.ok(M0.routeHold(win, game.gveh) == win, "the window itself")
  end)
end
