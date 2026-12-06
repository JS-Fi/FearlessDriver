local T = require("testlib")
local H = require("ge_drive")
local FT = require("fake_traffic")
local FC = require("fake_car")

local function straight(hw, speed, lanes)
  return H.newGame({segments = {{len = 1500}}, car = {speed = speed}, setup = function(game)
    for i, name in ipairs(game.names) do
      local node, nextName = game.mapNodes[name], game.names[i + 1]
      node.radius = hw
      if nextName then
        local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = name, outNode = nextName}
        node.links[nextName], game.mapNodes[nextName].links[name] = edge, edge
      end
    end
    if not lanes then game.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
  end})
end

local function route(game, reverse)
  local pts = {}
  for i = 1, #game.names do
    local node = game.mapNodes[game.names[reverse and #game.names + 1 - i or i]].pos
    pts[i] = {node.x, node.y, node.z}
  end
  return pts
end

local function start(game, p, parameterDraw)
  local calls = 0
  rawset(game.venv, "exploreTestRng", function()
    calls = calls + 1
    return calls % 2 == 1 and 0.25 or parameterDraw
  end)
  local queue = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    local option = p and ("explore = {p = " .. p .. "}, ") or ""
    return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", rng = exploreTestRng, ' .. option)))
  end
  H.startOwn(game)
  return function() return calls end
end

local function record(game, event, predicate)
  for _, e in ipairs(H.events(game, event)) do
    if predicate(e.rec) then return e.rec end
  end
end

local function passFixture(p, conflict, ray)
  local game = straight(3.5, 20, "-+")
  local cars = {{id = 601, path = route(game), s0 = 80, speed = 15, offset = 1.75, len = 4.5, wid = 1.9}}
  if conflict then
    cars[2] = {id = 602, path = route(game, true), s0 = 1150, speed = 18, offset = 1.75, len = 4.5, wid = 1.9}
  end
  FT.install(game, cars)
  local calls = start(game, p, 0)
  local V = H.vown(game).debugVeh()
  V.STYLE.fearless.sightTrust = false
  if ray then
    V.ray = function(_, ay, _, _, by)
      if by - ay > 260 then return true, 10 end
      return false
    end
  else
    V.sightScan = function() return 260 end
  end
  local started, refused
  while game.t < 14 do
    H.step(game)
    started = record(game, "pass", function(r) return r.phase == "start" end)
    refused = record(game, "pass", function(r) return r.why == "oncoming" and r.car == 602 end)
    if started or refused then break end
  end
  return game, started, refused, calls()
end

T.test("vown explore: a sight-refused pass starts with one stable draw only when exploring", function()
  for _, setting in ipairs({{false, nil, 0}, {0, false, 1}, {1, 0.5, 2}}) do
    local p, expected, draws = setting[1], setting[2], setting[3]
    local game, started, _, calls = passFixture(p)
    T.eq(calls, draws, "draw count across observations and probe retries")
    if p == 1 then
      T.ok(started, "the pass started with scaled sight")
      T.eq(started.explore.k, expected)
      T.eq(started.explore.u, 0.25)
    else
      T.eq(started, nil, "the rule still refuses the pass")
      T.ok(record(game, "pass", function(r) return r.why == "sight" end), "refused for sight")
    end
    local decisions = H.events(game, "dec")
    T.ok(#decisions > 0, "pass decisions logged")
    for _, e in ipairs(decisions) do
      local explore = e.rec.explore
      if p == 1 then T.eq(explore.k, expected) else T.eq(explore, expected) end
    end
  end
end)

T.test("vown explore: a tracked conflicting oncoming car still vetoes acceptance", function()
  local _, started, refused = passFixture(1, true)
  T.eq(started, nil, "no pass into tracked traffic")
  T.ok(refused, "the reserve check refused the conflicting car")
end)

T.test("vown explore: a static ray hit before the divider still vetoes the pass", function()
  local game, started = passFixture(1, false, true)
  T.eq(started, nil, "no pass over the divider behind a ray hit")
  T.ok(record(game, "pass", function(r) return r.why == "sight" and r.blk == "ray" end), "ray block logged")
end)

T.test("vown explore: a marginal narrow meeting drives past slowly with the same draw on each log", function()
  local game = straight(2.3, 22)
  game.venv.obj.getInitialWidth = function() return 2.13 end
  local car = {id = 603, path = route(game, true), s0 = 1300, speed = 3, offset = -1.3, len = 4.6, wid = 2.04}
  local traffic = FT.install(game, {car}, {rhd = true})
  local calls = start(game, 1, 0.9)
  local V = H.vown(game).debugVeh()
  V.STYLE.fearless.narrowSpare = 0.425
  local met
  while game.t < 26 do
    H.step(game)
    local other = FT.boxes(traffic)[car.id]
    if other and game.car.y >= other.y then met = FC.speed(game.car); break end
  end
  local slow = record(game, "narrow_stop", function(r) return r.phase == "slow" end)
  T.ok(slow, "a narrow slow pass was logged")
  T.ok(met and met > 0.3 and met <= 13, "drove past at the slow cap")
  T.ok(math.abs(slow.explore.m - 0.36) < 1e-6, "width reduction logged")
  local shortfall = slow.need + slow.explore.m - V.NARROW_SLOW_TOL - slow.room
  T.ok(math.abs(shortfall - 0.3) < 0.04, string.format("baseline slow-band shortfall: %.2f m", shortfall))
  T.eq(calls(), 2, "one meeting draw and one reduction draw")
  local dec = record(game, "dec", function(r) return r.kind == "meet" and r.act == "slow" end)
  local cap = record(game, "meet_cap", function(r) return r.cap and r.cap == 11.6 end)
  T.ok(dec and dec.explore.m == slow.explore.m, "meeting decision carries the same draw")
  T.ok(cap and cap.explore.m == slow.explore.m, "meeting cap carries the same draw and speed increase")
end)

T.test("vown explore q86: a stale meeting opens no record for the respawned car", function()
  local game = straight(2.3, 10)
  start(game, 1, 0.9)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  local c, k = {send = function() end}, {speed = 10}
  local id = 604
  st.traffic = {tracks = {[id] = {id = id, gen = 1}}}
  st.laneMeet = {id = id, gen = 1, class = "oncoming", narrow = true, gap = 30}
  V.meetSampleStep(c, k)
  local old = T.ok(st.meetRecs[id], "the original meeting opened a record")
  st.traffic.tracks[id] = {id = id, gen = 2}
  V.meetSampleStep(c, k)
  T.eq(st.meetRecs[id], old, "the old meeting did not open a record for the new car")
  st.laneMeet.gen = 2
  V.meetSampleStep(c, k)
  local fresh = T.ok(st.meetRecs[id], "the refreshed meeting opened a record")
  T.eq(fresh.gen, 2, "record belongs to the new generation")
  T.ok(fresh.did ~= old.did, "the refreshed meeting has its own decision")
end)
