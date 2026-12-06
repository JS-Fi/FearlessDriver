local T = require("testlib")
local H = require("ge_drive")
local FT = require("fake_traffic")
local FC = require("fake_car")
local R = require("fake_rays")

local ID, S, LEN, WID = 25826, 60, 4.74, 2.12
local HALF, HALF_LEN = 0.925, 2.3
local function run(speed, scanEdge)
  local world = R.newWorld()
  if scanEdge then
    R.addBox(world, {min = {x = -1.51, y = S - LEN / 2, z = 0},
      max = {x = scanEdge, y = S + LEN / 2, z = 0.75}})
  end
  local game = H.newGame({links = true, car = {x = 1.5, y = 50}, setup = function(g)
    for _, n in pairs(g.mapNodes) do
      n.radius = 4
      for _, edge in pairs(n.links) do edge.lanes = "-+" end
    end
  end})
  FT.install(game, {
    {id = ID, path = {{0, 0}, {0, 600}}, offset = -0.45, s0 = S, len = LEN, wid = WID, speed = speed},
    {id = 25354, path = {{0, 600}, {0, 0}}, offset = 2.46, s0 = 536, len = 4.58, wid = 2.02},
    {id = 25985, path = {{0, 600}, {0, 0}}, offset = 2.01, s0 = 524, len = 5, wid = 1.97},
  })
  local EV = game.venv.require("fearless/evade")
  if scanEdge then
    -- Add a controlled static obstruction to the swept scan only, so the
    -- test exercises the traffic planner and the real ground-probe verdict.
    local PR = game.venv.require("fearless/probe")
    local stepGround, cast = PR.stepGround, R.caster(world)
    PR.stepGround = function(gp, groundCast, budget)
      if gp.phase == "scan" then
        gp.rng = function() return 0 end
        groundCast = cast
      end
      return stepGround(gp, groundCast, budget)
    end
  end
  H.startOwn(game)
  local result = {game = game, dMin = math.huge, dMax = -math.huge, gap = math.huge, stillMax = 0}
  local t0, still = game.t, game.t
  while game.t < t0 + 14 do
    H.step(game)
    local car = game.car
    local x, y = car.x - 0.14 * math.cos(car.th), car.y - 0.14 * math.sin(car.th)
    local dx = HALF_LEN * math.abs(math.cos(car.th)) + HALF * math.abs(math.sin(car.th))
    result.dMin, result.dMax = math.min(result.dMin, x - dx), math.max(result.dMax, x + dx)
    if math.abs(y - (S + speed * game.t)) <= HALF_LEN + LEN / 2 then
      local own = EV.corners(x, y, math.cos(car.th), math.sin(car.th), HALF_LEN, HALF_LEN, HALF)
      local other = EV.corners(-0.45, S + speed * game.t, 0, 1, LEN / 2, LEN / 2, WID / 2)
      local gap = EV.quadGap(own, other)
      if gap < result.gap then result.gap, result.at = gap, string.format("x %.2f y %.2f", x, y) end
    end
    if FC.speed(car) < 0.3 then
      still = still or game.t
      result.stillMax = math.max(result.stillMax, game.t - still)
    else
      still = nil
    end
    local st = H.vown(game).debugState()
    local rec = st and st.ev and st.ev.rec
    if st and st.lead and st.lead.id == ID then result.lead = st.lead.vL end
    if rec and rec.id == "veh:" .. ID then
      result.committed = true
      result.wide = rec.list[#rec.list].wideRight
    end
    if speed == 0 and y - HALF_LEN > S + LEN / 2 then result.past = true break end
  end
  return result
end

local function checkSqueeze(r)
  local limit = r.game.venv.require("fearless/evader").DECIDE_HOLD + 1
  T.ok(r.committed and r.past, "committed and drove past the standing car: " .. H.trail(r.game))
  T.ok(r.stillMax <= limit, string.format("longest stop %.2f s", r.stillMax))
  T.ok(r.gap >= 0.5 and r.gap < math.huge, string.format("minimum side clearance %.2f m at %s", r.gap, r.at or "?"))
  T.ok(r.dMin > 0 and r.dMax <= 4, "body stayed within the own lane")
  io.write(string.format("queue squeeze: %.2f s stopped, %.2f m clearance, body d %.2f to %.2f m\n",
    r.stillMax, r.gap, r.dMin, r.dMax))
end

T.test("vown queue squeeze: pass the stationary intrusion using its tracked width", function()
  local r = run(0, 0.61)
  checkSqueeze(r)
  T.eq(r.wide, nil, "the first line clears the tracked footprint")
end)

T.test("vown queue squeeze: retry a blocked line farther to the right", function()
  local r = run(0, 0.99)
  checkSqueeze(r)
  T.eq(r.wide, true, "the blocked first line triggered a wider probe")
end)

T.test("vown queue squeeze: the same car moving at 3 m/s remains a lead", function()
  local r = run(3)
  T.near(r.lead or -1, 3, 0.1, "followed the moving car")
  T.eq(r.committed, nil, "no evasion")
  T.ok(r.gap == math.huge, "stayed behind the lead")
end)

T.test("vown queue squeeze: blocked lines log one nearest scan hit", function()
  local r = run(0, 1.4)
  T.eq(r.committed, nil, "both lines blocked")
  local hit
  for _, e in ipairs(H.events(r.game, "evade")) do
    local a = e.rec
    if a.id == "veh:" .. ID and a.phase == "reject" and a.reason == "blocked" then hit = a.hit break end
  end
  T.ok(hit, "the blocked reject carries a hit: " .. H.trail(r.game))
  T.ok(hit.s > 8 and hit.s < 12 and hit.lat < 0 and hit.h > 0, "nearest box face ahead and left")
  for _, value in pairs(hit) do
    T.near(value * 100, math.floor(value * 100 + 0.5), 1e-8, "rounded to two decimals")
  end
end)

T.test("vown queue squeeze: a stopped lead's hold uses the same corner gap as selection", function()
  local E = require("env").newEnv({})
  local P, GD = E.require("fearless/path"), E.require("fearless/guard")
  local path = P.build({{x = 0, y = 0, hw = 4}, {x = 100, y = 0, hw = 4}})
  local ego = {s = 0, v = 0, dims = {halfWidth = HALF, front = 3.7, rear = 0.9}}
  local tr = {x = 12, y = -(HALF + WID / 2 + 0.58), z = 0, byaw = math.rad(5),
    class = "stopped", len = LEN, wid = WID, speed = 0}
  local traffic, style = {tracks = {[ID] = tr}}, {sideGap = 0.5}
  local _, lead, _, _, gaps = GD.leadStop(traffic, path, ego, style, nil, {[ID] = true})
  T.eq(lead, ID, "the yawed body's corner still needs a stop")
  T.ok(gaps[ID] < 0.5, "the hold itself sees the corner inside sideGap")
  tr.byaw = 0
  local _, _, _, _, clearGaps = GD.leadStop(traffic, path, ego, style, nil, {[ID] = true})
  T.near(clearGaps[ID], 0.58, 1e-8, "the straight body clears sideGap and can release")
  local _, nextLead = GD.leadStop(traffic, path, ego, style)
  T.eq(nextLead, nil, "the clear car is not selected again after release")
end)
