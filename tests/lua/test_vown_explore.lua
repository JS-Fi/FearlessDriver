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

local function start(game, p, parameterDraw, flexDraw)
  local calls = 0
  rawset(game.venv, "exploreTestRng", function()
    calls = calls + 1
    if calls == 1 then return 0.25 end
    if calls == 2 and p and p > 0.25 then return parameterDraw end
    return flexDraw or 0.9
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

local function passFixture(p, conflict, ray, flexDraw, setup, paramDraw)
  local game = straight(3.5, 20, "-+")
  local cars = {{id = 601, path = route(game), s0 = 80, speed = 15, offset = 1.75, len = 4.5, wid = 1.9}}
  if conflict then
    cars[2] = {id = 602, path = route(game, true), s0 = 1150, speed = 18, offset = 1.75, len = 4.5, wid = 1.9}
  end
  FT.install(game, cars)
  local calls = start(game, p, paramDraw or 0, flexDraw)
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
  if setup then setup(V, H.vown(game).debugState()) end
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
  for _, setting in ipairs({{false, nil, 0}, {0, false, 2}, {1, 0.6, 3}}) do
    local p, expected, draws = setting[1], setting[2], setting[3]
    local game, started, _, calls = passFixture(p, nil, nil, nil, nil, 0.9)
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

T.test("vown explore (q109): fixed pass length shares and one draw per lead generation", function()
  local game = straight(3.5, 20, "-+")
  start(game, 1, 0.6)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  local calls = 0
  st.explore.rng = function()
    calls = calls + 1
    if calls == 1 then return 0.25 end
    if calls == 2 then return 0.6 end
    return ((calls - 3) % 60 + 0.5) / 60
  end
  local pass = V.passExplore(601)
  T.eq(pass.u, 0.25)
  T.eq(pass.k, 0.8)
  T.eq(pass.knob, "k")
  T.eq(pass.p, 0.25)
  st.traffic = {tracks = {[601] = {gen = 1}}}
  local counts = {}
  for i = 601, 660 do
    local draw = V.passFlexDraw(i, {10, 35, 60})
    local key = draw.want or "rule"
    counts[key] = (counts[key] or 0) + 1
    T.eq(draw.p, draw.want and 1 / 6 or 0.5)
  end
  T.deepEq(counts, {[10] = 10, [35] = 10, [60] = 10, rule = 30})
  V.passFlexDraw(601, {10})
  T.eq(calls, 62, "returning to the same lead does not draw again")
  st.traffic.tracks[601].gen = 2
  T.eq(V.passFlexDraw(601, {10}), nil, "(q151) a new generation with one fitting length draws nothing")
  T.eq(calls, 62)
  V.passFlexDraw(601, {10, 35})
  T.eq(calls, 63, "a new generation draws again once a choice exists")
end)

T.test("vown explore (q109): 60 m survives the acceptance rebuild and reaches the outcome", function()
  local rebuilt
  local game, started = passFixture(1, false, false, 0.4, function(V, st)
    V.sightScan = function() return 500 end
    V.STYLE.fearless.sightTrust = true
    local accept = V.passAccept
    V.passAccept = function(...)
      local old = st.passPlan
      local ok, why = accept(...)
      if ok and old ~= st.passPlan then rebuilt = st.passPlan end
      return ok, why
    end
  end)
  local flex = {want = 60, p = 1 / 6, fit = {10, 35, 60}, got = 60}
  T.ok(started, "the pass started")
  local decisions = {}
  for _, e in ipairs(H.events(game, "dec")) do
    local r = e.rec
    if r.kind == "pass" then decisions[#decisions + 1] = tostring(r.why) .. "=" .. tostring(r.flex and r.flex.got) end
  end
  T.eq(started.spare, 60, table.concat(decisions, ", "))
  T.ok(rebuilt, "acceptance rebuilt the plan")
  T.eq(rebuilt.long, true)
  T.eq(rebuilt.spare, 60)
  T.deepEq(rebuilt.flex, flex)
  local dec = record(game, "dec", function(r) return r.kind == "pass" and r.act == "start" end)
  T.deepEq(dec.flex, flex)
  local out
  while game.t < 25 and not out do
    H.step(game)
    out = record(game, "dec_out", function(r) return r.did == dec.did end)
  end
  T.ok(out, "the pass has an outcome")
  T.deepEq(out.flex, flex)
end)

T.test("vown explore (q109): a 60 m draw falls back at the window limit and after a refusal", function()
  local game = straight(3.5, 20, "-+")
  H.startOwn(game)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  local plan = {id = 601, vL = 15, sRet = 100, ids = {601}}
  local draw = {gen = V.trackGen(601), want = 60, p = 1 / 6}
  st.explore = {passFlex = {[601] = draw}, p = 0, meetings = {}, rng = function() return 0.9 end}
  local function choose(length)
    st.win = {length = length}
    plan.long = V.passLong(plan, 5, 35) or nil
    V.passFlexPlan(plan, 5, true, 601)
  end
  choose(164.99)
  local fallback = {want = 60, p = 1 / 6, fit = {10, 35}, got = 35, void = "lost"}
  T.deepEq(plan.flex, fallback)
  local events = {}
  local c = {send = function(name, _, row) events[name] = row end}
  V.passDecision(c, {phase = "skip", why = "window", id = 601}, plan, 20)
  T.deepEq(events.dec.flex, fallback, "the wait row logs the rule fallback")
  choose(165)
  T.eq(plan.flex.got, 60, "the exact window limit fits")
  T.eq(V.passLongNo(plan), "pass_long")
  choose(165)
  T.eq(plan.long, nil, "the refusal prevents another long line")
  T.deepEq(plan.flex, {want = 60, p = 1 / 6, fit = {10}, got = 10, void = "lost"})
  V.passDecision(c, {phase = "skip", why = "window", id = 601}, plan, 20)
  T.deepEq(events.dec.flex, plan.flex, "a changed fit is logged with the same wait reason")
  V.passDecisionRunEnd(c)
  T.deepEq(events.dec_out.flex, plan.flex, "a never-started pass also logs the draw in its outcome")
  st.t = st.t + V.PASS_LONG_OFF_T
  local retry = {reason = "sight", attempt = 1}
  st.ev.retries = {[V.PS.id(plan.id)] = retry}
  choose(165)
  T.eq(plan.long, nil, "the odd retry still uses the usual line")
  retry.attempt = 2
  choose(165)
  T.eq(plan.flex.got, 60, "the even retry can use the long line again")
end)

T.test("vown explore (q151): the length is drawn lazily among the lengths that fit, then held", function()
  local game = straight(3.5, 20, "-+")
  H.startOwn(game)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  local calls = 0
  st.explore = {passFlex = {}, rng = function() calls = calls + 1 return 0.3 end}
  local plan = {id = 601, vL = 15, sRet = 100, ids = {601}}
  local function round(length)
    st.win = {length = length}
    plan.long = V.passLong(plan, 5, 35) or nil
    V.passFlexPlan(plan, 5, true, 601)
    return plan.flex
  end
  local first = round(100)
  T.deepEq(first, {fit = {10}, got = 10, void = "no_fit"}, "one length fits: no draw")
  T.eq(calls, 0)
  local second = round(164.99)
  T.eq(calls, 1, "the first round with a choice draws")
  T.deepEq(second, {want = 35, p = 1 / 4, fit = {10, 35}, got = 35})
  local third = round(165)
  T.eq(calls, 1, "held")
  T.deepEq(third, {want = 35, p = 1 / 4, fit = {10, 35, 60}, got = 35})
  local lost = round(100)
  T.deepEq(lost, {want = 35, p = 1 / 4, fit = {10}, got = 10, void = "lost"}, "a held want that no longer fits")
  T.eq(calls, 1)
  plan.long = nil
  V.passFlexPlan(plan, 5, false, 601, nil, "gap")
  T.eq(plan.flex.freeWhy, "gap", "a gap pass's row carries why it is not free")
  T.eq(plan.flex.got, 10)
end)

T.test("vown explore (q151): the oncoming car's timed meeting beyond the line frees the long spare", function()
  local game = straight(3.5, 20, "-+")
  H.startOwn(game)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  st.dims = {front = 2, rear = 2}
  st.t = 100
  st.traffic = {tracks = {[900] = {class = "oncoming", t = 100}}}
  local car = {s = 1000, v = 20, hl = 2.25}
  V.passCar = function(id) return id == 900 and car or nil end
  local p = {s = 0, sRet = 100, tPass = 5, ramp = 20, vEnd = 25}
  T.ok(V.passOncFar(p, 5, 60, 20), "a car 1000 m ahead meets the car far beyond the 60 m line")
  car.s = 200
  T.ok(not V.passOncFar(p, 5, 10, 20), "a car 200 m ahead meets it before the line's end")
  car.s = 1000
  p.tPass = 40
  T.ok(not V.passOncFar(p, 5, 10, 20), "a slow return (the profile's late tPass) is not far")
  p.tPass = 5
  p.vEnd = nil
  T.ok(not V.passOncFar(p, 5, 10, 20), "a plan without its timing is not far")
  p.vEnd = 25
  st.traffic.tracks[900].t = 99.5
  T.ok(not V.passOncFar(p, 5, 10, 20), "a stale track is not far")
  st.traffic.tracks[900].t = 99.8
  car.s = 700
  T.ok(V.passOncFar(p, 5, 10, 20), "a fresh enough track is used")
  st.traffic.tracks[900].velBad = true
  T.ok(not V.passOncFar(p, 5, 10, 20), "an unreliable velocity is not far")
  st.traffic.tracks[900].velBad = nil
  car.s = -1
  T.ok(not V.passOncFar(p, 5, 10, 20), "a car beside the own car is not far")
  car.s = -10
  T.ok(not V.passOncFar(p, 5, 10, 20), "no car ahead found: not far")
  st.traffic.tracks[901] = {class = "oncoming", t = 100}
  local far = {s = 1000, v = 20, hl = 2.25}
  V.passCar = function(id) return id == 900 and car or far end
  T.ok(V.passOncFar(p, 5, 10, 20), "a car fully behind is skipped, the far one decides")
  st.traffic.tracks[900].t = 90
  T.ok(V.passOncFar(p, 5, 10, 20), "a car fully behind with an old track is skipped too")
  st.traffic.tracks[900].t = 100
  st.traffic.tracks[901] = nil
  V.passCar = function() return car end
  car.s = 1000
  st.traffic.tracks[900].class = "lead"
  T.ok(not V.passOncFar(p, 5, 10, 20), "no oncoming car found is not far")
end)

T.test("vown explore (q151): free fails with its reason in the flex row", function()
  local function whyOf(game)
    local why
    for _, e in ipairs(H.events(game, "dec")) do
      local f = e.rec.kind == "pass" and e.rec.flex
      if f and f.freeWhy then why = f.freeWhy end
    end
    return why
  end
  local near = straight(3.5, 20, "-+")
  FT.install(near, {{id = 601, path = route(near), s0 = 80, speed = 15, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 602, path = route(near, true), s0 = 1150, speed = 18, offset = 1.75, len = 4.5, wid = 1.9}})
  start(near, 1, 0, 0.9)
  H.vown(near).debugVeh().sightScan = function() return 500 end
  for _ = 1, 400 do H.step(near) if whyOf(near) then break end end
  T.eq(whyOf(near), "onc", "an oncoming car 350 m ahead meets the own car inside the line")
  -- two cars 28 m apart at 11 m/s: the group pass keeps its gap returns in alts; a gap return's own row says "gap"
  local gap = straight(3.5, 20, "-+")
  FT.install(gap, {{id = 601, path = route(gap), s0 = 80, speed = 11, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 603, path = route(gap), s0 = 108, speed = 11, offset = 1.75, len = 4.5, wid = 1.9}})
  start(gap, 1, 0, 0.9)
  H.vown(gap).debugVeh().sightScan = function() return 500 end
  for _ = 1, 400 do H.step(gap) if whyOf(gap) then break end end
  T.eq(whyOf(gap), "alts", "the group pass over a queue with gap returns")
end)

T.test("vown explore (q109): without data mode the pass keeps the rule plan and omits flex", function()
  local function openSight(V)
    V.sightScan = function() return 500 end
    V.STYLE.fearless.sightTrust = true
  end
  local plain, plainPass = passFixture(false, false, false, nil, openSight)
  local rule, rulePass = passFixture(0, false, false, 0.9, openSight)
  T.ok(plainPass, "the rule started a pass")
  T.eq(plainPass.spare, 35)
  T.ok(rulePass, "the data mode rule draw also started")
  for _, key in ipairs({"spare", "s", "sIn", "sEnd", "sRet", "dPass"}) do
    T.eq(plainPass[key], rulePass[key], key)
  end
  local function isStart(r) return r.kind == "pass" and r.act == "start" end
  T.eq(record(plain, "dec", isStart).flex, nil)
  T.deepEq(record(rule, "dec", isStart).flex, {p = 0.5, fit = {10, 35, 60}, got = 35})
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

-- (q109) The meeting draw: u under 1/3 "slow", 1/3..2/3 "go", else the rule's own driving ("off": no data mode).
local ACT_U = {slow = 0.1, go = 0.5, rule = 0.9}

-- One narrow meeting with a car coming at 3 m/s on a road hw wide (narrowSpare spare, the bodies 2.13 and 2.04
-- wide): the own speed where the cars are level, and the first of the narrow_stop "made", meet_sample and meet dec
-- records after it has passed.
local function meeting(act, hw, spare)
  local game = straight(hw, 22)
  game.venv.obj.getInitialWidth = function() return 2.13 end
  local car = {id = 603, path = route(game, true), s0 = 1300, speed = 3, offset = -1.3, len = 4.6, wid = 2.04}
  local traffic = FT.install(game, {car}, {rhd = true})
  if ACT_U[act] then
    rawset(game.venv, "exploreTestRng", function() return ACT_U[act] end)
    local queue = game.gveh.queueLuaCommand
    game.gveh.queueLuaCommand = function(self, code)
      return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", rng = exploreTestRng, explore = {p = 0}, ')))
    end
  end
  H.startOwn(game)
  H.vown(game).debugVeh().STYLE.fearless.narrowSpare = spare
  local met
  while game.t < 40 and not met do
    H.step(game)
    local other = FT.boxes(traffic)[car.id]
    if other and game.car.y >= other.y then met = FC.speed(game.car) end
  end
  local out = {met = met, game = game}
  out.made = record(game, "narrow_stop", function(r) return r.phase == "made" end)
  local stop = game.t + 12
  while game.t < stop and not record(game, "meet_sample", function() return true end) do H.step(game) end
  out.sample = record(game, "meet_sample", function() return true end)
  out.dec = record(game, "dec", function(r) return r.kind == "meet" end)
  return out
end

T.test("vown explore q109: the bodies fit but the rules stop: slow drives through under the cap, go faster", function()
  local rule, slow, go = meeting("rule", 2.3, 0.8), meeting("slow", 2.3, 0.8), meeting("go", 2.3, 0.8)
  T.ok(rule.made and rule.made.room >= 2.13, "the rules make a narrow stop although the bodies fit")
  T.ok(rule.met < 1, "rule stops as before")
  T.ok(not slow.made and not go.made, "no narrow stop under a drawn act")
  T.ok(slow.met > 5 and slow.met <= 13, "slow drives through under the meeting cap: " .. tostring(slow.met))
  T.ok(go.met > slow.met + 3, string.format("go passes faster than slow: %.1f > %.1f", go.met, slow.met))
  T.eq(slow.dec.explore.act, "slow", "the draw is logged with its act")
  T.eq(go.dec.explore.p, 1 / 3, "and its probability")
  T.eq(rule.dec.explore, false, "a rule draw logs false")
  for _, o in ipairs({rule, slow, go}) do
    T.eq(o.dec.rule, "stop", "the rule's act in the dec row")
    T.eq(o.sample.rule, "stop", "and the meeting's most cautious one in the meet_sample")
    T.ok(o.sample.act1 == "go" or o.sample.act1 == "slow" or o.sample.act1 == "stop", "first act")
    T.ok(o.sample.hit ~= true, "no hit (the fake car has no damage reading)")
  end
  T.ok(go.sample.lost < 1, "driven at v0: about no time lost: " .. tostring(go.sample.lost))
  T.ok(slow.sample.lost > go.sample.lost + 0.5, "slowed: more lost: " .. tostring(slow.sample.lost))
  T.ok(rule.sample.lost > slow.sample.lost + 2, "stopped: more still: " .. tostring(rule.sample.lost))
end)

T.test("vown explore q109: the bodies do not fit: every draw stops", function()
  for _, act in ipairs({"rule", "slow", "go"}) do
    local o = meeting(act, 1.9, 0.8)
    T.ok(o.made, act .. " makes a narrow stop")
    T.ok(o.met < 1, act .. " stands: " .. tostring(o.met))
  end
end)

T.test("vown explore q109: outside data mode the driving is the rule's and the explore fields are absent", function()
  local off, rule = meeting("off", 2.3, 0.8), meeting("rule", 2.3, 0.8)
  T.ok(off.made, "stop as the rule")
  T.eq(off.met, rule.met, "the rule draw drives exactly as without data mode")
  T.eq(off.sample.v_min, rule.sample.v_min, "same least speed")
  T.eq(off.sample.explore, nil, "no draw logged")
  T.eq(off.sample.rule, nil, "no rule act logged")
  T.eq(off.dec.rule, nil, "none on the dec row")
  T.ok(off.sample.lost ~= nil, "lost is logged always")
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

-- (q109) hit: the own damage rose by MEET_DMG while the bodies were within MEET_HIT_GAP of THAT car.
T.test("vown explore q109: meet_sample's hit needs the damage rise and the body gap to that car", function()
  local game = straight(2.3, 10)
  H.startOwn(game)
  local st, V = H.vown(game).debugState(), H.vown(game).debugVeh()
  for _, case in ipairs({{y = -1.15, hit = true}, {y = -2.6, hit = false},
    {y = 1.2, x = 5, byaw = math.pi, hit = true}, -- nose to nose: never side by side
    {y = -1.15, early = true, hit = false}}) do
    local sent = {}
    local c = {send = function(name, _, rec) if name == "meet_sample" then sent[#sent + 1] = rec end end}
    local dn, dmg = V.damageNow, 10
    V.damageNow = function() return dmg end
    st.dims, st.path, st.edgeRun, st.meetLane = {front = 3.7, rear = 0.9, halfWidth = 1.065}, nil, nil, nil
    st.meetRecs, st.meetDone, st.sampleT, st.bo, st.narrowSqueeze, st.narrowStop = {}, {}, nil, nil, nil, nil
    st.plan, st.vehBrake, st.meetCap, st.laneSlow, st.t = {lim = "none"}, nil, nil, nil, 300
    local tr = {id = 81, gen = 1, x = 30, y = case.y, byaw = case.byaw, wid = 2.0, len = 5.1, speed = 8, stillFor = 0}
    st.traffic = {tracks = {[81] = tr}}
    st.laneMeet = {id = 81, narrow = true, class = "oncoming", gap = 30}
    local k = {speed = 10, x = 0, y = 1.2, rx = case.byaw and -1.4, ry = case.byaw and 1.2, fx = 1, fy = 0}
    V.meetSampleStep(c, k, {s = 0, hw = 2.6})
    dmg = 10 + 2 * V.MEET_DMG
    if case.early then -- the damage came from something else before the car was near
      st.t = st.t + 0.1
      V.meetSampleStep(c, k, {s = 0, hw = 2.6})
    end
    st.t = st.t + 0.1
    tr.x = case.x or 2
    V.meetSampleStep(c, k, {s = 0, hw = 2.6})
    V.meetSampleFlush(c)
    V.damageNow = dn
    T.eq(sent[1].hit, case.hit, "hit with the car at y " .. case.y)
    T.ok(sent[1].lost >= 0, "lost is never negative")
  end
end)
