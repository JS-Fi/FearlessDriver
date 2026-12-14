-- q97 (docs/briefs/q97_model_drives.md): the pass model decides, with weights that say drive = true.
local T = require("testlib")
local E = require("env")
local H = require("ge_drive")
local FT = require("fake_traffic")

local PN = E.newEnv({}).require("fearless/passnet")

local function filled(a) local o = {} for i = 1, 10 do o[i] = a end return o end

-- A model that always says go (or wait), or with gapW only for gap returns (feature 10, gapMode).
local function model(go, drive, gapW)
  local crash = {kind = "const", b = go and -30 or 0}
  if gapW then
    local w = filled(0)
    w[10] = -30
    crash = {kind = "lin", b = 0, w = w}
  end
  local m = {format = 1, mfv = 1, id = "q97", drive = drive, mean = filled(0), sd = filled(1), lo = filled(-9),
    hi = filled(9), heads = {crash = crash, near = {kind = "const", b = -30}, done = {kind = "const", b = 30},
      wait = {kind = "const", b = 2}}, check = {}}
  for i = 1, 3 do
    local x = {v = 10 + i, vL = 10, tPass = 5, sight = 100, needSpawn = 50, gapMode = 0}
    local o = PN.eval(m, x)
    m.check[i] = {x = x, crash = o.crash, near = o.near, done = o.done, wait = o.wait, go = o.go}
  end
  return m
end

local function route(game, reverse)
  local pts = {}
  for i = 1, #game.names do
    local node = game.mapNodes[game.names[reverse and #game.names + 1 - i or i]].pos
    pts[i] = {node.x, node.y, node.z}
  end
  return pts
end

-- A two-way road, the car at 20 m/s behind cars at 15 (o.cars: {s0, speed}). o: weights, sight (the scan's result,
-- nil: the scan's own), ray (a static hit beyond that far), trust (the trust and bold sights on), onc (an oncoming
-- car's s0), explore (data mode's p), u (its first draw), d (its second: 0.9 = the option draw's k 0.6), armU (the arm draw, the third by default: o.armCall), maxS, stop (default: the first start).
local function drive(o)
  local game = H.newGame({segments = {{len = 1500}}, car = {speed = 20}, setup = function(game)
    for i, name in ipairs(game.names) do
      local node, nextName = game.mapNodes[name], game.names[i + 1]
      node.radius = 3.5
      if nextName then
        local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = name, outNode = nextName}
        node.links[nextName], game.mapNodes[nextName].links[name] = edge, edge
      end
    end
  end})
  if o.weights then game.venv.package.loaded["fearless/passnet_weights"] = o.weights end
  local cars = {}
  for i, car in ipairs(o.cars or {{80, 15}}) do
    cars[i] = {id = 600 + i, path = route(game), s0 = car[1], speed = car[2], offset = 1.75, len = 4.5, wid = 1.9}
  end
  if o.onc then
    cars[#cars + 1] = {id = 650, path = route(game, true), s0 = o.onc, speed = 18, offset = 1.75, len = 4.5, wid = 1.9}
  end
  FT.install(game, cars)
  local calls = 0
  rawset(game.venv, "pmTestRng", function()
    calls = calls + 1
    return (calls == (o.armCall or 3) and o.armU) or (calls % 2 == 1 and (o.u or 0.25)) or (calls == 2 and o.d) or 0
  end)
  local queue = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    local option = o.explore and ("explore = {p = " .. o.explore .. "}, ") or ""
    return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", rng = pmTestRng, ' .. option)))
  end
  H.startOwn(game)
  local V = H.vown(game).debugVeh()
  if o.instrument then o.instrument(V) end
  if not o.trust then V.STYLE.fearless.sightTrust = false end
  if o.sight then V.sightScan = function() return o.sight end end
  if o.ray then
    V.ray = function(_, ay, _, _, by)
      if by - ay > o.ray then return true, 10 end
      return false
    end
  end
  local r = {game = game, V = V}
  while game.t < (o.maxS or 14) do
    H.step(game)
    for _, e in ipairs(H.events(game, "pass")) do
      if e.rec.phase == "start" then r.start, r.startT = e.rec, r.startT or game.t end
    end
    local yO = o.onc and 1500 - o.onc - 18 * game.t -- the oncoming car's place (its path is the road from the end)
    if yO and math.abs(game.car.y - yO) < 8 then
      r.meetOff = math.max(r.meetOff or 0, math.abs(game.car.x - 1.75))
    end
    if r.start and not o.full then break end
  end
  r.calls = calls
  r.decs = {}
  for _, e in ipairs(H.events(game, "dec")) do
    if e.rec.kind == "pass" then r.decs[#r.decs + 1] = e.rec end
  end
  r.passnet = H.events(game, "passnet")[1].rec
  return r
end

local function find(list, f)
  for _, x in ipairs(list) do if f(x) then return x end end
end
local function pass(r, f)
  local e = find(H.events(r.game, "pass"), function(x) return f(x.rec) end)
  return e and e.rec
end
local function passnetFields(r)
  local p = r.passnet
  return {on = p.on, id = p.id, chall = p.chall, format = p.format, mode = p.mode, why = p.why}
end
local function trace(r)
  local out = {}
  for _, d in ipairs(r.decs) do
    local x = {}
    for k, v in pairs(d.x) do x[#x + 1] = k .. "=" .. tostring(v) end
    table.sort(x)
    out[#out + 1] = table.concat({d.did, d.seq, d.act, tostring(d.why), table.concat(x, ",")}, "|")
  end
  return out
end
local function same(a, b, what)
  T.deepEq(trace(b), trace(a), what .. ": the same decisions")
  T.near(b.game.car.x, a.game.car.x, 1e-9, what .. ": the same drive (x)")
  T.near(b.game.car.y, a.game.car.y, 1e-9, what .. ": the same drive (y)")
  T.eq(b.calls, a.calls, what .. ": the same draws")
end

T.test("passmodel: shipped v1 drive keeps the decisions of the old input shape (q109)", function()
  local weights = dofile("mod/fearless_driver/lua/common/fearless/passnet_weights.lua")
  local live = drive({weights = weights, sight = 260, maxS = 8, full = true})
  local old = drive({weights = weights, sight = 260, maxS = 8, full = true, instrument = function(V)
    local eval = V.PN.eval
    V.PN.eval = function(m, x)
      local oldX = {}
      for k, v in pairs(x) do oldX[k] = v end
      oldX.aAcc, oldX.aBrk, oldX.aLat = nil, nil, nil
      return eval(m, oldX)
    end
  end})
  T.ok(find(live.decs, function(d) return d.pm == "go" or d.pm == "wait" or d.pm == "spent" end),
    "the shipped model made a decision")
  same(old, live, "the shipped model with the old inputs")
  for i, d in ipairs(live.decs) do
    T.eq(d.pm, old.decs[i].pm)
    T.deepEq(d.m, old.decs[i].m)
  end
end)

T.test("passmodel: dec and pmGo share the round's surface-scaled sample through start (q109)", function()
  local count, evaluated = 0, {}
  local r = drive({weights = model(true, true), sight = 260, instrument = function(V)
    local sample, pmGo = V.passAbilities, V.pmGo
    V.passAbilities = function(v)
      local a = sample(v)
      T.ok(a and a.aAcc > 0 and a.aBrk > 0 and a.aLat > 0, "live grip yields all three limits")
      count = count + 1
      return {aAcc = count + a.aAcc / 100, aBrk = a.aBrk, aLat = a.aLat}
    end
    local eval = V.PN.eval
    V.pmGo = function(...)
      V.PN.eval = function(m, x)
        evaluated[x.aAcc] = {x.aBrk, x.aLat}
        return eval(m, x)
      end
      local go = pmGo(...)
      V.PN.eval = eval
      return go
    end
  end})
  T.ok(r.start, "the pass started")
  for _, act in ipairs({"wait", "start"}) do
    local d = find(r.decs, function(entry) return entry.act == act and entry.pm == "go" end)
    T.ok(d, act .. " decision logged")
    T.eq(d.dv, 1)
    T.eq(d.fv, 2)
    T.deepEq(evaluated[d.x.aAcc], {d.x.aBrk, d.x.aLat}, act .. " uses the model's sample")
  end
end)

T.test("passmodel: aAcc is the power-limited acceleration, not the tyres' alone (q109)", function()
  local r = drive({weights = model(true, true), sight = 260, instrument = function(V)
    V.passAccel = function(_, aGrip) return math.min(aGrip, 1.25) end
  end})
  local d = r.decs[#r.decs] -- (the first is the run start's, before the instrument)
  T.ok(d and d.x.aAcc, "a decision with the abilities")
  T.eq(d.x.aAcc, 1.25)
  T.ok(d.x.aLat > 1.25, "the lateral limit stays the tyres'")
end)

T.test("passmodel: a failed ability read still yields a round verdict (q109)", function()
  local weights = model(true, true)
  weights.mfv = 2
  for i = 11, 13 do
    weights.mean[i], weights.sd[i], weights.lo[i], weights.hi[i] = 4, 1, -9, 9
  end
  local r = drive({weights = weights, sight = 260, instrument = function(V)
    V.passAbilities = function() error("simulated ability read failure") end
  end})
  T.ok(r.start, "the model still releases the rules' sight hold")
  local d = find(r.decs, function(entry) return entry.act == "start" end)
  T.eq(d.pm, "go")
  T.eq(d.m.go, 1)
  T.eq(d.x.aAcc, nil)
  T.eq(d.x.aBrk, nil)
  T.eq(d.x.aLat, nil)
end)

T.test("passmodel: without drive the weights change no decision, drive or draw, data mode on or off", function()
  for _, o in ipairs({{go = true, sight = 260}, {go = false}, {go = true, sight = 260, explore = 0.2},
    {go = false, explore = 1, sight = 260}}) do
    local function run(w)
      return drive({weights = w, sight = o.sight, explore = o.explore, maxS = 8, full = true})
    end
    local plain = run(nil)
    T.ok(#plain.decs > 0, "pass decisions logged")
    for _, flag in ipairs({"absent", false}) do
      local w = model(o.go)
      if flag == false then w.drive = false end
      local r = run(w)
      same(plain, r, "drive " .. tostring(flag))
      T.eq(r.passnet.mode, nil, "no mode")
      for _, d in ipairs(r.decs) do T.eq(d.pm, nil, "no pm") end
    end
  end
end)

T.test("passmodel: go releases a sight hold at the scaled sight, kept over the acceptance and the committed rounds", function()
  local rules = drive({sight = 260})
  T.eq(rules.start, nil, "the rules hold it")
  local r = drive({sight = 260, weights = model(true, true)})
  T.ok(r.start, "the model's go started it")
  T.eq(r.start.pmK, 0.6, "with its scale")
  T.ok(r.start.need > r.start.sight, "the unscaled need was not met")
  T.eq(r.decs[#r.decs].act, "start")
  T.eq(r.decs[#r.decs].pm, "go")
  T.eq(r.decs[#r.decs].explore, nil, "no data mode policy logged")
  T.eq(r.passnet.mode, "learned")
  T.eq(r.calls, 0, "the learned mode draws nothing")
  local full = drive({sight = 260, weights = model(true, true), full = true, maxS = 22})
  T.ok(pass(full, function(p) return p.phase == "done" end), "and finished, not given up for the unscaled sight")
end)

T.test("passmodel: go does not release a sight under the scaled need, and wait releases nothing", function()
  local r = drive({sight = 120, weights = model(true, true)})
  T.eq(r.start, nil, "too short at 0.6 as well")
  T.ok(find(r.decs, function(d) return d.why == "sight" and d.pm == "go" end), "held for sight, the model's go logged")
  r = drive({sight = 260, weights = model(false, true)})
  T.eq(r.start, nil, "the model agrees with the hold")
  T.ok(find(r.decs, function(d) return d.why == "sight" and d.pm == "wait" end), "held for sight, not by the model")
end)

T.test("passmodel: go does not pass a tracked oncoming car or a static hit before the divider", function()
  local r = drive({sight = 260, onc = 1150, weights = model(true, true), full = true, maxS = 20})
  T.ok(pass(r, function(p) return p.why == "oncoming" and p.car == 650 end), "the reservation refused it")
  -- (the start may come just before the meeting, the way out after it: the own body is on its side as they meet)
  T.ok(r.start and r.meetOff, "passed behind it")
  T.ok(r.meetOff < 0.8, "the body on its own side of the divider at the meeting, off by " .. r.meetOff)
  r = drive({ray = 260, weights = model(true, true)})
  T.eq(r.start, nil, "no pass behind a ray hit")
  T.ok(pass(r, function(p) return p.why == "sight" and p.blk == "ray" end), "ray block logged")
end)

T.test("passmodel: a blind crest before the divider fails the scaled sight; the unscaled check goes first", function()
  local r = drive({maxS = 1})
  local V, st = r.V, H.vown(r.game).debugState()
  st.sightS = nil
  local function ok(sight, o)
    return V.passSightOk(sight, 100, nil, {sightScale = 0.6, div = o.div, plainFirst = o.plain, margin = o.margin,
      bold = {min = o.min or 50, div = o.div}})
  end
  T.eq(ok(90, {div = 95, plain = true}), nil, "the sight ends before it")
  T.eq(ok(90, {div = 80, plain = true}), "seen", "past it")
  T.eq(ok(120, {div = 130}), nil, "an experiment's scale adds the condition")
  T.eq(ok(120, {div = 130, plain = true}), "seen", "the model's does not")
  T.eq(ok(90, {div = 80, plain = true, min = 91}), nil, "under the hard minimum: never")
  T.eq(ok(90, {div = 80, plain = true, min = 85, margin = 10}), nil, "nor within the start's margin of it")
  T.eq(V.passSightOk(90, 100, nil, {sightScale = 0.6, div = 80, plainFirst = true}), nil, "no hard minimum known: never")
end)

T.test("passmodel: a blind crest below the hard minimum holds the model and the experiment", function()
  local sight = 260
  local function atCrest(hardMin)
    return function(V)
      local boldNeed = V.RS.boldNeed
      V.RS.boldNeed = function(...)
        local need, div, speed, grade = boldNeed(...)
        return need and hardMin, div, speed, grade
      end
    end
  end
  local weights = model(true, true)
  local modelCrest = atCrest(425)
  local learned = drive({sight = sight, instrument = modelCrest, weights = weights})
  T.eq(learned.start, nil, "sight above 0.6 x hard minimum still holds the model")
  T.ok(find(learned.decs, function(d) return d.why == "sight" and d.pm == "go" end), "the model wanted to go")
  local trial = drive({sight = sight, instrument = atCrest(510), explore = 0.2, u = 0.1, d = 0.9, weights = weights})
  T.eq(trial.start, nil, "sight above 0.5 x hard minimum still holds the experiment")
  T.ok(find(trial.decs, function(d) return d.why == "sight" and d.explore and d.explore.k == 0.6 end),
    "the experiment was held for sight")
  local rules = drive({sight = sight, instrument = modelCrest})
  T.eq(rules.start, nil, "the rules also hold at the crest")
  same(rules, drive({sight = sight, instrument = modelCrest, weights = model(true, false)}), "the unscaled rule drive")
end)

T.test("passmodel: scaled clean gaps and bold logs keep the full hard minimum", function()
  local r = drive({maxS = 1, trust = true})
  local V, st = r.V, H.vown(r.game).debugState()
  st.sightS, st.sightDist = nil, 90
  local p = {mode = "oncoming", need = 100, boldMin = 100, boldDiv = 30}
  T.eq(V.passClean(p), false)
  for _, scale in ipairs({{pmK = 0.6}, {explore = {k = 0.5}}}) do
    p.pmK, p.explore = scale.pmK, scale.explore
    T.eq(V.passClean(p), false, "scaling the plain need may not qualify a blind gap as clean")
  end
  local b = {free = true, min = 100, div = 30}
  st.traffic = {clock = 0, okT = 0}
  local yes = V.boldLog({}, "bold", 250, b, 0.6)
  local no = V.boldWhyLog({}, 90, 250, b, 0.6, 0)
  T.eq(yes.hardMin, 100)
  T.eq(no.hardMin, 100)
  T.eq(no.boldWhy, "hardMin")
  T.eq(yes.boldDiv, 30)
  T.eq(no.boldDiv, 30)
end)

T.test("passmodel: wait holds a pass the rules would start for 6 s in total, then the rules decide", function()
  local rules = drive({trust = true, maxS = 30})
  T.ok(rules.start, "the rules start it")
  local r = drive({trust = true, maxS = 30, weights = model(false, true)})
  T.ok(r.start, "started in the end")
  T.ok(find(r.decs, function(d) return d.act == "wait" and d.why == "model" and d.pm == "wait" end), "held by the model")
  T.eq(r.decs[#r.decs].pm, "spent")
  T.eq(r.start.pmK, nil, "no scale")
  local L = H.vown(r.game).debugState().pmLeads[601]
  T.ok(L.held >= 6 and L.held < 6.3, "held " .. L.held .. " s")
  T.ok(r.startT - rules.startT > 5, "the start came later")
end)

T.test("passmodel: the hold's time is charged to the next round only, and a new generation starts anew", function()
  local r = drive({maxS = 1})
  local V, st = r.V, H.vown(r.game).debugState()
  st.traffic = {tracks = {[601] = {id = 601, gen = 1}}}
  local L = V.pmLead(601)
  L.t, st.pmHold = st.t - 0.5, L
  V.pmCharge()
  st.t = st.t + 20
  V.pmCharge()
  T.near(L.held, 0.5, 1e-9, "20 s without a hold are not counted")
  T.eq(V.pmLead(601), L, "the same car keeps its record")
  st.traffic.tracks[601].gen = 2
  T.eq(V.pmLead(601).held, 0, "the respawned car has its own")
end)

T.test("passmodel: wait never holds a pass of a standing lead", function()
  local cars = {{120, 0}}
  local rules = drive({trust = true, cars = cars, maxS = 12, full = true})
  local r = drive({trust = true, cars = cars, maxS = 12, full = true, weights = model(false, true)})
  same(rules, r, "standing lead")
  T.ok(find(r.decs, function(d) return d.pm == "rule" end), "a plan of it was left to the rules")
  T.eq(find(r.decs, function(d) return d.why == "model" end), nil, "no model hold")
end)

T.test("passmodel: the released plan is the one the model would go with, also a group's gap return", function()
  local cars = {{80, 11}, {111, 11}}
  local rules = drive({cars = cars, sight = 240})
  T.eq(rules.start, nil, "the rules hold both")
  T.ok(find(rules.decs, function(d) return d.why == "sight" and d.x.ids == 2 and d.x.gapMode == 0 end), "a group's plan")
  local r = drive({cars = cars, sight = 240, weights = model(false, true, true)})
  T.ok(r.start, "started")
  T.ok(r.start.gap, "into the gap: the group's verdict was wait")
  T.eq(r.start.ids, 1)
  T.eq(r.start.pmK, 0.6)
  T.eq(r.decs[#r.decs].pm, "go")
end)

T.test("passmodel: learning mode: an experiment is not held, a further 10 % follow the rules, the rest the model", function()
  local wait, go = model(false, true), model(true, true)
  -- u 0.1 < p: an experiment (k 0.5); the model's wait does not hold it, its go does not change the scale
  local r = drive({sight = 260, explore = 0.2, u = 0.1, d = 0.9, weights = wait})
  T.ok(r.start, "the experiment started")
  T.eq(r.start.explore.k, 0.6)
  T.eq(r.start.pmK, nil)
  T.eq(r.decs[#r.decs].pm, "try")
  T.eq(r.decs[#r.decs].explore.k, 0.6)
  T.eq(r.passnet.mode, "learning")
  T.eq(r.calls, 3, "data mode's own draws only (q109: and the pass length)")
  r = drive({sight = 260, explore = 0.2, u = 0.1, d = 0.9, weights = go})
  T.eq(r.start.pmK, nil, "its own scale")
  T.eq(r.decs[#r.decs].pm, "go")
  -- u 0.25: the rules alone, both ways
  r = drive({sight = 260, explore = 0.2, u = 0.25, weights = go})
  T.eq(r.start, nil, "go releases nothing")
  T.ok(#r.decs > 0)
  T.ok(find(r.decs, function(d) return d.why == "sight" and d.pm == "rule" and d.explore == false end), "the rules' hold")
  T.eq(r.calls, 2, "one draw and the pass length (q109)")
  r = drive({trust = true, explore = 0.2, u = 0.25, weights = wait})
  T.ok(r.start, "wait holds nothing")
  T.eq(find(r.decs, function(d) return d.why == "model" end), nil)
  T.eq(r.decs[#r.decs].pm, "rule")
  -- u 0.31: the model
  r = drive({sight = 260, explore = 0.2, u = 0.31, weights = go})
  T.ok(r.start, "go releases the hold")
  T.eq(r.start.pmK, 0.6)
  T.eq(r.start.explore, false, "data mode's column stays its own")
  T.eq(r.calls, 2, "one draw and the pass length (q109)")
end)

T.test("passmodel: q131 the challenger decides in learning mode", function()
  local champ, chall = model(false, true), model(true, true)
  chall.id = "go"
  local file = {format = 2, champ = champ, chall = chall, open = {"k"}}
  local r = drive({weights = file, sight = 260, explore = 0.2, u = 0.31})
  T.ok(r.start, "the challenger's go releases the champion's wait")
  T.eq(r.calls, 3, "one arm draw after the pass and length draws")
  T.deepEq(passnetFields(r), {on = 1, id = champ.id, chall = chall.id, format = 2, mode = "learning"})
  T.deepEq(r.V.passnetState().open, {"k"})
  local d = r.decs[#r.decs]
  T.eq(d.act, "start")
  T.eq(d.pm, "go")
  T.eq(d.x.mode, "oncoming")
  T.eq(d.arm, "chall")
  T.eq(d.mid, chall.id)
  T.eq(d.m.id, chall.id)
  T.eq(d.m.go, 1)
  local style = r.V.style()
  T.deepEq(d.opt, {side = "far", k = 0.6, tail = style.reserveTail, gapS = 0, runT = style.runT,
    src = "chall", p = 1})
  T.deepEq(d.cand, {"far"})

  r = drive({weights = file, sight = 260, explore = 0.2, u = 0.31, armU = 0.5, armCall = 2, maxS = 8})
  -- (q151: the length is drawn once more than one fits, after the arm draw)
  T.eq(r.start, nil, "the champion waits at the other half of the draw")
  d = find(r.decs, function(entry) return entry.m and entry.pm == "wait" end)
  T.eq(d.arm, "champ")
  T.eq(d.mid, champ.id)
  T.eq(d.m.id, champ.id)
  T.eq(d.m.go, 0)
  T.eq(r.calls, 3)
end)

T.test("passmodel: q131 reuses the arm across fresh plans and draws again for a new generation", function()
  local champ, chall = model(false, true), model(true, true)
  chall.id = "go"
  local legacy = drive({weights = champ, sight = 120, explore = 0.2, u = 0.31, maxS = 8})
  T.eq(legacy.passnet.format, 1)
  T.eq(legacy.calls, 2)
  local rounds = 0
  local r = drive({weights = {format = 2, champ = champ, chall = chall}, sight = 120,
    explore = 0.2, u = 0.31, maxS = 8, instrument = function(V)
      local passModel = V.passModel
      V.passModel = function(...)
        rounds = rounds + 1
        return passModel(...)
      end
    end})
  T.ok(rounds > 1, "more than one planning round")
  T.eq(r.start, nil, "still held by sight")
  T.eq(r.calls, legacy.calls + 1)
  local V, st = r.V, H.vown(r.game).debugState()
  local d = find(r.decs, function(entry) return entry.opt and entry.why == "sight" end)
  T.eq(d.arm, "chall")
  T.eq(V.pmArm({id = d.tgt}), "chall", "a fresh plan keeps its arm")
  local tr = st.traffic.tracks[d.tgt]
  tr.gen = tr.gen + 1
  local calls = 0
  st.explore.rng = function() calls = calls + 1 return 0.5 end
  T.eq(V.pmArm({id = d.tgt}), "champ")
  T.eq(V.pmArm({id = d.tgt}), "champ")
  T.eq(calls, 2, "the new generation has its own explore draw and its single arm draw")
end)

T.test("passmodel: q131 draw and rule keep the champion verdict and their old draw counts", function()
  local champ, chall = model(false, true), model(true, true)
  chall.id = "go"
  for _, case in ipairs({{u = 0.1, arm = "draw", pm = "try", p = 0.2 / 2 / 2}, {u = 0.25, arm = "rule", pm = "rule", p = 1}}) do
    local function run(weights)
      return drive({weights = weights, sight = 260, explore = 0.2, u = case.u, d = 0.9, maxS = 8})
    end
    local legacy = run(champ)
    local r = run({format = 2, champ = champ, chall = chall})
    same(legacy, r, case.arm)
    local d = find(r.decs, function(entry) return entry.m and entry.pm == case.pm end)
    T.eq(d.arm, case.arm)
    T.eq(d.mid, nil)
    T.eq(d.m.id, champ.id)
    T.eq(d.m.go, 0)
    T.eq(d.opt.src, case.arm)
    T.eq(d.opt.p, case.p)
  end
end)

T.test("passmodel: q131 learned mode uses only the champion and empty or refused files use rules", function()
  local champ, chall = model(false, true), model(true, true)
  chall.id = "go"
  local r = drive({weights = {format = 2, champ = champ, chall = chall}, sight = 260, maxS = 8})
  T.eq(r.passnet.mode, "learned")
  T.eq(r.calls, 0)
  T.eq(r.start, nil, "the challenger never releases the hold")
  local d = find(r.decs, function(entry) return entry.m and entry.pm == "wait" end)
  T.eq(d.arm, "champ")
  T.eq(d.mid, champ.id)
  local plain = drive({sight = 260, maxS = 8})
  for _, case in ipairs({
    {file = {format = 2, chall = chall}, event = {on = 1, chall = chall.id, format = 2, mode = "learned"}},
    {file = {}, event = {on = 0, format = 0}},
    {file = {format = 2, champ = chall, chall = {}}, event = {on = 0, why = "chall: format nil not supported"}},
  }) do
    r = drive({weights = case.file, sight = 260, maxS = 8})
    same(plain, r, "the rules")
    T.deepEq(passnetFields(r), case.event)
    d = find(r.decs, function(entry) return entry.opt end)
    T.eq(d.arm, "champ")
    T.eq(d.mid, nil)
    T.eq(d.m, nil)
    T.eq(d.pm, nil)
  end
end)

T.test("passmodel: q131 B3 a driven pass logs side, gap, speed surplus and its encounter summary", function()
  local r = drive({weights = model(true, true), sight = 400, full = true, maxS = 40})
  T.ok(r.start, "a pass started")
  local out, encs = {}, H.events(r.game, "enc")
  for _, e in ipairs(H.events(r.game, "dec_out")) do out[#out + 1] = e.rec end
  local o = find(out, function(x) return x.res == "done" end)
  T.ok(o, "the pass was completed: " .. tostring(#out) .. " outcomes")
  T.eq(o.side, "far")
  T.ok(o.gapS_min and o.gapS_min > 0 and o.gapS_min < 4, "the body gap beside the car: " .. tostring(o.gapS_min))
  T.ok(o.dv0 and o.dv0 > 5 and o.dv0 < 25, "the surplus at the lane's leave: " .. tostring(o.dv0))
  T.ok(o.dvDec and o.dvDec > 0 and o.dvDec < 15, "own minus the lead's speed at the decision: " .. tostring(o.dvDec))
  T.eq(#encs, 1, "one encounter")
  local e = encs[1].rec
  T.deepEq({e.arm, e.mid, e["end"], e.starts, e.aborts, e.crash, e.near}, {"champ", "q97", "passed", 1, 0, false, false})
  T.ok(e.t1 >= e.t0 and e.behind >= 0 and e.behind <= e.t1 - e.t0, "times")
  T.eq(e.opt.side, "far")
end)
