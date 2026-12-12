-- q131 D2 (docs/briefs/q131_D2_vown_choose.md): the car drives an mfv 3 model's choice among its options (side, k).
local T = require("testlib")
local E = require("env")
local H = require("ge_drive")
local FT = require("fake_traffic")

local PN = E.newEnv({}).require("fearless/passnet")

-- An mfv 3 model: lin heads over the 16 features that read only the options near (14) and kOff (16), the rest of the
-- weights 0. spec.<head> = {b, near, kOff}; an absent head is a constant (crash 0, near -30, done 30, wait 2).
local function m3(id, spec)
  local function vec(v) local o = {} for i = 1, 16 do o[i] = v end return o end
  local function head(name, default)
    local s = spec[name]
    if not s then return {kind = "const", b = default} end
    local w = vec(0)
    w[14], w[16] = s.near or 0, s.kOff or 0
    return {kind = "lin", b = s.b, w = w}
  end
  local m = {format = 1, mfv = 3, id = id, drive = true, mean = vec(0), sd = vec(1), lo = vec(-9), hi = vec(9),
    heads = {crash = head("crash", 0), near = head("near", -30), done = head("done", 30), wait = head("wait", 2)},
    check = {}}
  local xs = {
    {v = 11, vL = 10, tPass = 5, sight = 100, needSpawn = 50, gapMode = 0},
    {mode = "oncoming", k = 0.8, v = 12, vL = 10, tPass = 5, sight = 100, needSpawn = 50, gapMode = 0},
    {mode = "near", v = 13, vL = 10, tPass = 5, gapMode = 0},
  }
  for i, x in ipairs(xs) do
    local o = PN.eval(m, x)
    m.check[i] = {x = x, crash = o.crash, near = o.near, done = o.done, wait = o.wait, go = o.go}
  end
  return m
end
-- The far side with the sight scale k: kOff 0.2 (0.8) goes cheapest, kOff 0.4 (0.6) goes dearer, kOff 0 does not go.
local function kBest() return m3("kbest", {crash = {b = 0, kOff = -15}, near = {b = -8, kOff = 20}}) end
-- The near side costs less than the far one by `d`; at d = 0 both cost the same (the default stays).
local function sideModel(id, d) return m3(id, {crash = {b = -3, near = -d}}) end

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
-- car's s0), explore (data mode's p), u (its first draw), d (its second: 0.9 = the option draw's k 0.6), armU (the third draw), maxS, stop (default: the first start).
local function driveK(o)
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
    return (calls == 3 and o.armU) or (calls % 2 == 1 and (o.u or 0.25)) or (calls == 2 and o.d) or 0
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

-- o: weights (the learned file), p (data mode's p; nil = off), u / d (the first two rng draws), lanes, radius, paved (m of paved ground beyond the
-- road, nil = none: the near plan refuses), onc (an oncoming car's s0), world, maxS, open (the file's open set),
-- hook (called with the vehicle's VEH table before the run: a test overrides a VEH function there).
-- Returns the game, the vehicle, the rng's call count function and the pass / dec records.
local function driveS(o)
  local lanes, radius = o.lanes or "-+", o.radius or 3.3
  local game = H.newGame({segments = {{len = 3000}}, car = {speed = o.v0 or 27, world = o.world, x = radius / 2},
    setup = function(g)
      for i, name in ipairs(g.names) do
        local node, nextName = g.mapNodes[name], g.names[i + 1]
        node.radius = radius
        if nextName then
          local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = name, outNode = nextName}
          node.links[nextName], g.mapNodes[nextName].links[name] = edge, edge
        end
      end
    end})
  local MX = game.venv.require("fearless/matext")
  MX.unpack = function(pts)
    for _, p in ipairs(pts) do
      if type(p) == "table" and p.hw and p.hwGiven ~= false and o.paved then
        p.mxL, p.mxR = p.hw + o.paved, p.hw + o.paved
      end
    end
    return pts
  end
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  if o.weights then game.venv.package.loaded["fearless/passnet_weights"] = o.weights end
  local line, back = route(game), route(game, true)
  local cars = {{id = 601, path = line, s0 = 200, speed = 8, offset = radius / 2, len = 4.5, wid = 1.9}}
  if o.onc then
    cars[2] = {id = 650, path = back, s0 = 3000 - o.onc, speed = 18, offset = radius / 2, len = 4.5, wid = 1.9}
  end
  FT.install(game, cars)
  local calls = 0
  rawset(game.venv, "optTestRng", function()
    calls = calls + 1
    if calls == 1 then return o.u or 0.1 end
    if calls == 2 then return o.d or 0 end
    return 0.9
  end)
  local queue = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    local option = o.p and ("explore = {p = " .. o.p .. "}, ") or ""
    return queue(self, (code:gsub('{driver = "own", ', '{driver = "own", rng = optTestRng, ' .. option)))
  end
  H.startOwn(game)
  local V = H.vown(game).debugVeh()
  if not o.trust then V.STYLE.fearless.sightTrust = false end
  if o.hook then o.hook(V) end
  local r = {game = game, V = V, calls = function() return calls end}
  while game.t < (o.maxS or 30) do
    H.step(game)
    for _, e in ipairs(H.events(game, "pass")) do
      if e.rec.phase == "start" then r.start = r.start or e.rec end
    end
    if r.start and game.t > 1 then break end
  end
  r.decs = {}
  for _, e in ipairs(H.events(game, "dec")) do
    if e.rec.kind == "pass" and e.rec.opt then r.decs[#r.decs + 1] = e.rec end
  end
  return r
end


local function find(list, f)
  for _, x in ipairs(list) do if f(x) then return x end end
end
local function last(r) return r.decs[#r.decs] end

-- An mfv 2 model that goes (the old files' shape: option data does not exist for it).
local function m2go()
  local function vec(v) local o = {} for i = 1, 13 do o[i] = v end return o end
  local m = {format = 1, mfv = 2, id = "m2", drive = true, mean = vec(0), sd = vec(1), lo = vec(-9), hi = vec(9),
    heads = {crash = {kind = "const", b = -30}, near = {kind = "const", b = -30}, done = {kind = "const", b = 30},
      wait = {kind = "const", b = 2}}, check = {}}
  for n = 1, 3 do
    local x = {v = 10 + n, vL = 10, tPass = 5, sight = 100, needSpawn = 50, gapMode = 0}
    local o = PN.eval(m, x)
    m.check[n] = {x = x, crash = o.crash, near = o.near, done = o.done, wait = o.wait, go = o.go}
  end
  return m
end

local function file(champ, open, chall) return {format = 2, champ = champ, chall = chall, open = open} end

T.test("optchoose: the model's own verdicts order the candidates the way the test models intend", function()
  local m = kBest()
  local x = {mode = "oncoming", v = 20, vL = 15, tPass = 5, sight = 260, needSpawn = 200, gapMode = 0}
  local pick, vs = PN.choose(m, {{x = x, side = "far"}, {x = x, side = "far", k = 0.8}, {x = x, side = "far", k = 0.6}})
  T.eq(pick, 2)
  T.eq(vs[1].go, false)
  T.eq(vs[3].go, true)
  T.ok(vs[2].goCost < vs[3].goCost)
end)

T.test("optchoose: a sight-held far plan takes the cheapest going sight scale (0.8)", function()
  local r = driveK({sight = 260, weights = file(kBest(), {"k"})})
  local d = find(r.decs, function(row) return row.act == "wait" and row.why == "prep" and row.pm == "go" end)
  T.ok(d, "the model's go on the held plan")
  T.eq(d.opt.k, 0.8, "the cheapest scale, on the row")
  T.eq(d.opt.src, "champ")
  T.eq(d.opt.p, 1)
  T.deepEq(d.cand, {"far"})
  T.eq(r.calls, 0, "the learned mode draws nothing")
end)

T.test("optchoose: a sight-held far plan released at 0.6 starts, its dec row logs the scale", function()
  local weights = file(m3("k6", {crash = {b = 0, kOff = -10}}), {"k"})
  local r = driveK({sight = 260, weights = weights})
  T.ok(r.start, "the pass started")
  T.eq(r.start.pmK, 0.6)
  local d = last(r)
  T.eq(d.act, "start")
  T.eq(d.pm, "go")
  T.eq(d.opt.k, 0.6)
end)

T.test("optchoose: without k open no scale is a candidate, the held default waits", function()
  local r = driveK({sight = 260, weights = file(kBest(), {"side"})})
  T.eq(r.start, nil)
  T.ok(find(r.decs, function(d) return d.why == "sight" and d.pm == "wait" end), "the default does not go: sight wait")
  T.eq(find(r.decs, function(d) return d.opt and d.opt.k end), nil, "no scale logged")
end)

T.test("optchoose: none goes: a sight hold stays 'wait', a rules start is held 'model' then 'spent' after PM_HOLD_S", function()
  local none = file(m3("none", {}), {"k"})
  local held = driveK({sight = 260, weights = none})
  T.eq(held.start, nil, "the sight hold stays")
  T.ok(find(held.decs, function(d) return d.why == "sight" and d.pm == "wait" end))
  local r = driveK({trust = true, maxS = 30, weights = none})
  T.ok(r.start, "started in the end")
  T.ok(find(r.decs, function(d) return d.act == "wait" and d.why == "model" and d.pm == "wait" end), "held by the model")
  T.eq(last(r).pm, "spent")
  T.eq(r.start.pmK, nil, "no scale")
  local L = H.vown(r.game).debugState().pmLeads[601]
  T.ok(L.held >= 6 and L.held < 6.3, "held " .. L.held .. " s")
end)

T.test("optchoose: the default going with nothing held starts unscaled; a held default goes nowhere on its own", function()
  local goes = file(m3("go", {crash = {b = -30}}), {"k"})
  local r = driveK({trust = true, maxS = 30, weights = goes})
  T.ok(r.start, "started")
  T.eq(r.start.pmK, nil)
  T.eq(last(r).pm, "go")
  T.eq(last(r).opt.k, nil)
  -- (every candidate costs the same: the default wins the tie and a sight hold stays)
  local held = driveK({sight = 260, weights = goes})
  T.eq(held.start, nil, "the default cannot start against its sight")
  T.ok(find(held.decs, function(d) return d.why == "sight" and d.pm == "go" end))
end)

T.test("optchoose: the near side is chosen over a clear far plan when it is cheaper", function()
  local r = driveS({paved = 3, trust = true, weights = file(sideModel("near", 4), {"side"})})
  T.ok(r.start, "a pass started")
  T.eq(r.start.mode, "near")
  local d = last(r)
  T.eq(d.opt.side, "near")
  T.deepEq(d.cand, {"far", "near"})
  T.eq(d.opt.src, "champ")
  T.eq(d.opt.p, 1)
  T.eq(d.opt.void, nil)
  T.eq(d.arm, "champ")
  T.eq(r.calls(), 0, "no draws")
end)

T.test("optchoose: ties and a cheaper default stay on the default side", function()
  for _, delta in ipairs({0, -4}) do
    local r = driveS({paved = 3, trust = true, weights = file(sideModel("far", delta), {"side"})})
    T.ok(r.start, "a pass started")
    T.eq(r.start.mode, "oncoming", "delta " .. delta)
    T.deepEq(last(r).cand, {"far", "near"})
    T.eq(last(r).opt.side, "far")
  end
end)

T.test("optchoose: side not open: the near side is never asked and the model's lean is ignored", function()
  local r = driveS({paved = 3, trust = true, weights = file(sideModel("near", 4), {"k"})})
  T.ok(r.start, "a pass started")
  T.eq(r.start.mode, "oncoming")
  T.deepEq(last(r).cand, {"far"})
end)

T.test("optchoose: near default (an oncoming car in the far lane): the model may take the far plan back", function()
  local near = driveS({paved = 3, onc = 400, maxS = 20, trust = true, weights = file(sideModel("far", 0), {"side"})})
  T.eq(near.start and near.start.mode, "near", "a tie keeps today's choice")
  -- (the far plan costs less than the near one: the model takes the oncoming plan back)
  local back = driveS({paved = 3, onc = 400, maxS = 20, trust = true, weights = file(sideModel("far", -4), {"side"})})
  T.eq(back.start and back.start.mode, "oncoming")
  T.deepEq(last(back).cand, {"far", "near"})
  T.eq(last(back).opt.side, "far")
  local keep = driveS({paved = 3, onc = 400, maxS = 20, trust = true, weights = file(sideModel("far", 4), {"side"})})
  T.eq(keep.start and keep.start.mode, "near", "near costs less still: the default stays")
end)

T.test("optchoose: the challenger's model drives the challenger's leads, the champion's the champion's", function()
  local champ, chall = sideModel("champ", -4), sideModel("chall", 4)
  chall.drive = true
  -- (the draws: the first is the option draw's u, the second the arm's)
  local cr = driveS({p = 0.2, u = 0.5, d = 0.9, paved = 3, trust = true, weights = file(champ, {"side"}, chall)})
  T.ok(cr.start, "started")
  T.eq(last(cr).arm, "champ")
  T.eq(cr.start.mode, "oncoming", "the champion keeps the far side")
  local ch = driveS({p = 0.2, u = 0.5, d = 0, paved = 3, trust = true, weights = file(champ, {"side"}, chall)})
  T.ok(ch.start, "started")
  T.eq(last(ch).arm, "chall")
  T.eq(last(ch).opt.src, "chall")
  T.eq(ch.start.mode, "near", "the challenger took the shoulder")
end)

T.test("optchoose: an mfv 2 champion and the draw arm behave as before", function()
  local base = driveS({p = 0.2, u = 0.5, paved = 3, trust = true})
  local old = driveS({p = 0.2, u = 0.5, paved = 3, trust = true, weights = file(m2go(), {"side"})})
  T.ok(old.start, "started")
  T.eq(old.start.mode, base.start and base.start.mode)
  T.deepEq(last(old).cand, {"far"}, "the near side is not asked")
  T.eq(old.calls(), base.calls(), "the same draws")
  -- (a draw's own flip: the champion's lean does not matter)
  local draw = driveS({p = 0.2, u = 0.1, d = 0, paved = 3, trust = true, weights = file(sideModel("far", -4), {"side"})})
  T.eq(last(draw).arm, "draw")
  T.eq(last(draw).opt.src, "draw")
  T.eq(draw.start.mode, "near", "the flip took the shoulder")
end)

-- q131 D review (Codex, 11.12.) ---------------------------------------------------------------------------------

T.test("optchoose G1: a plan the model's side choice decided carries pmSide and is refused 'lost' on a new generation", function()
  local seen
  local r = driveS({paved = 3, trust = true, weights = file(sideModel("near", 4), {"side"}), hook = function(V)
    local orig = V.passAccept
    V.passAccept = function(...)
      if seen then return orig(...) end
      local trackGen = V.trackGen
      V.trackGen = function(id) return (trackGen(id) or 0) + 1 end -- the lead's generation changed since the probe
      local a, b = orig(...)
      V.trackGen = trackGen
      seen = {accepted = a, why = b}
      return a, b
    end
  end})
  T.ok(seen, "the acceptance was asked")
  T.eq(seen.accepted, false)
  T.eq(seen.why, "lost", "data mode off, no scale: only pmSide ties the probe to the generation")
  T.ok(r.start, "the next round's acceptance (same generation) starts the pass")
  T.eq(r.start.mode, "near")
end)

-- (a unit-level drive of VEH.passSide: stubs for the model's choice and the plans' clearness)
local function sideRig()
  local r = driveS({paved = 3, trust = true, maxS = 3, weights = file(sideModel("far", 0), {"side"})})
  local V = r.V
  local rig = {V = V, calls = 0, clear = true, pick = 1}
  V.passnetState = function() return {model = {mfv = 3}} end
  V.pmArm = function() return "champ", {mfv = 3} end
  V.optOpen = function() return {"side"} end
  V.sightScan = function() return 100 end
  V.pmX = function(p) return {mode = p.mode} end
  V.nearClear = function() return rig.clear end
  V.PN.choose = function() rig.calls = rig.calls + 1 return rig.pick, {} end
  rig.near = {mode = "near", ids = {}}
  V.passNearAsk = function() return rig.near end
  rig.ask = function(plan, far0, nearHeld)
    return V.passSide({}, {}, {id = 4242}, {hw = 3}, 20, nil, nil, plan, far0, nearHeld)
  end
  return rig
end

T.test("optchoose G2: the lock 'far' holds only while the far plan is clear; otherwise a fresh choice", function()
  local rig = sideRig()
  local far = {mode = "oncoming", ids = {}}
  local took = rig.ask(far, far, nil)
  T.eq(took, far)
  T.eq(rig.calls, 1)
  T.eq(far.pmSide, true, "the choice marks the plan (G1)")
  -- locked far, clear again: kept without a new choice
  local far2 = {mode = "oncoming", ids = {}}
  T.eq(rig.ask(far2, far2, nil), far2)
  T.eq(rig.calls, 1)
  T.eq(far2.pmSide, true)
  -- locked far, the sight drops below the need: the default is the near plan (passRound took it), far0 is not clear
  rig.clear = false
  local far3, near = {mode = "oncoming", ids = {}}, {mode = "near", ids = {}}
  rig.near = near
  local plan = rig.ask(near, far3, near)
  T.eq(rig.calls, 2, "chosen afresh")
  T.eq(plan, near, "the model preferred the default (near)")
  T.eq(near.pmSide, true)
  T.eq(far3.pmSide, nil)
  -- (the lock follows the new choice: near, kept while the near plan holds)
  local near2 = {mode = "near", ids = {}}
  T.eq(rig.ask(near2, far3, near2), near2)
  T.eq(rig.calls, 2)
  -- the model may also prefer the far plan again when it is the second candidate
  local rig2 = sideRig()
  rig2.clear, rig2.pick = false, 2
  local n3, f4 = {mode = "near", ids = {}}, {mode = "oncoming", ids = {}}
  T.eq(rig2.ask(n3, f4, n3), f4)
  T.eq(f4.pmSide, true)
end)

T.test("optchoose G2: a locked far plan that cannot start with no near plan holding stays the rules' plan", function()
  local rig = sideRig()
  local far = {mode = "oncoming", ids = {}}
  rig.ask(far, far, nil)
  rig.clear, rig.near = false, nil
  local far2 = {mode = "oncoming", ids = {}}
  T.eq(rig.ask(far2, far2, nil), far2)
  T.eq(far2.pmSide, nil)
end)

T.test("optchoose G1: pmKeep carries pmSide to the rebuilt plan", function()
  local V = driveS({paved = 3, maxS = 2}).V
  local old, fresh = {pm = "go", pmSide = true, ids = {}, alts = {}}, {ids = {}}
  V.passShape = function() return "same" end
  V.pmKeep(old, fresh)
  T.eq(fresh.pmSide, true)
  T.eq(fresh.pm, "go")
end)

T.test("optchoose minor: the dec row's x carries the option's k (m scores the scaled pass), a scaled plan is a new wait row", function()
  local r = driveK({sight = 260, weights = file(kBest(), {"k"})})
  local d = find(r.decs, function(row) return row.act == "wait" and row.why == "prep" and row.pm == "go" end)
  T.ok(d, "the model's go on the held plan")
  T.eq(d.opt.k, 0.8)
  T.eq(d.x.k, 0.8, "x.k = opt.k")
  T.ok(d.m, "m is the mfv 3 verdict of the scaled pass")
  local plain = find(r.decs, function(row) return row.opt and row.opt.k == nil end)
  if plain then T.eq(plain.x.k, nil) end
end)
