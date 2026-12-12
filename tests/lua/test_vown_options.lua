-- q131 C1 (docs/briefs/q131_C1_option_draws.md): the option draws of opening 1 (side + k) in data mode: the draw's
-- values and probabilities, the arm "draw", the side flip in the planning round and the rows that log it.
local T = require("testlib")
local H = require("ge_drive")
local FT = require("fake_traffic")
local FC = require("fake_car")
local R = require("fake_rays")

local function route(game, reverse)
  local pts = {}
  for i = 1, #game.names do
    local node = game.mapNodes[game.names[reverse and #game.names + 1 - i or i]].pos
    pts[i] = {node.x, node.y, node.z}
  end
  return pts
end

-- o: p (data mode's p; nil = off), u / d (the first two rng draws), lanes, radius, paved (m of paved ground beyond the
-- road, nil = none: the near plan refuses), onc (an oncoming car's s0), world, maxS, open (the file's open set),
-- hook (called with the vehicle's VEH table before the run: a test overrides a VEH function there).
-- Returns the game, the vehicle, the rng's call count function and the pass / dec records.
local function drive(o)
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
  if o.open then
    game.venv.package.loaded["fearless/passnet_weights"] = {format = 2, open = o.open}
  end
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

-- A started vehicle for the draw's unit checks: its rng is the given sequence.
local function unit(open, seq)
  local game = H.newGame()
  H.startOwn(game)
  local V, st = H.vown(game).debugVeh(), H.vown(game).debugState()
  st.explore = {p = 0.2, rng = function() local n = (st.explore.n or 0) + 1 st.explore.n = n return seq[n] or 0.9 end,
    meetings = {}, passFlex = {}}
  V.pnState = {on = 0, open = open}
  return V, st
end

T.test("options: the supported knobs and the effective open set", function()
  local V = unit(nil, {})
  T.deepEq(V.OPT_SUPPORTED, {"side", "k"})
  T.deepEq(V.optOpen(), {"side", "k"}, "no file open: the default")
  V.pnState = {on = 0, open = {"k", "side"}}
  T.deepEq(V.optOpen(), {"side", "k"}, "the supported order")
  V.pnState = {on = 0, open = {"k", "tail", "runT"}}
  T.deepEq(V.optOpen(), {"k"}, "unsupported knobs dropped")
  V.pnState = {on = 0, open = {"tail", "gapS", "runT"}}
  T.deepEq(V.optOpen(), {}, "nothing supported")
  V.pnState = {on = 0, open = {}}
  T.deepEq(V.optOpen(), {})
end)

T.test("options: the draw's knob, value and probability for open {side,k}", function()
  local cases = {
    {draw = 0.1, knob = "side", flip = true, p = 0.1},
    {draw = 0.49, knob = "side", flip = true, p = 0.1},
    {draw = 0.6, knob = "k", k = 0.8, p = 0.05},
    {draw = 0.74, knob = "k", k = 0.8, p = 0.05},
    {draw = 0.75, knob = "k", k = 0.6, p = 0.05},
    {draw = 0.99, knob = "k", k = 0.6, p = 0.05},
  }
  for _, c in ipairs(cases) do
    local V, st = unit({"side", "k"}, {0.1, c.draw})
    local pol = V.exploreDraw(true)
    T.eq(pol.u, 0.1)
    T.eq(pol.knob, c.knob, "knob at " .. c.draw)
    T.eq(pol.k, c.k, "k at " .. c.draw)
    T.eq(pol.flip, c.flip)
    T.near(pol.p, c.p, 1e-12, "p at " .. c.draw)
    T.eq(st.explore.n, 2, "exactly two rng calls on a draw")
  end
end)

T.test("options: open {k}, open {side}, empty and unsupported-only open sets", function()
  local V = unit({"k"}, {0.1, 0.3})
  local pol = V.exploreDraw(true)
  T.eq(pol.knob, "k")
  T.eq(pol.k, 0.8)
  T.near(pol.p, 0.1, 1e-12)
  V = unit({"k"}, {0.1, 0.7})
  pol = V.exploreDraw(true)
  T.eq(pol.k, 0.6)
  V = unit({"side"}, {0.1, 0.9})
  pol = V.exploreDraw(true)
  T.eq(pol.knob, "side")
  T.eq(pol.flip, true)
  T.eq(pol.k, nil)
  T.near(pol.p, 0.2, 1e-12)
  for _, open in ipairs({{}, {"tail", "gapS", "runT"}}) do
    local V2, st = unit(open, {0.1, 0.5})
    local d, u = V2.exploreDraw(true)
    T.eq(d, false, "no draw")
    T.eq(u, 0.1)
    T.eq(st.explore.n, 1, "no second call")
  end
  -- u at or above p: no draw, one call
  local V3, st3 = unit({"side", "k"}, {0.2})
  T.eq((V3.exploreDraw(true)), false)
  T.eq(st3.explore.n, 1)
end)

T.test("options: the draw policy and the arm survive a closed decision of the lead (q131 review F2)", function()
  local V, st = unit({"side", "k"}, {0.1, 0.1})
  st.traffic = {tracks = {[9] = {gen = 1}}}
  st.t = 0
  local c = {send = function() end}
  local pol = V.passExplore(9)
  T.eq(V.pmArm({id = 9}), "draw")
  for _, res in ipairs({"abort", "done", "back"}) do
    local did = V.passDecisionOpen("pass", 9, 1, c)
    st.passDecision.started = 0
    V.passDecisionClose(c, did, res, {why = "x"})
    T.eq(V.passExplore(9), pol, "after " .. res .. ": the same policy table")
    T.eq(V.pmArm({id = 9}), "draw", "and the same arm")
  end
  T.eq(st.explore.n, 2, "no redraw")
  st.traffic.tracks[9].gen = 2
  V.passExplore(9)
  T.eq(st.explore.n >= 3, true, "a new track generation draws again")
end)

T.test("options: pmRule starts at p; leads of an empty open set go to the model, not the rule", function()
  local V, st = unit({"side", "k"}, {})
  st.explore.pass = {id = 5, u = 0.1}
  T.eq(V.pmRule(5), false, "u below p: an option draw, not the rule")
  st.explore.pass = {id = 5, u = 0.2}
  T.eq(V.pmRule(5), true)
  st.explore.pass = {id = 5, u = 0.29}
  T.eq(V.pmRule(5), true)
  st.explore.pass = {id = 5, u = 0.31}
  T.eq(V.pmRule(5), false)
  V.pnState = {on = 0, open = {"tail"}}
  local seq = {0.1}
  st.explore.rng = function() return table.remove(seq, 1) or 0.9 end
  st.traffic = {tracks = {[7] = {gen = 1}}}
  st.explore.pass = nil
  T.eq(V.passExplore(7), false, "an empty open set: no draw")
  T.eq(V.pmRule(7), false, "and not the rule: the model")
end)

T.test("options: arm draw follows the lead's policy table, also for a plan without explore", function()
  local V, st = unit({"side", "k"}, {0.1, 0.1})
  st.traffic = {tracks = {[9] = {gen = 1}}}
  local arm = V.pmArm({id = 9, mode = "near"})
  T.eq(arm, "draw", "a near plan (no explore of its own) of a drawn lead")
end)

T.test("options: flip far -> near over the shoulder when the near plan holds, p and cand logged", function()
  local r = drive({p = 0.2, u = 0.1, d = 0, paved = 3, trust = true})
  T.eq(r.calls() >= 2, true)
  T.ok(r.start, "a pass started")
  T.eq(r.start.mode, "near", "the flip took the shoulder")
  local d = r.decs[#r.decs]
  T.eq(d.arm, "draw")
  T.eq(d.opt.src, "draw")
  T.eq(d.opt.side, "near")
  T.eq(d.opt.knob, "side")
  T.near(d.opt.p, 0.1, 1e-12)
  T.eq(d.opt.void, nil)
  T.deepEq(d.cand, {"far", "near"}, "both sides held")
  T.eq(d.opt.k, nil, "no sight scale on a side flip")
end)

-- (q131 review F3) The side taken in the first round the flip applies is kept by the policy.
T.test("options: the flipped side is sticky while the sight oscillates around nearClear", function()
  local clear, notClear = false, 0
  local r = drive({p = 0.2, u = 0.1, d = 0, paved = 3, trust = true, hook = function(V)
    local real, round, accept, refused = V.nearClear, V.passRound, V.passAccept, 0
    V.NEAR_RETRY_T = 0 -- the near side is asked again every round
    V.passRound = function(...)
      clear = not clear -- each observation's planning round sees the other sight
      return round(...)
    end
    V.nearClear = function(plan)
      if not clear then notClear = notClear + 1 end
      return clear and real(plan)
    end
    V.passAccept = function(...)
      -- the first acceptances are refused: more planning rounds with the side already stored
      if refused < 3 then
        refused = refused + 1
        return false, "moved"
      end
      return accept(...)
    end
  end})
  T.ok(notClear >= 1, "nearClear was false in some round")
  T.eq(r.V.passExplore(601).side, "near", "the policy keeps the side")
  -- (a round whose near plan does not hold is void and the default drives; none flips the stored side back)
  local took = 0
  for _, row in ipairs(r.decs) do
    if row.opt.void ~= true then
      took = took + 1
      T.eq(row.opt.side, "near", "no round took the far side back")
    end
  end
  T.ok(took >= 1, "the flip applied")
end)

T.test("options: a stored side whose plan does not hold this round is void, the default drives", function()
  local refuse
  local r = drive({p = 0.2, u = 0.1, d = 0, paved = 3, trust = true, hook = function(V)
    local ask = V.passNearAsk
    V.passNearAsk = function(...)
      if refuse then return nil end
      return ask(...)
    end
    local accept, refused = V.passAccept, false
    V.passAccept = function(...)
      if not refused then
        refused = true
        refuse = true -- the first acceptance is refused: the next round plans again, the near side asked in vain
        return false, "moved"
      end
      return accept(...)
    end
  end})
  T.eq(r.V.passExplore(601).side, "near", "the stored side is kept through the void round")
  T.eq(refuse, true)
  local last = r.decs[#r.decs]
  T.eq(last.opt.void, true, "the stored side missing: void")
  T.eq(last.opt.side, "far", "the default side drives")
end)

T.test("options: the flip is void when the near plan refuses, the default side drives", function()
  local r = drive({p = 0.2, u = 0.1, d = 0, paved = false})
  local d = r.decs[#r.decs]
  T.ok(d, "decision rows")
  T.eq(d.arm, "draw")
  T.eq(d.opt.side, "far")
  T.eq(d.opt.knob, "side")
  T.eq(d.opt.void, true)
  T.deepEq(d.cand, {"far"})
end)

T.test("options: the same lead without a flip (k draw) keeps the default side and logs k", function()
  local r = drive({p = 0.2, u = 0.1, d = 0.9, paved = 3, maxS = 12})
  local d = r.decs[#r.decs]
  T.ok(d, "decision rows")
  T.eq(d.arm, "draw")
  T.eq(d.opt.knob, "k")
  T.eq(d.opt.k, 0.6)
  T.near(d.opt.p, 0.05, 1e-12)
  T.eq(d.opt.side, "far")
  T.eq(d.opt.void, nil)
  T.deepEq(d.cand, {"far"}, "the near side is not evaluated outside a flip where the far plan is clear")
  T.eq(r.calls() >= 2, true)
end)

T.test("options: flip near -> far takes the oncoming plan back when today's choice is near", function()
  local r = drive({p = 0.2, u = 0.1, d = 0, paved = 3, onc = 400, maxS = 20, trust = true})
  local first, both
  for _, row in ipairs(r.decs) do
    first = first or row
    if #row.cand == 2 and not both then both = row end
  end
  -- (before the near plan holds: the far plan alone, a flip to the near side is void)
  T.eq(first.opt.side, "far")
  T.eq(first.opt.void, true)
  T.deepEq(first.cand, {"far"})
  T.ok(both, "a round where both plans held")
  T.eq(both.opt.side, "far", "the far plan taken back")
  T.eq(both.opt.knob, "side")
  T.eq(both.opt.void, nil)
  T.deepEq(both.cand, {"far", "near"})
  T.eq(r.start and r.start.mode, "oncoming", "the pass starts on the far side")
  -- the same traffic without the draw: today's choice is the near side
  local rule = drive({paved = 3, onc = 400, maxS = 20, trust = true})
  T.eq(rule.start and rule.start.mode, "near", "the default is near with an oncoming car blocking the lane")
  local rd = rule.decs[#rule.decs]
  T.eq(rd.opt.side, "near")
  T.deepEq(rd.cand, {"far", "near"})
  T.eq(rd.opt.p, 1)
  T.eq(rd.opt.knob, nil)
  T.eq(rd.arm, "champ")
end)

T.test("options: a lanes plan is void under a flip", function()
  local function ground(_, y)
    local u = (y - 250) / 150
    return math.abs(u) < 1 and 6 * (1 - u * u) or 0
  end
  local r = drive({p = 0.2, u = 0.1, d = 0, lanes = "--++", radius = 7, v0 = 20, world = R.newWorld({ground = ground}),
    maxS = 20})
  local d = r.decs[#r.decs]
  T.ok(d, "decision rows")
  T.eq(d.x.mode, "lanes")
  T.eq(d.opt.side, "lanes")
  T.eq(d.opt.void, true)
  T.deepEq(d.cand, {"lanes"})
  T.eq(d.arm, "draw")
end)

T.test("options: a draw's second rng call leaves the flex draw the same sequence", function()
  local V, st = unit({"side", "k"}, {0.1, 0.9, 0.3})
  st.traffic = {tracks = {[11] = {gen = 1}}}
  V.passExplore(11)
  local flex = V.passFlexDraw(11)
  T.eq(st.explore.n, 3, "the policy's two calls, then the flex draw's one")
  T.eq(flex.want, V.PASS_FLEX[1 + math.floor(0.3 / (V.PASS_FLEX_P / #V.PASS_FLEX))])
end)
