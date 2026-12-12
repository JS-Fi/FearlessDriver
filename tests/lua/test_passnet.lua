-- fearless/passnet (docs/briefs/q96_pass_model.md): the pass value model's loader and evaluator, pure. The models
-- here are small; their expected values are worked out by hand (z below, tanh/sigmoid/exp of simple numbers).
local T = require("testlib")
local E = require("env")

local PN = E.newEnv({}).require("fearless/passnet")

local ZERO = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
local function copy(t)
  if type(t) ~= "table" then return t end
  local o = {}
  for k, v in pairs(t) do o[k] = copy(v) end
  return o
end
local function filled(a) local o = {} for i = 1, 10 do o[i] = a end return o end

-- A raw dec x: the features are v 20, vL 10, dv 10, tPass 5, ids 2, hw 3, sightT 100/20 = 5, rSpawn 100/50 = 2,
-- rNeed 100/40 = 2.5, gapMode 1.
local X = {v = 20, vL = 10, tPass = 5, ids = 2, hw = 3, sight = 100, needSpawn = 50, need = 40, gapMode = 1}

-- mean 0, sd {10, 10, 10, 5, 2, 2, 5, 1, 1, 1}: z = {2, 1, 1, 1, 1, 1.5, 1, 2, 2.5, 1}
local function base()
  local w = copy(ZERO)
  w[1], w[8] = 0.1, 0.2
  local m1 = copy(ZERO)
  m1[1] = 0.5
  local m2 = copy(ZERO)
  m2[8] = 0.2
  return {format = 1, mfv = 1, id = "t1", mean = copy(ZERO), sd = {10, 10, 10, 5, 2, 2, 5, 1, 1, 1},
    lo = filled(-10), hi = filled(10),
    heads = {crash = {kind = "const", b = -2}, near = {kind = "const", b = 0}, done = {kind = "lin", b = 0.5, w = w},
      wait = {kind = "mlp", b = 0.5, v = {1, -0.5}, c = {0.1, 0}, w = {m1, m2}}},
    check = {}}
end

-- Check vectors from the evaluator itself (the hand-computed values are asserted separately).
local function withChecks(m)
  local xs = {X, {v = 8, vL = 6, tPass = 3, sight = 60, needSpawn = 30}, {v = 30, vL = 5, tPass = 9, sight = 400, needSpawn = 60,
    need = 80, ids = 1, hw = 4, gapMode = 0}}
  m.check = {}
  for i, x in ipairs(xs) do
    local o = PN.eval(m, x)
    m.check[i] = {x = copy(x), crash = o.crash, near = o.near, done = o.done, wait = o.wait, go = o.go}
  end
  return m
end

T.test("passnet: const, lin and mlp heads against hand-computed values", function()
  local m = withChecks(base())
  local o = PN.eval(m, X)
  T.near(o.crash, 0.11920292202211755, 1e-12, "crash = sigmoid(-2)")
  T.near(o.near, 0.5, 1e-12, "near = sigmoid(0)")
  T.near(o.done, 0.7502601055951177, 1e-12, "done = sigmoid(0.5 + 0.1 * 2 + 0.2 * 2)")
  -- wait: raw = 0.5 + tanh(0.1 + 0.5 * 2) - 0.5 * tanh(0.2 * 2) = 1.110524540633017
  T.near(o.wait, 2.035950456222739, 1e-12, "wait = exp(raw) - 1")
  T.near(o.W, 1.0179752281113694, 1e-12, "W = wait / 2")
  T.near(o.goCost, 7.079536369853493, 1e-11, "goCost = 30 c + 5 n + (1 - d) (3 + W)")
  T.eq(o.go, false, "goCost above W: wait")
  T.eq(PN.load(m), m, "the model with its own check vectors loads")
end)

T.test("passnet: a clear pass goes (goCost below W)", function()
  local m = base()
  m.heads.crash.b, m.heads.near.b = -10, -10
  m.heads.done = {kind = "const", b = 5}
  m.heads.wait = {kind = "const", b = 4}
  local o = PN.eval(m, X)
  local wait = math.exp(4) - 1
  local d = 1 / (1 + math.exp(-5))
  local c = 1 / (1 + math.exp(10))
  T.near(o.goCost, 30 * c + 5 * c + (1 - d) * (3 + wait / 2), 1e-12, "goCost")
  T.eq(o.go, true, "go")
end)

local function refused(label, edit, part)
  local m = withChecks(base())
  edit(m)
  local got, why = PN.load(m)
  T.eq(got, nil, label .. ": refused")
  T.ok(type(why) == "string" and why:find(part, 1, true), label .. ": reason names '" .. part .. "', got " .. tostring(why))
end

T.test("passnet: load refuses a bad model with a reason", function()
  T.eq(select(2, PN.load(nil)), "not a table", "not a table")
  refused("format", function(m) m.format = 2 end, "format")
  refused("feature version", function(m) m.mfv = 4 end, "feature version")
  refused("missing v2 features", function(m) m.mfv = 2 end, "mean[11]")
  refused("id", function(m) m.id = nil end, "id")
  refused("sd zero", function(m) m.sd[3] = 0 end, "sd[3]")
  refused("sd negative", function(m) m.sd[1] = -1 end, "sd[1]")
  refused("mean size", function(m) m.mean[11] = 0 end, "mean")
  refused("mean short", function(m) m.mean[10] = nil end, "mean")
  refused("lo above hi", function(m) m.lo[2], m.hi[2] = 1, 0 end, "lo[2]")
  refused("nan", function(m) m.hi[4] = 0 / 0 end, "hi[4]")
  refused("inf", function(m) m.heads.done.w[2] = math.huge end, "done.w[2]")
  refused("b not a number", function(m) m.heads.crash.b = "x" end, "crash.b")
  refused("unknown kind", function(m) m.heads.near.kind = "svm" end, "kind")
  refused("head missing", function(m) m.heads.wait = nil end, "wait")
  refused("lin size", function(m) m.heads.done.w[11] = 1 end, "done.w")
  refused("mlp too wide", function(m)
    local h = m.heads.wait
    h.v, h.c, h.w = {}, {}, {}
    for j = 1, 17 do h.v[j], h.c[j], h.w[j] = 0.1, 0, copy(ZERO) end
  end, "hidden size")
  refused("mlp w rows", function(m) m.heads.wait.w[3] = copy(ZERO) end, "wait.w")
  refused("mlp w row size", function(m) m.heads.wait.w[1][10] = nil end, "wait.w[1]")
  refused("mlp c size", function(m) m.heads.wait.c[2] = nil end, "wait.c")
  refused("too few checks", function(m) m.check[3] = nil end, "check")
  refused("a check differs", function(m) m.check[2].crash = m.check[2].crash + 1e-3 end, "check 2")
  refused("a check go differs", function(m) m.check[1].go = not m.check[1].go end, "go")
  refused("a check has no verdict", function(m) m.check[3].x.tPass = nil end, "check 3")
  refused("a check value is missing", function(m) m.check[1].wait = nil end, "wait")
  -- a check vector inside 1e-6 passes
  local ok = withChecks(base())
  ok.check[1].crash = ok.check[1].crash + 5e-7
  T.ok(PN.load(ok), "a deviation within 1e-6 is accepted")
end)

T.test("passnet: loadFile reads single models, model pairs and rules", function()
  local champ, chall = withChecks(base()), withChecks(base())
  chall.id = "t2"
  T.deepEq(PN.loadFile(champ), {format = 1, champ = champ})
  local open = {"side", "k", "tail", "gapS", "runT"}
  T.deepEq(PN.loadFile({format = 2, champ = champ, chall = chall, open = open}),
    {format = 2, champ = champ, chall = chall, open = open})
  T.deepEq(PN.loadFile({format = 2, chall = chall}), {format = 2, chall = chall})
  T.deepEq(PN.loadFile({format = 2, champ = champ, open = {}}), {format = 2, champ = champ, open = {}})
  T.deepEq(PN.loadFile({}), {format = 0})
end)

T.test("passnet: loadFile refuses malformed files and refuses both arms if either is invalid", function()
  local champ = withChecks(base())
  local function rejects(tbl, message)
    local file, why = PN.loadFile(tbl)
    T.eq(file, nil)
    T.ok(type(why) == "string" and why:find(message, 1, true), tostring(why))
  end
  rejects(false, "not a table")
  rejects({format = 3}, "format")
  rejects({unexpected = true}, "format")
  rejects({mfv = 1, heads = {}}, "format")
  rejects({format = 1}, "feature version")
  rejects({format = 2, champ = false, chall = champ}, "champ: not a table")
  rejects({format = 2, champ = champ, chall = {format = 1, mfv = 1}}, "chall: id missing")
  rejects({format = 2, champ = champ, chall = copy(champ)}, "same id")
  for _, open in ipairs({true, "side", {"bogus"}, {3}, {side = true}, {[2] = "k"}, {"side", [3] = "tail"}}) do
    rejects({format = 2, champ = champ, open = open}, "open")
  end
end)

T.test("passnet: the five required raw values give no verdict, the others are the mean", function()
  local m = withChecks(base())
  for _, k in ipairs({"v", "vL", "tPass", "sight", "needSpawn"}) do
    local x = copy(X)
    x[k] = nil
    T.eq(PN.eval(m, x), nil, k .. " missing: no verdict")
    x[k] = 0 / 0
    T.eq(PN.eval(m, x), nil, k .. " not finite: no verdict")
  end
  T.eq(PN.eval(m, nil), nil, "no x")
  -- ids, hw, need and gapMode standardise to 0: a linear head on exactly those features sees only its bias
  local lin = base()
  local w = copy(ZERO)
  w[5], w[6], w[9], w[10] = 1, 1, 1, 1
  lin.heads.crash = {kind = "lin", b = -1, w = w}
  local x = copy(X)
  x.ids, x.hw, x.need, x.gapMode = nil, nil, nil, nil
  T.near(PN.eval(lin, x).crash, 1 / (1 + math.exp(1)), 1e-12, "optional features missing: raw = b")
  T.near(PN.eval(lin, X).crash, 1 / (1 + math.exp(-(-1 + 1 + 1.5 + 2.5 + 1))), 1e-12, "present: raw = b + w z")
end)

T.test("passnet: features are capped, z is clamped to lo..hi and to +-4, outputs are bounded", function()
  local f = PN.features({v = 3, vL = 40, tPass = 99, sight = 1000, needSpawn = 0.2, need = 0.1, ids = 9, hw = 30, gapMode = 0})
  T.deepEq(f, {3, 40, -37, 20, 6, 10, 20, 3, 3, 0}, "tPass 20, ids 6, hw 10, sightT 20 (speed floor 5), ratios 3")
  local lin = base()
  local w = copy(ZERO)
  w[1] = 1
  lin.heads.crash = {kind = "lin", b = 0, w = w}
  lin.sd[1] = 1
  -- v 20: z = 20 -> hi 10 -> 4
  T.near(PN.eval(lin, X).crash, 1 / (1 + math.exp(-4)), 1e-12, "clamped to +4")
  lin.hi[1] = 1.5
  T.near(PN.eval(lin, X).crash, 1 / (1 + math.exp(-1.5)), 1e-12, "clamped to the training range hi")
  lin.lo[1], lin.hi[1] = -2, 3
  local slow = copy(X)
  slow.v, slow.vL = -50, -60
  T.near(PN.eval(lin, slow).crash, 1 / (1 + math.exp(2)), 1e-12, "clamped to the training range lo")
  -- sigmoid raw is clamped to +-30, the wait's raw to 0..5
  local big = base()
  big.heads.crash = {kind = "const", b = 1e6}
  big.heads.near = {kind = "const", b = -1e6}
  big.heads.wait = {kind = "const", b = 1e6}
  local o = PN.eval(big, X)
  T.near(o.crash, 1 / (1 + math.exp(-30)), 1e-15, "sigmoid raw capped at 30")
  T.near(o.near, 1 / (1 + math.exp(30)), 1e-20, "sigmoid raw capped at -30")
  T.near(o.wait, 147.4131591025766, 1e-9, "wait raw capped at 5")
  big.heads.wait = {kind = "const", b = -1e6}
  T.eq(PN.eval(big, X).wait, 0, "wait raw floored at 0: no wait")
end)

-- The golden export written by the Python trainer (a test of brain/learn pins that it still produces it): it must
-- load here, which replays its own check vectors with this evaluator.
T.test("passnet: the golden fixture loads and passes its check vectors", function()
  local f = io.open("tests/lua/fixtures/passnet_golden.lua", "r")
  if not f then
    io.write("passnet: golden fixture not there yet, skipped\n")
    return
  end
  f:close()
  local chunk, err = loadfile("tests/lua/fixtures/passnet_golden.lua")
  T.ok(chunk, "the fixture parses: " .. tostring(err))
  local tbl = chunk()
  local m, why = PN.load(tbl)
  T.ok(m, "the fixture loads: " .. tostring(why))
  local kinds = {}
  for _, h in pairs(m.heads) do kinds[h.kind] = true end
  T.ok(kinds.lin and kinds.mlp, "the fixture has a lin and an mlp head")
end)

T.test("passnet: drive is optional and a boolean; the golden export loads with it", function()
  for _, drive in ipairs({true, false}) do
    local m = withChecks(base())
    m.drive = drive
    T.eq(PN.load(m), m)
  end
  local m = withChecks(base())
  m.drive = 1
  local ok, why = PN.load(m)
  T.eq(ok, nil)
  T.eq(why, "drive is not a boolean")
  local golden = dofile("tests/lua/fixtures/passnet_golden.lua")
  T.eq(golden.drive, nil, "exported without --drive")
  golden.drive = true
  T.eq(PN.load(golden), golden)
end)

T.test("passnet: shipped v1 reproduces its original predictions and choices with v2 inputs (q109)", function()
  local m, why = PN.load(dofile("mod/fearless_driver/lua/common/fearless/passnet_weights.lua"))
  T.ok(m, tostring(why))
  T.eq(m.mfv, 1)
  for _, check in ipairs(m.check) do
    local x = copy(check.x)
    x.aAcc, x.aBrk, x.aLat = 4.25, 7.75, 8.5
    T.deepEq(PN.eval(m, x), PN.eval(m, check.x))
    T.eq(PN.eval(m, x).go, check.go)
  end
end)

T.test("passnet: the v2 Python export replays its checks with all three abilities (q109)", function()
  local m, why = PN.load(dofile("tests/lua/fixtures/passnet_v2_golden.lua"))
  T.ok(m, tostring(why))
  T.eq(m.mfv, 2)
  local x = copy(m.check[1].x)
  local original = PN.eval(m, x)
  for i, key in ipairs({"aAcc", "aBrk", "aLat"}) do
    T.eq(PN.features(x, 2)[10 + i], x[key])
    local changed = copy(x)
    changed[key] = 100
    T.ok(PN.eval(m, changed).crash ~= original.crash, key .. " affects the prediction")
  end
  for _, key in ipairs({"aAcc", "aBrk", "aLat"}) do x[key] = nil end
  T.ok(PN.eval(m, x), "old rows still get a verdict")
end)

T.test("passnet: mfv 1 and 2 give verdicts only for oncoming or legacy input", function()
  for _, m in ipairs({withChecks(base()), dofile("tests/lua/fixtures/passnet_v2_golden.lua")}) do
    local x = copy(m.check[1].x)
    local features, verdict = PN.features(x, m.mfv), PN.eval(m, x)
    T.ok(features and verdict, "legacy input has a verdict")
    x.mode = "oncoming"
    T.deepEq(PN.features(x, m.mfv), features)
    T.deepEq(PN.eval(m, x), verdict)
    for _, mode in ipairs({"near", "lanes"}) do
      x.mode = mode
      T.eq(PN.features(x, m.mfv), nil)
      T.eq(PN.eval(m, x), nil)
    end
  end
end)

-- mfv 3 (q131 D1b): the fixtures are written by Python's own code, `python3 -m tests.passnet_v3_fixture` (the Python
-- suite pins that they are current). Golden = a model on a fitted scaling with hand-set heads, its check vectors cover
-- oncoming with k nil / 1 / 0.8 / 0.6, near and lanes; choose = Python's choose answers (1-based) on it and on hand models.
local V3 = dofile("tests/lua/fixtures/passnet_v3_golden.lua")

T.test("passnet: the mfv 3 Python export loads and replays its checks (16 inputs)", function()
  local m, why = PN.load(copy(V3))
  T.ok(m, tostring(why))
  T.eq(m.mfv, 3)
  T.eq(#m.mean, 16)
  T.eq(#m.check, 14)
  local bad = copy(V3)
  bad.check[9].crash = bad.check[9].crash + 0.01
  T.eq(PN.load(bad), nil)
  bad = copy(V3)
  bad.mean[16] = nil
  T.eq(PN.load(bad), nil)
end)

T.test("passnet: mfv 3 features, the option part and the near / lanes sight terms", function()
  local x = {v = 20, vL = 10, tPass = 6, sight = 100, needSpawn = 90, need = 80, ids = 2, hw = 3, gapMode = 1,
    aAcc = 4, aBrk = 5, aLat = 6}
  local f = PN.features(x, 3)
  T.eq(#f, 16)
  T.deepEq({f[14], f[15], f[16]}, {0, 0, 0})
  local first13 = {}
  for i = 1, 13 do first13[i] = f[i] end
  T.deepEq(PN.features(x, 2), first13, "mfv 3 starts with mfv 2's features")
  local function opt(mode, k)
    local y = copy(x)
    y.mode, y.k = mode, k
    return PN.features(y, 3)
  end
  T.deepEq(opt("oncoming", nil), f)
  T.near(opt("oncoming", 0.8)[16], 0.2, 1e-12)
  T.near(opt(nil, 0.6)[16], 0.4, 1e-12)
  T.eq(opt("oncoming", 1)[16], 0)
  T.eq(opt("oncoming", 0)[16], 0, "k outside (0, 1]")
  T.eq(opt("oncoming", 1.5)[16], 0)
  T.eq(opt("oncoming", "unknown")[16], 0)
  local near = opt("near", 0.6)
  T.deepEq({near[14], near[15], near[16]}, {1, 0, 0})
  for _, i in ipairs({7, 8, 9}) do T.eq(near[i], nil) end
  T.eq(near[1], 20)
  local lanes = opt("lanes")
  T.deepEq({lanes[14], lanes[15], lanes[16]}, {0, 1, 0})
  T.eq(opt("sideways"), nil, "an unknown mode has no verdict")
  -- near / lanes need only v, vL, tPass; oncoming needs the sight too
  local bare = {v = 14, vL = 6, tPass = 7, mode = "near"}
  T.ok(PN.features(bare, 3))
  bare.mode = "oncoming"
  T.eq(PN.features(bare, 3), nil)
  bare.mode = nil
  T.eq(PN.features(bare, 3), nil)
  bare.mode, bare.vL = "lanes", nil
  T.eq(PN.features(bare, 3), nil)
end)

T.test("passnet: choose is for mfv 3 only; mfv 1 / 2 models say so", function()
  local c = {{x = X, side = "far"}}
  for _, m in ipairs({withChecks(base()), dofile("tests/lua/fixtures/passnet_v2_golden.lua")}) do
    local i, why = PN.choose(m, c)
    T.eq(i, nil)
    T.eq(why, "mfv")
  end
  T.eq(select(2, PN.choose(nil, c)), "mfv")
end)

T.test("passnet: choose agrees with Python's choose on every fixture case", function()
  local f = dofile("tests/lua/fixtures/passnet_v3_choose.lua")
  local loaded = {}
  for name, tbl in pairs(f.models) do
    local m, why = PN.load(tbl)
    T.ok(m, name .. ": " .. tostring(why))
    loaded[name] = m
  end
  local picked = {}
  for n, case in ipairs(f.cases) do
    local before = copy(case.cands)
    local i, verdicts = PN.choose(loaded[case.model], case.cands)
    T.eq(i, case.i, "case " .. n .. " (" .. case.model .. ") index")
    T.deepEq(case.cands, before, "case " .. n .. ": the candidates are not changed")
    for j, want in ipairs(case.verdicts) do
      local got = verdicts[j]
      if next(want) == nil then
        T.eq(got, nil, "case " .. n .. " verdict " .. j .. " is missing")
      else
        T.near(got.goCost, want.goCost, 1e-9, "case " .. n .. " goCost " .. j)
        T.eq(got.go, want.go, "case " .. n .. " go " .. j)
      end
    end
    picked[case.i or 0] = true
  end
  T.ok(picked[0] and picked[1] and picked[2] and picked[3], "the cases cover none / default / second / third")
end)

T.test("passnet: choose edge cases: copies x, replaces its mode and k, bad candidates, missing inputs", function()
  local m = PN.load(copy(V3))
  local x = copy(V3.check[1].x)
  x.mode, x.k = "near", 0.1
  local keep = copy(x)
  local i, verdicts = PN.choose(m, {{x = x, side = "far", k = 0.8}})
  T.deepEq(x, keep, "x untouched")
  local want = copy(x)
  want.mode, want.k = "oncoming", 0.8
  T.deepEq(verdicts[1], PN.eval(m, want))
  T.eq(i, verdicts[1].go and 1 or nil)
  -- a candidate without a table / x / known side has no verdict and is never chosen
  local _, v2 = PN.choose(m, {{x = x, side = "far"}, {x = x, side = "sideways"}, {side = "far"}, 7})
  T.ok(v2[1])
  T.eq(v2[2], nil)
  T.eq(v2[3], nil)
  T.eq(v2[4], nil)
  T.eq(PN.choose(m, {}), nil)
  T.eq(PN.choose(m, {{x = {v = 20}, side = "far"}}), nil, "missing inputs: no verdict, nothing chosen")
end)

T.test("passnet: choose takes the default's W for every candidate; a default without a verdict chooses nothing (q131 D review G4)", function()
  local m = PN.load(copy(V3))
  local x = copy(V3.check[1].x)
  local i, vs = PN.choose(m, {{x = x, side = "far"}, {x = x, side = "far", k = 0.6}, {x = x, side = "near"}})
  local W = PN.eval(m, (function() local y = copy(x) y.mode = "oncoming" return y end)()).W
  for j = 1, 3 do
    T.near(vs[j].W, W, 1e-12, "candidate " .. j .. " W is the default's")
    T.near(vs[j].goCost, 30 * vs[j].crash + 5 * vs[j].near + (1 - vs[j].done) * (3 + W), 1e-9)
    T.eq(vs[j].go, vs[j].goCost < W)
  end
  -- the candidates' own wait differs (the golden wait head has option weights), but only the default's counts
  T.ok(vs[1].wait ~= vs[3].wait)
  -- a default without a verdict (missing inputs): nothing is chosen, though the second would go
  local j, v2 = PN.choose(m, {{x = {v = 20}, side = "far"}, {x = x, side = "far"}})
  T.eq(j, nil)
  T.eq(v2[1], nil)
  T.ok(v2[2])
end)
