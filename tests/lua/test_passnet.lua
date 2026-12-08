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
  refused("feature version", function(m) m.mfv = 3 end, "feature version")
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
