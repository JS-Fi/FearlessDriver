-- L4a: the bend shadow log on the fake car and on scripted limiter frames.
local T = require("testlib")
local H = require("ge_drive")

local DT = 0.1
local KEYS = {"bend", "betaR", "mode", "path", "plan", "prof", "t"}

local function onRun(test)
  local game = H.newGame({})
  H.startOwn(game)
  local own = H.vown(game)
  local st, veh = own.debugState(), own.debugVeh()
  local saved = {}
  for _, key in ipairs(KEYS) do saved[key] = st[key] end
  st.bend, st.mode, st.t = nil, "drive", 0
  st.path = game.venv.require("fearless/path").build({{x = 0, y = 0}, {x = 0, y = 40}}, {step = 40})
  st.prof = {lim = {"curve", "curve"}, v = {20, 20}, vLimit = {20, 20}, endS = 40}
  local logs = {}
  local c = {send = function(kind, id, fields)
    if kind == "bend" then
      T.eq(id, st.runId, "bend run id")
      logs[#logs + 1] = fields
    end
  end}
  local function frame(s, plan, speed, i, y)
    st.t, st.plan = st.t + DT, plan or {}
    veh.bendStep(c, {u = speed, r = -0.5, rx = 0, ry = y}, DT,
      s and {s = s, i = i or 1} or nil, {accel = 3, lat = 4})
  end
  local ok, err = pcall(test, logs, frame, st, own, c, game)
  for _, key in ipairs(KEYS) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

local function drive(segments, stub)
  local game = H.newGame({segments = segments})
  if stub then H.vown(game).debugVeh().bendStep = function() end end
  H.startOwn(game)
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "parked" end, 2400), H.trail(game))
  for _, input in ipairs(game.inputLog) do input.value = string.format("%a", input.value) end
  return H.events(game, "bend"), game.inputLog
end

T.test("vown bend: one tightening curve logged and identical controls with logging disabled", function()
  local track = {{len = 150}, {r = 80, deg = 40}, {r = 30, deg = 65}, {len = 150}}
  -- As in test_vown_centre, different JIT trace histories can change the
  -- last bits between otherwise identical simulated runs.
  local wasJitOn = jit.status()
  jit.flush()
  jit.off()
  local ok, logs, inputs, muted, control = pcall(function()
    local logged, withLog = drive(track)
    local unlogged, withoutLog = drive(track, true)
    return logged, withLog, unlogged, withoutLog
  end)
  if wasJitOn then jit.on() end
  if not ok then error(logs, 0) end
  T.eq(#logs, 1)
  local f = logs[1].rec
  T.ok(f.len >= 5 and f.dur > 0, "bend extent")
  T.ok(f.k_max > f.k_in, "tightening arc")
  T.ok(f.peak_at > 0.5, "peak in the second half of the tightening arc")
  T.ok(f.brake_len > 0 and f.s_arc > f.s, "braking approach before the arc")
  T.near(f.brake_len, f.s_arc - f.s, 0.02)
  T.ok(f.v_app_max > f.v_entry, "slows from the approach into the arc")
  T.ok(f.v_pred > 0 and f.s_pred_len > 0, "entry prediction")
  T.ok(f.v_min <= f.v_max, "observed speed range")
  T.eq(f.slid, false)
  T.eq(#muted, 0)
  T.deepEq(inputs, control, "exact input writes across the whole run")
end)

T.test("vown bend: a constant-radius arc does not tighten toward the exit", function()
  local logs = drive({{len = 150}, {r = 35, deg = 100}, {len = 150}})
  T.eq(#logs, 1)
  local f = logs[1].rec
  T.near(f.k_in, f.k_max, 0.005, "entry curvature near the arc maximum")
  T.ok(f.peak_at < 0.8, "peak is not at the exit")
end)

T.test("vown bend: a straight drive produces no bend", function()
  local logs = drive({{len = 200}})
  T.eq(#logs, 0)
end)

T.test("vown bend: flicker and final debounce keep one bend with the last curve endpoint", function()
  onRun(function(logs, frame, st)
    st.path = {pts = {{s = 0, z = 0, k = 0}, {s = 5, z = 1, k = -0.02},
      {s = 8, z = 1.6, k = -0.05}, {s = 13, z = 2.6, k = -0.03},
      {s = 30, z = 6, k = -0.03}, {s = 40, z = 8, k = 0}}}
    st.prof = {lim = {"none", "curve", "curve", "curve", "curve", "curve"},
      v = {20, 15, 11, 12, 9, 2}, vLimit = {20, 20, 11, 12, 9.04, 2}, endS = 30}
    st.betaR = math.rad(-12)
    frame(2, {lim = "curve", v = 8, slide = 0.2, surf = "ASPHALT", kl = 0.85, c = 0.7}, 20)
    st.betaR = math.rad(-6)
    frame(5, {lim = "curve", k_path = 0.2, v = 13, surf = "ASPHALT"}, 12, 1)
    frame(8, {lim = "curve", v = 12, surf = "ASPHALT"}, 11, 3)
    frame(10, {lim = "crest"}, 10, 3)
    T.eq(#logs, 0)
    frame(13, {lim = "curve", v = 10, surf = "DIRT_DUSTY"}, 9, 4)
    st.prof.vLimit[5] = 20
    frame(14, {lim = "curve", v = 13, surf = "DIRT_DUSTY"}, 18, 4)
    for i = 1, 3 do frame(14 + i) end
    T.eq(#logs, 0, "still in the debounce at 0.2 s")
    frame(18)
    T.eq(#logs, 1)
    local f = logs[1]
    T.eq(f.s, 2)
    T.eq(f.s_arc, 5, "an interior knot uses the next profile sample")
    T.eq(f.brake_len, 3)
    T.eq(f.len, 9, "a ramp inside the arc stays in the arc")
    T.eq(f.dur, 0.4)
    T.near(f.dz, 1.8, 0.01)
    T.eq(f.k_in, 0.02)
    T.eq(f.k_max, 0.05)
    T.eq(f.k_out, 0.03)
    T.eq(f.peak_at, 0.33)
    T.eq(f.crest, true)
    T.eq(f.surf, "ASPHALT")
    T.eq(f.surf_n, 2)
    T.eq(f.v_pred, 9, "include the profile sample at endS")
    T.eq(f.s_pred_len, 28)
    T.eq(f.v_plan_min, 8)
    T.eq(f.v_entry, 12)
    T.eq(f.v_app_max, 20)
    T.eq(f.v_min, 9)
    T.eq(f.v_max, 18)
    T.eq(f.ay_max, 9)
    T.eq(f.beta_max, 6)
    T.eq(f.slide_max, 0.2)
    T.eq(f.slid, true)
    T.eq(f.kl, 0.85)
    T.eq(f.conf, 0.7)
    T.eq(f.lat_lim, 4)
    T.eq(f["end"], nil)
  end)
end)

T.test("vown bend: run end flushes a bend and counts only new learning loss notifications", function()
  onRun(function(logs, frame, st, own, c, game)
    local lrn = game.venv.fearless_vlearn
    lrn.step(st.runId, c, {dt = 0})
    local learn = lrn.debugState()
    learn.lossN, learn.lossKind, learn.lossWhy = 2, "loss", "beta"
    st.prof.vLimit[2] = 30
    frame(10, {lim = "curve"})
    learn.lossN, learn.lossWhy = 3, "line"
    frame(11, {lim = "curve"})
    st.prof.vLimit[2] = 20
    learn.lossN, learn.lossKind, learn.lossWhy = 5, "probe_abort", "speed"
    frame(15, {lim = "curve"})
    frame(21, {lim = "curve"})
    own.stopped({id = st.runId}, c)
    T.eq(#logs, 1)
    T.eq(logs[1]["end"], true)
    T.eq(logs[1].loss_n, 1)
    T.eq(logs[1].probe_n, 2, "the jump belongs to the reported kind")
    T.deepEq(logs[1].loss_why, {"line"})
    T.eq(logs[1].slid, true)
    T.eq(logs[1].v_pred, 20)
    T.eq(logs[1].dz, 0)
    T.eq(logs[1].pw, nil)
  end)
end)

T.test("vown bend: a probe abort alone does not mark a slide", function()
  onRun(function(logs, frame, st, own, c, game)
    local lrn = game.venv.fearless_vlearn
    lrn.step(st.runId, c, {dt = 0})
    frame(0, {lim = "curve"})
    local learn = lrn.debugState()
    learn.lossN, learn.lossKind, learn.lossWhy = 1, "probe_abort", "speed"
    frame(5, {lim = "curve"})
    own.debugVeh().bendEnd(c)
    T.eq(logs[1].loss_n, 0)
    T.eq(logs[1].probe_n, 1)
    T.deepEq(logs[1].loss_why, {})
    T.eq(logs[1].slid, false)
  end)
end)

T.test("vown bend: the end uses the contact surface without changing the power envelope", function()
  onRun(function(logs, frame, st, own, c, game)
    local lrn, veh = game.venv.fearless_vlearn, own.debugVeh()
    lrn.step(st.runId, c, {dt = 0})
    lrn.debugState().contact = {surf = "ASPHALT", total = 100, loads = {ASPHALT = 100}}
    local env = veh.PW.new()
    for _ = 1, veh.PW.N_MIN do veh.PW.addFloor(env, 10, 6, "asphalt") end
    veh.powerEnv = env
    frame(10, {lim = "curve"}, 15)
    frame(20, {lim = "curve"}, 10)
    own.stopped({id = st.runId}, c)
    T.eq(#logs, 1)
    T.eq(logs[1].pw, 5, "surface floor at v_min, capped by entry traction")
    T.eq(veh.powerEnv, env, "same envelope")
    T.eq(env.ver, veh.PW.N_MIN, "no new envelope samples")
  end)
end)

T.test("vown bend: a route window rebase preserves the travelled arc length", function()
  onRun(function(logs, frame, st, own, c, game)
    local path = game.venv.require("fearless/path")
    st.prof.vLimit[2] = 30
    frame(10, {lim = "curve"})
    st.path = path.build({{x = 0, y = 14}, {x = 0, y = 54}}, {step = 40})
    st.prof.vLimit[2] = 20
    frame(2, {lim = "curve"}, nil, nil, 16)
    st.path = path.build({{x = 0, y = 20}, {x = 0, y = 60}}, {step = 40})
    frame(2, {lim = "curve"}, nil, nil, 22)
    own.debugVeh().bendEnd(c)
    T.eq(logs[1].s, 10)
    T.eq(logs[1].s_arc, 16)
    T.eq(logs[1].brake_len, 6)
    T.eq(logs[1].len, 6)
  end)
end)

T.test("vown bend: leaving drive closes a qualifying bend and discards a short one", function()
  onRun(function(logs, frame, st, own, c)
    st.prof.vLimit[2] = 30
    frame(1, {lim = "curve"})
    frame(8, {lim = "curve"})
    own.debugVeh().bendEnd(c)
    T.eq(#logs, 0, "approach without an arc")
    st.prof.vLimit[2] = 20
    frame(0, {lim = "curve"})
    frame(4.99, {lim = "curve"})
    own.debugVeh().bendEnd(c)
    T.eq(#logs, 0)
    frame(10, {lim = "curve"})
    frame(15, {lim = "curve", slide = 0.2})
    own.beginStop({id = st.runId}, "ge_stop", c)
    T.eq(#logs, 1)
    T.eq(logs[1]["end"], "mode")
    T.eq(logs[1].slide_max, 0.2)
    T.eq(logs[1].slid, true)
  end)
end)
