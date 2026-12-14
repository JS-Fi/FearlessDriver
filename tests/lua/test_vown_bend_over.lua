-- q103 phase 2: the bend overshoot above 100 % (docs/briefs/q103_level.md, "Above 100 %"): the draw per bend, the
-- (1 + f) lateral scale of the plan, the learning rule (a loss in the episode is not learned) and the pause.
local T = require("testlib")
local H = require("ge_drive")
local json = require("json")

local TRACK = {{len = 150}, {r = 40, deg = 70}, {len = 150}}

-- A bend drive at `level`; draw: the value the bend draw gets (nil: the run's own rng, as it is). Returns the game,
-- the state, the draw count and the lowest planned speed where the curve binds.
local function bendDrive(level, draw, track)
  local game = H.newGame({segments = track or TRACK})
  H.main(game).setLevel(level, true)
  H.startOwn(game)
  local st = H.vown(game).debugState()
  local calls, vMin = 0, math.huge
  if draw ~= nil and st.explore then
    st.explore.rng = function() calls = calls + 1 return draw end
  end
  local n = H.stepUntil(game, function(g)
    local plan = H.vown(g).plan()
    if plan and plan.lim == "curve" and plan.v then vMin = math.min(vMin, plan.v) end
    return H.geState(g) == "parked"
  end, 2400)
  T.ok(n, H.trail(game))
  return game, st, function() return calls end, vMin
end

T.test("bend over: level 100 draws nothing and logs nothing", function()
  local game, st, calls = bendDrive(100, 0)
  T.eq(st.explore, nil)
  T.eq(calls(), 0)
  T.eq(#H.events(game, "bend_over"), 0)
  T.eq(st.bendOver, nil)
end)

T.test("bend over: level 150 with a forced draw asks 1.15 x the lateral limit (q162: the 1.15 grip share x 1.15 over) in the bend, logs start and end", function()
  local _, _, _, vBase = bendDrive(100)
  T.ok(vBase < 40, "the bend binds")
  local game, st, calls, vOver = bendDrive(150, 0)
  T.eq(calls(), 1, "one draw for the one bend")
  local ev = H.events(game, "bend_over")
  T.eq(#ev, 2)
  T.eq(ev[1].rec.phase, "start")
  T.eq(ev[1].rec.f, 0.15)
  T.eq(ev[1].rec.level, 150)
  T.ok(ev[1].rec.v > 5)
  T.eq(ev[2].rec.phase, "end")
  T.ok(ev[2].rec.result == "clean" or ev[2].rec.result == "loss")
  T.ok(ev[2].rec.dur > 1)
  T.eq(st.bendOver, nil, "the episode is over")
  -- v^2 = a_lat / k: the slowest planned bend speed rises by sqrt(1.15 share x 1.15 over) = 1.15
  local ratio = vOver / vBase
  T.near(ratio, 1.15, 0.03, "bend speed ratio " .. ratio)
  -- the control: a draw above p (0.6) is no experiment
  local g2, _, c2, vNo = bendDrive(150, 0.9)
  T.eq(c2(), 1)
  T.eq(#H.events(g2, "bend_over"), 0, "not drawn: no event")
  T.near(vNo / vBase, math.sqrt(1.15), 0.02, "no draw: only the permanent q162 share")
end)

-- The unit frames: a run whose state is scripted, no driving ----------------------------------------------------

local function unitRun(level, u)
  local game = H.newGame({})
  H.startOwn(game)
  local own = H.vown(game)
  local st, veh = own.debugState(), own.debugVeh()
  local lrn = game.venv.fearless_vlearn
  lrn.step(st.runId, {send = function() end}, {dt = 0})
  local draws = 0
  st.level, st.mode, st.t, st.pass, st.ev, st.man = level, "drive", 100, nil, nil, nil
  st.bendOver, st.bendEp, st.bendLate, st.bendPauseT = nil, nil, nil, nil
  local spec = veh.LV.of(level).explore
  st.explore = spec and {p = spec.p, rng = function() draws = draws + 1 return u end, meetings = {}, passFlex = {}} or nil
  local ev = {}
  local c = {send = function(kind, _, f) ev[#ev + 1] = {kind = kind, f = f} end, sendError = error}
  local function frame(lim, dt)
    st.t = st.t + (dt or 0.1)
    veh.bendOverStep(c, lim, 20)
  end
  local function events() local out = {} for _, e in ipairs(ev) do if e.kind == "bend_over" then out[#out + 1] = e.f end end return out end
  return {game = game, st = st, veh = veh, own = own, lrn = lrn, c = c, frame = frame, events = events, draws = function() return draws end}
end

local function bendFor(r, secs) for _ = 1, secs * 10 do r.frame("curve") end end
local function straightFor(r, secs) for _ = 1, secs * 10 do r.frame("none") end end

T.test("bend over: one draw per bend; the episode ends 1 s after the last curve frame", function()
  local r = unitRun(150, 0)
  r.frame("none")
  T.eq(r.draws(), 0)
  bendFor(r, 2)
  T.eq(r.draws(), 1, "the rising edge draws once, not per frame")
  T.eq(r.st.bendOver.f, 0.15)
  r.frame("none")
  r.frame("curve") -- a flicker inside the hold: the same bend
  straightFor(r, 0.5)
  T.ok(r.st.bendOver, "still on inside the 1 s hold")
  straightFor(r, 1)
  T.eq(r.st.bendOver, nil)
  T.eq(r.draws(), 1)
  local e = r.events()
  T.eq(#e, 2)
  T.eq(e[1].phase, "start")
  T.eq(e[2].phase, "end")
  T.eq(e[2].result, "clean")
  bendFor(r, 1)
  T.eq(r.draws(), 2, "the next bend draws again")
end)

T.test("bend over: levels 110 / 130 / 150 ask +3 / +9 / +15 % (q162); a draw over p and level 100 ask nothing", function()
  for _, case in ipairs({{110, 0.03}, {130, 0.09}, {150, 0.15}}) do
    local r = unitRun(case[1], 0)
    bendFor(r, 1)
    T.eq(r.st.bendOver and r.st.bendOver.f, case[2])
  end
  local r = unitRun(110, 0.9) -- p 0.25
  bendFor(r, 1)
  T.eq(r.st.bendOver, nil)
  T.eq(r.draws(), 1)
  r = unitRun(100, 0)
  bendFor(r, 1)
  T.eq(r.st.bendOver, nil)
  T.eq(r.draws(), 0, "no rng use at 100 %")
  T.eq(#r.events(), 0)
end)

T.test("bend over: no draw without learning, under a manoeuvre, a live pass or a menu cap", function()
  for _, set in ipairs({
    function(r) r.st.frozen = true end,
    function(r) r.st.cap = 0.8 end,
    function(r) r.st.pass = {} end,
    function(r) r.st.profile = nil end,
  }) do
    local r = unitRun(150, 0)
    local frozen, cap, pass, profile = r.st.frozen, r.st.cap, r.st.pass, r.st.profile
    set(r)
    bendFor(r, 1)
    T.eq(r.st.bendOver, nil)
    T.eq(r.draws(), 0)
    r.st.frozen, r.st.cap, r.st.pass, r.st.profile = frozen, cap, pass, profile
  end
end)

T.test("bend over: the scale is the plan's lateral limit only; the probe search is off in the episode", function()
  local r = unitRun(150, 0)
  bendFor(r, 1)
  T.ok(r.st.profDirty, "the plan is rebuilt with the extra")
  T.eq(r.st.bendOver.f, 0.15)
end)

T.test("bend over: a level change inside an episode: a raise keeps its f, a lower or none ends it at once", function()
  local r = unitRun(110, 0)
  bendFor(r, 1)
  T.eq(r.st.bendOver and r.st.bendOver.f, 0.03)
  r.own.setLevel({id = r.st.runId}, r.c, 150)
  T.eq(r.st.level, 150)
  T.eq(r.st.bendOver and r.st.bendOver.f, 0.03, "a raise: the running episode keeps its f")
  straightFor(r, 1.2)
  T.eq(r.st.bendOver, nil)
  bendFor(r, 1)
  T.eq(r.st.bendOver and r.st.bendOver.f, 0.15, "the next draw uses the new level's extra")
  for _, to in ipairs({100, 110, 130}) do
    r = unitRun(150, 0)
    bendFor(r, 1)
    T.ok(r.st.bendOver)
    r.st.profDirty = false
    r.own.setLevel({id = r.st.runId}, r.c, to)
    T.eq(r.st.level, to)
    T.eq(r.st.bendOver, nil, "150 -> " .. to .. ": ended")
    T.ok(r.st.profDirty, "the plan is rebuilt unscaled")
    local e = r.events()
    T.eq(e[#e].phase, "end")
    T.eq(e[#e].why, "level")
  end
end)

T.test("bend over: a loss in the episode pauses the draws for 30 s; a clean one does not", function()
  local r = unitRun(150, 0)
  local lrn = r.lrn.debugState()
  bendFor(r, 1)
  lrn.lossN, lrn.lossKind, lrn.lossWhy = 1, "loss", "slide_lost"
  r.frame("curve")
  local tLoss = r.st.t
  straightFor(r, 1.2)
  local e = r.events()
  T.eq(e[#e].phase, "end")
  T.eq(e[#e].result, "loss")
  local n = r.draws()
  bendFor(r, 1)
  T.eq(r.draws(), n, "paused: no draw (no rng use)")
  T.eq(r.st.bendOver, nil)
  straightFor(r, 2)
  r.st.t = tLoss + 29.5
  bendFor(r, 0.4)
  T.eq(r.draws(), n, "still paused at 29.5 s")
  straightFor(r, 1.2)
  r.st.t = tLoss + 30.5
  bendFor(r, 1)
  T.eq(r.draws(), n + 1, "the pause is over")
  T.ok(r.st.bendOver)
  -- the control: a clean episode leaves no pause
  local q = unitRun(150, 0)
  bendFor(q, 1)
  straightFor(q, 1.2)
  bendFor(q, 1)
  T.eq(q.draws(), 2)
end)

T.test("bend over: a slide_lost that arrives within the grace after the bend pauses too, one after it does not", function()
  local r = unitRun(150, 0)
  local lrn = r.lrn.debugState()
  bendFor(r, 1)
  straightFor(r, 1.2)
  T.eq(r.st.bendOver, nil)
  lrn.lossN, lrn.lossKind = 1, "loss"
  straightFor(r, 1)
  local e = r.events()
  T.eq(e[#e].phase, "late_loss")
  local n = r.draws()
  bendFor(r, 1)
  T.eq(r.draws(), n, "paused")
  local q = unitRun(150, 0)
  local lq = q.lrn.debugState()
  bendFor(q, 1)
  straightFor(q, 1.2)
  straightFor(q, 2.5)
  lq.lossN, lq.lossKind = 1, "loss"
  straightFor(q, 0.2)
  bendFor(q, 1)
  T.eq(q.draws(), 2, "a loss long after the grace is not the episode's")
end)

-- The learning rule: vlearn drops the losses of an overshoot window -------------------------------------------------

-- A run whose vlearn steps are scripted: L.step gives the observations queued with `frame`, the profile is learned
-- through the real GRIP.apply.
local function learnRun()
  local game = H.newGame({})
  H.startOwn(game)
  local st = H.vown(game).debugState()
  local lrn = game.venv.fearless_vlearn
  local L = game.venv.require("fearless/learn")
  local GRIP = game.venv.require("fearless/grip")
  local PR = game.venv.require("fearless/profile")
  local profile = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  local ev, queued = {}, {}
  local c = {send = function(kind, _, f) ev[#ev + 1] = {kind = kind, f = f} end, sendError = error, simDt = 0.1}
  lrn.step(st.runId, c, {dt = 0})
  L.step = function(ls, _, dt) ls.t = ls.t + dt local out = queued queued = {} return out end
  L.finish = function() return {} end
  local R = {ev = ev, profile = profile, GRIP = GRIP, lrn = lrn}
  -- one frame: f = the episode's extra (nil: none)
  function R.frame(f, id, obs)
    queued = obs or {}
    lrn.step(st.runId, c, {src = "own", dt = 0.1, profile = profile, over = f, overId = id, cap = 1})
  end
  function R.run(secs, f, id) for _ = 1, secs * 10 do R.frame(f, id) end end
  function R.json() return json.encode(profile) end
  function R.skip() return lrn.debugState().s.skip.bend_over end
  function R.now() return lrn.debugState().s.t end
  function R.state() return lrn.debugState() end
  function R.obs(what)
    local out = {}
    for _, e in ipairs(ev) do if e.kind == "learn_obs" and e.f.what == what then out[#out + 1] = e.f end end
    return out
  end
  return R
end

local function steady(a)
  return {kind = "steady", dir = "lat", bin = 2, surf = "ASPHALT", a = a, atLimit = true, src = "own", v = 15}
end
local function loss(why, lost)
  return {kind = "loss", dir = "lat", bin = 2, surf = "ASPHALT", a0 = 6, why = why, lost = lost, src = "own", v = 15, mu = 1}
end

local function seeded()
  local R = learnRun()
  R.frame(nil, nil, {steady(6)})
  T.ok(R.GRIP.limit(R.profile, "ASPHALT", "lat", 15).k > 0, "a lateral limit is learned")
  return R
end

T.test("bend over learn: a slide credit logs why it cannot raise est and still credits c", function()
  local R = learnRun()
  R.frame(nil, nil, {{kind = "steady", dir = "lat", bin = 2, surf = "DIRT", a = 3, atLimit = true,
    src = "own", v = 20, mu = 0.65}})
  local b = R.profile.surfaces.DIRT.lat[2]
  local est, c = b[R.GRIP.EST], b[R.GRIP.C]
  R.run(1, 0.1, 1)
  local t0 = R.now() - 0.5
  R.run(1)
  R.frame(nil, nil, {{kind = "slide_credit", ctl = "ok", dir = "lat", bin = 2, surf = "DIRT", src = "own",
    mu = 0.65, v = 20, a0 = 5, aEvidence = 5, t0 = t0, aPath = 4, bend = 1,
    beta_max = 6, line_max = 0.1, v_loss = 0, lim_share = 1, cs_max = 0.1, tcs_min = 1}})
  T.eq(R.obs("slide_credit")[1].noRaise, "bend_over")
  T.eq(b[R.GRIP.EST], est)
  T.near(b[R.GRIP.C], c + R.GRIP.C_SLIDE, 1e-9)
end)

T.test("bend over learn: a slide loss inside the episode leaves the grip profile unchanged and is counted", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local before = R.json()
  R.frame(0.1, 1, {loss("slide_lost", true)})
  T.eq(R.json(), before, "profile untouched")
  T.eq(R.skip(), 1)
  local o = R.obs("loss")[1]
  T.eq(o.skip, "bend_over")
  T.eq(o.over, 0.1)
  -- every loss kind: a cost slide, a beta / line / yaw loss and a probe abort
  for _, why in ipairs({"slide_cost", "beta", "line", "yaw", "countersteer", "sat"}) do
    R.frame(0.1, 1, {loss(why)})
  end
  R.frame(0.1, 1, {{kind = "probe_abort", dir = "lat", bin = 2, surf = "ASPHALT", why = "speed", src = "own", v = 15}})
  T.eq(R.json(), before, "no loss kind moves the profile")
  T.eq(R.skip(), 8)
end)

T.test("bend over learn: a lateral loss that started inside the episode is dropped when told late; one that started after it is learned", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local before = R.json()
  R.run(5)
  R.frame(nil, nil, {loss("beta", true)})
  R.obs("loss")[1].t0 = nil -- (no onset known: told at 5 s after the window, learned)
  T.ok(R.json() ~= before, "no onset inside a window: learned as today")
  local R2 = seeded()
  R2.run(1, 0.1, 1)
  local b2 = R2.json()
  local o = loss("slide_lost", true)
  o.t0 = R2.now() - 0.5
  R2.run(5)
  R2.frame(nil, nil, {o})
  T.eq(R2.json(), b2, "started inside the episode, told 5 s later: dropped")
  T.eq(R2.skip(), 1)
  local o2 = loss("slide_lost", true)
  o2.t0 = R2.now() + 0.1 -- the next bend, normal grip
  R2.frame(nil, nil, {o2})
  T.ok(R2.json() ~= b2, "started after the window: learned")
  T.eq(R2.skip(), 1)
end)

T.test("bend over learn: an ABS / brake loss told in the window is learned", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local o = {kind = "loss", dir = "brake", bin = 2, surf = "ASPHALT", a0 = 9, aPlan = 9, why = "abs", src = "own", v = 15, mu = 1}
  R.frame(0.1, 1, {o})
  T.eq(R.skip(), nil, "not counted as an overshoot loss")
  T.eq(R.obs("loss")[1].skip, nil)
end)

T.test("bend over learn: a slide born on the episode's ending frame keeps its late loss out", function()
  local R = seeded()
  R.run(0.5, 0.1, 1)
  local st = R.state()
  -- the ending frame still carries over; the first slide sign comes on it
  R.frame(nil, nil, nil)
  st.s.slide = nil
  local before = R.json()
  R.frame(0.1, 1)
  st.s.slide = {phase = "cand", t0 = R.now() - 0.1}
  local e = st.s.slide
  R.run(3)
  st.s.slide = e
  R.run(1)
  st.s.slide = nil
  local o = loss("slide_lost", true)
  o.t0 = e.t0
  R.run(3)
  R.frame(nil, nil, {o})
  T.eq(R.json(), before, "the slide began inside the episode: dropped however late")
  T.eq(R.skip(), 1)
  T.eq(R.obs("loss")[1].skip, "bend_over")
end)

T.test("bend over learn: the steady periods of an episode with a slide or a loss are dropped, a clean episode's are learned", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local st = R.state()
  local t0 = R.now()
  st.s.slide = {phase = "open", t0 = t0 + 0.1}
  R.run(1, 0.1, 1) -- the slide born in the episode
  R.run(1)
  local before = R.json()
  local pre = steady(6.9)
  pre.t1 = t0 - 0.2 -- ended before the slide: its own evidence
  local rec = steady(7.2)
  rec.t1 = R.now() - 0.3 -- the recovery
  R.frame(nil, nil, {rec})
  T.eq(R.json(), before, "the recovery's steady: dropped")
  T.eq(R.skip(), 1)
  st.s.slide = nil
  R.frame(nil)
  rec = steady(7.4)
  rec.t1 = R.now() - 0.1 -- the slide was open then
  R.frame(nil, nil, {rec})
  T.eq(R.json(), before, "told after the slide ended, but its samples fell in it: dropped")
  local after = steady(6.5)
  after.t1 = R.now() + 0.2
  R.run(1)
  after.t1 = R.now()
  R.frame(nil, nil, {after})
  T.eq(R.skip(), 2, "a steady that ended after the slide is not dropped")
  -- the sign of a loss does the same
  local Q = seeded()
  Q.run(1, 0.1, 1)
  local lo = loss("line")
  lo.t0 = Q.now() - 0.4
  Q.frame(0.1, 1, {lo})
  local bq = Q.json()
  local s1 = steady(7.5)
  s1.t1 = Q.now()
  Q.frame(nil, nil, {s1})
  T.eq(Q.json(), bq, "a steady after a loss in the episode: dropped")
end)

T.test("bend over learn: a clean overshoot bend raises the grip through the steady path as today", function()
  local R = seeded()
  local plain = seeded()
  R.run(1, 0.1, 1)
  plain.run(1)
  R.frame(0.1, 1, {steady(6.6)})
  plain.frame(nil, nil, {steady(6.6)})
  T.eq(R.json(), plain.json(), "the same steady, the same profile")
  T.eq(R.skip(), nil)
  T.eq(R.obs("steady")[2].skip, nil)
end)

T.test("bend over learn: the same loss without an episode is learned as today; an old window is forgotten", function()
  local R = seeded()
  local before = R.json()
  R.frame(nil, nil, {loss("slide_lost", true)})
  T.ok(R.json() ~= before, "the profile took the loss")
  T.eq(R.skip(), nil)
  T.eq(R.obs("loss")[1].skip, nil)
  local Q = seeded()
  Q.run(1, 0.1, 1)
  Q.run(40)
  local b2 = Q.json()
  Q.frame(nil, nil, {loss("beta")})
  T.ok(Q.json() ~= b2, "the old window is forgotten")
end)

-- Two bends, one draw each --------------------------------------------------------------------------------------------

T.test("bend over: the next bend's braking on the straight between is its own bend with its own draw (unit)", function()
  local r = unitRun(150, 0)
  -- the first bend binds at s 100; the car passes it and the plan already brakes for the bend at s 160
  for i = 1, 20 do r.frame("curve", 0.1) r.veh.bendOverStep(r.c, "curve", 20, 100 + i) end
  T.eq(r.draws(), 1)
  T.eq(r.st.bendOver.id, 1)
  r.veh.bendOverStep(r.c, "curve", 20, 160) -- the binding bend jumped ahead
  T.eq(r.draws(), 2, "a new draw")
  T.eq(r.st.bendOver.id, 2)
  local e = r.events()
  local ends = 0
  for _, x in ipairs(e) do if x.phase == "end" then ends = ends + 1 T.eq(x.why, "next_bend") end end
  T.eq(ends, 1, "the first episode ended at the jump")
  -- moving on inside one bend (a few metres a frame) is the same bend
  for i = 1, 30 do r.veh.bendOverStep(r.c, "curve", 20, 160 + i * 0.5) end
  T.eq(r.draws(), 2)
  T.eq(r.st.bendOver.id, 2)
end)

T.test("bend over: two bends close together, braking for the second one keeps lim curve: two draws, two episodes", function()
  -- (a wide bend, 30 m, a tight one: the plan brakes for the second one before the first ends, lim stays curve)
  local track = {{len = 150}, {r = 60, deg = 50}, {len = 30}, {r = 30, deg = 60}, {len = 100}}
  local game, st, calls = bendDrive(150, 0, track)
  local starts, ends = 0, 0
  for _, ev in ipairs(H.events(game, "bend_over")) do
    if ev.rec.phase == "start" then starts = starts + 1 end
    if ev.rec.phase == "end" then ends = ends + 1 end
  end
  T.eq(starts, 2, "one start per bend")
  T.eq(ends, 2)
  T.eq(calls(), 2)
  T.eq(st.bendOver, nil)
end)

-- The scale is the bend speed's only (the friction ellipse and the guard's plan keep the real limit) -------------------

local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local PATH = require("fearless/path")
local SP = require("fearless/speed")

T.test("bend over: the friction ellipse keeps the real lateral limit; the stop's braking target is the same with the scale", function()
  -- a 90 degree arc, R 100 m, the stop at its end: the braking ramp runs along the curve
  local pts = {}
  for x = 0, 100, 5 do pts[#pts + 1] = {x = x, y = 0} end
  local m = 40
  for j = 1, m do
    local th = math.pi / 2 * j / m
    pts[#pts + 1] = {x = 100 + 100 * math.sin(th), y = -100 + 100 * math.cos(th)}
  end
  local path = PATH.build(pts)
  local function prof(scale, ellipse)
    local base = function() return 7 end
    local scaled = function() return 7 * scale end
    return SP.profile(path, {aLat = scaled, aLatEllipse = ellipse and base or nil, aBrake = SP.const(8), aAccel = SP.const(3),
      stopS = path.length, vMax = 40, v0 = 20, sStart = 0})
  end
  local s30 = path.length - 30
  local plain = SP.at(path, prof(1, true), s30)
  local scaled = SP.at(path, prof(1.1, true), s30)
  T.near(scaled, plain, 1e-6, "same braking target 30 m before the stop")
  local old = SP.at(path, prof(1.1, false), s30)
  T.ok(old > plain + 0.05, "the control: the ellipse on the scaled limit gave more braking grip (" .. old .. " vs " .. plain .. ")")
  -- the bend speed itself does rise by sqrt(1.1)
  local i = 70
  local lP, lS = prof(1, true).vLimit[i], prof(1.1, true).vLimit[i]
  T.near(lS / lP, math.sqrt(1.1), 0.001, "the bend's static limit ratio " .. lS / lP)
end)

T.test("bend over: the frame that ends the episode still tells the learning its scale", function()
  local game = H.newGame({segments = TRACK})
  H.main(game).setLevel(150, true)
  H.startOwn(game)
  local own = H.vown(game)
  local st = own.debugState()
  st.explore.rng = function() return 0 end
  local lrn = game.venv.fearless_vlearn
  local orig, seq = lrn.step, {}
  lrn.step = function(id, c, info)
    seq[#seq + 1] = {over = info and info.over, on = st.bendOver ~= nil, scaled = (st.profOver or 0) > 0}
    return orig(id, c, info)
  end
  local n = H.stepUntil(game, function(g) return H.geState(g) == "parked" end, 2400)
  T.ok(n, H.trail(game))
  local ended
  for i = 2, #seq do
    if seq[i - 1].on and not seq[i].on then ended = i break end
  end
  T.ok(ended, "the episode ended")
  T.eq(seq[ended].over, 0.15, "the ending frame's plan was still scaled: over is told")
  T.eq(seq[ended + 1].over, nil, "the next frame's plan is rebuilt unscaled")
  T.ok(seq[ended].scaled, "the ending frame's plan is the scaled one")
  T.eq(seq[ended + 1].scaled, false)
  for i = 1, #seq do T.ok(not (seq[i].over and not seq[i].scaled), "over only with a scaled plan") end
end)

-- q103 re-review: the wish profile, the ms rounding, the overlapping steady -------------------------------------------

T.test("bend over: a pass's wish profile (VEH.wishProf) leaves the live plan's scale mark; the next learn input still carries it", function()
  local game = H.newGame({segments = TRACK})
  H.main(game).setLevel(150, true)
  H.startOwn(game)
  local own = H.vown(game)
  local st, veh = own.debugState(), own.debugVeh()
  st.explore.rng = function() return 0 end
  local n = H.stepUntil(game, function() return st.bendOver ~= nil and st.profOver ~= nil end, 2400)
  T.ok(n, H.trail(game))
  local over, id = st.profOver, st.profOverId
  T.eq(over, 0.15)
  T.ok(id, "the live plan is marked with the episode id")
  local prof = veh.wishProf(st.path, 10, 20)
  T.ok(prof, "the wish profile is built")
  T.eq(st.profOver, over, "the hypothetical profile did not clear the live scale")
  T.eq(st.profOverId, id)
  local lrn = game.venv.fearless_vlearn
  local orig, told = lrn.step, nil
  lrn.step = function(rid, c, info)
    told = {over = info and info.over, id = info and info.overId}
    return orig(rid, c, info)
  end
  H.step(game)
  lrn.step = orig
  T.ok(told, "the learning was stepped")
  T.eq(told.over, 0.15, "the next frame's learn input carries the scale")
  T.eq(told.id, id)
end)

T.test("bend over learn: the ms-rounded onset just after the window's end is the window's; a slide 50 ms after is not", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local w = R.state().overWins[1]
  local before = R.json()
  local o = loss("slide_lost", true)
  o.t0 = w.t1 + 0.0004 -- learn.lua rounds the onset to ms: it could land just after the last carried frame
  R.run(3)
  R.frame(nil, nil, {o})
  T.eq(R.json(), before, "within the rounding: dropped")
  T.eq(R.skip(), 1)
  local R2 = seeded()
  R2.run(1, 0.1, 1)
  local w2 = R2.state().overWins[1]
  local b2 = R2.json()
  local o2 = loss("slide_lost", true)
  o2.t0 = w2.t1 + 0.05
  R2.run(3)
  R2.frame(nil, nil, {o2})
  T.ok(R2.json() ~= b2, "50 ms after the window: learned")
  T.eq(R2.skip(), nil)
end)

T.test("bend over learn: a steady period that starts inside the recovery and ends after it is dropped, one starting after it is learned", function()
  local R = seeded()
  R.run(1, 0.1, 1)
  local st = R.state()
  st.s.slide = {phase = "open", t0 = R.now() + 0.1}
  R.run(1, 0.1, 1)
  st.s.slide = nil
  R.frame(nil)
  local w = st.overWins[1]
  T.ok(w.badT0 and w.badT1, "the window has its bad stretch")
  local tEnd = math.max(w.t1, w.badT1)
  R.run(2)
  T.ok(R.now() > tEnd + 1)
  local before = R.json()
  local over = steady(7.2)
  over.t1, over.dur = tEnd + 0.5, 0.8 -- started 0.3 s before the bad stretch ended
  R.frame(nil, nil, {over})
  T.eq(R.json(), before, "overlaps the bad stretch: dropped whole")
  T.eq(R.skip(), 1)
  local after = steady(7.2)
  after.t1, after.dur = tEnd + 0.7, 0.5 -- started 0.2 s after it
  R.frame(nil, nil, {after})
  T.eq(R.skip(), 1, "starting after the bad stretch: not dropped")
  T.eq(R.obs("steady")[#R.obs("steady")].skip, nil)
end)
