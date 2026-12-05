-- The "opp" log (docs/learning-plan.md 3 L1, measurement only): the own body
-- entering and leaving the opposing lane (VEH.oppStep, debounced 0.2 s of
-- sim time), why/id at the enter, dur and the nearest oncoming car
-- (VEH.oncFacing, the return's measurement) at the leave, the run's end while
-- in (end = true) and no enter on a stretch without a lane divider. (Codex L1
-- review B, C) A transition is logged as of its candidate's first frame (t0,
-- the leave's time and its oncoming car), and losing the divider while in
-- logs the leave with nodiv = true.
local T = require("testlib")
local H = require("ge_drive")
local vown, newGame, startOwn = H.vown, H.newGame, H.startOwn

local PATH = nil
local DT = 0.05

local KEYS = {"path", "dims", "rhd", "pass", "ev", "traffic", "opp", "oppCand", "oppV", "t"}

local function onRun(f)
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  PATH = PATH or game.venv.require("fearless/path")
  T.ok(st and V, "a run's state")
  local saved = {}
  for _, key in ipairs(KEYS) do saved[key] = st[key] end
  st.dims = {front = 3.8, rear = 0.9, halfWidth = 0.925}
  st.rhd, st.pass, st.ev, st.opp, st.oppCand, st.oppV = false, nil, nil, nil, nil, nil
  st.traffic = {tracks = {}}
  local ok, err = pcall(f, st, V, game)
  for _, key in ipairs(KEYS) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

-- A straight road north, 7 m wide; lanes {lf, lb} (nil: no lane counts, no divider).
local function road(lf, lb)
  local pts = {}
  for i = 0, 60 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5, lf = lf, lb = lb} end
  return PATH.build(pts)
end

-- The kinematics heading north with the rear axle at (x, y), u m/s.
local function kAt(x, y, u)
  return {x = x, y = y + 1.5, z = 0, rx = x, ry = y, fx = 0, fy = 1, u = u or 20, speed = u or 20}
end

-- Both lateral positions (x) on the two-lane road: the own lane's and the
-- opposing lane's (the side VEH.acrossDiv reads as across).
local function lanes(st, V)
  st.path = road(1, 1)
  local a, b = 1.6, -1.6
  T.eq(V.acrossDiv(kAt(a, 100)) ~= V.acrossDiv(kAt(b, 100)), true, "one side across, the other not")
  if V.acrossDiv(kAt(a, 100)) then return b, a end
  return a, b
end

local function frames(st, V, c, k, n)
  for _ = 1, n do
    st.t = st.t + DT
    V.oppStep(c, k)
  end
end

local function sink()
  local logs = {}
  return logs, {send = function(kind, _, f) if kind == "opp" then logs[#logs + 1] = f end end}
end

T.test("vown opp: a committed pass over the divider and back logs one enter (why pass, id) and one leave "
  .. "with dur and the oncoming car's gap, closing speed and time gap", function()
  onRun(function(st, V)
    local own, opp = lanes(st, V)
    local logs, c = sink()
    st.pass = {id = "pass:5", done = false, plan = {id = 7}}
    st.traffic = {tracks = {[42] = {class = "oncoming", ds = 80, speed = 15, cosPsi = -1, len = 4.5},
      [43] = {class = "oncoming", ds = 150, speed = 15, cosPsi = -1, len = 4.5},
      [44] = {class = "lead", ds = 10, speed = 12, cosPsi = 1, len = 4.5}}}
    frames(st, V, c, kAt(own, 100), 5)
    T.eq(#logs, 0, "nothing in the own lane")
    frames(st, V, c, kAt(opp, 110), 30)
    T.eq(#logs, 1, "one enter")
    T.eq(logs[1].phase, "enter")
    T.eq(logs[1].why, "pass")
    T.eq(logs[1].id, 7)
    frames(st, V, c, kAt(own, 140), 30)
    T.eq(#logs, 2, "one leave")
    local f = logs[2]
    T.eq(f.phase, "leave")
    T.eq(f.why, "pass")
    T.eq(f.id, 7)
    T.eq(f.dur, 30 * DT, "dur: the enter's first frame to the leave's first frame")
    T.eq(f.onc_id, 42, "the nearest oncoming car")
    T.eq(f.onc_d, 80 - (3.8 + 0.9) / 2 - 2.25, "front-to-front gap")
    T.eq(f.onc_v, 35, "closing: own 20 + its 15")
    T.eq(f.onc_t, math.floor((80 - 2.35 - 2.25) / 35 * 100 + 0.5) / 100, "time gap")
    T.eq(f["end"], nil)
  end)
end)

T.test("vown opp: no oncoming car tracked: the leave carries no onc_* fields; an evasion's enter is why evade",
  function()
  onRun(function(st, V)
    local own, opp = lanes(st, V)
    local logs, c = sink()
    st.ev = {rec = {}}
    st.traffic = {tracks = {[44] = {class = "lead", ds = 10, speed = 12, cosPsi = 1, len = 4.5}}}
    frames(st, V, c, kAt(opp, 110), 10)
    frames(st, V, c, kAt(own, 130), 10)
    T.eq(#logs, 2)
    T.eq(logs[1].why, "evade")
    T.eq(logs[2].phase, "leave")
    T.eq(logs[2].onc_id, nil)
    T.eq(logs[2].onc_d, nil)
    T.eq(logs[2].onc_v, nil)
    T.eq(logs[2].onc_t, nil)
  end)
end)

T.test("vown opp: a corner's flick over the divider shorter than 0.2 s logs nothing", function()
  onRun(function(st, V)
    local own, opp = lanes(st, V)
    local logs, c = sink()
    frames(st, V, c, kAt(own, 100), 3)
    frames(st, V, c, kAt(opp, 101), 1)
    frames(st, V, c, kAt(own, 102), 10)
    frames(st, V, c, kAt(opp, 110), 4)
    frames(st, V, c, kAt(own, 112), 10)
    T.eq(#logs, 0, "no pair for 1 and 4 frames (0.15 s)")
    frames(st, V, c, kAt(opp, 120), 5)
    T.eq(#logs, 1, "0.2 s held: the enter")
    T.eq(logs[1].why, "other")
  end)
end)

T.test("vown opp: the run ending while in logs the leave with end = true (M.stopped)", function()
  onRun(function(st, V, game)
    local _, opp = lanes(st, V)
    local logs, c = sink()
    st.pass = {id = "pass:9", done = false, plan = {id = 9}}
    frames(st, V, c, kAt(opp, 110), 10)
    T.eq(#logs, 1)
    vown(game).stopped({id = st.runId}, c)
    T.eq(#logs, 2, "the leave at the run's end")
    T.eq(logs[2].phase, "leave")
    T.eq(logs[2].why, "pass")
    T.eq(logs[2].id, 9)
    T.eq(logs[2]["end"], true)
    T.ok(logs[2].dur and logs[2].dur > 0, "dur")
  end)
end)

T.test("vown opp: a road without a lane divider logs nothing out; losing the divider while in logs the leave "
  .. "with nodiv after the debounce", function()
  onRun(function(st, V)
    local own, opp = lanes(st, V)
    local logs, c = sink()
    local two, none = st.path, road(nil, nil)
    st.path = none
    frames(st, V, c, kAt(opp, 110), 10)
    frames(st, V, c, kAt(own, 130), 10)
    frames(st, V, c, kAt(opp, 150), 10)
    T.eq(#logs, 0, "no divider: no log")
    st.path = two
    frames(st, V, c, kAt(opp, 170), 10)
    T.eq(#logs, 1, "the enter on the divider")
    st.path = none
    frames(st, V, c, kAt(opp, 190), 3)
    T.eq(#logs, 1, "a 0.15 s gap in the divider: still in")
    st.path = two
    frames(st, V, c, kAt(opp, 195), 2)
    T.ok(st.opp ~= nil and st.oppCand == nil, "the divider back in time: in, no candidate")
    st.path = none
    frames(st, V, c, kAt(opp, 200), 20)
    T.eq(#logs, 2, "the divider lost for the debounce: the leave")
    T.eq(logs[2].phase, "leave")
    T.eq(logs[2].nodiv, true, "nodiv")
    T.eq(logs[2].dur, 15 * DT, "dur to the divider's loss (10 + 3 + 2 frames in)")
    T.eq(st.opp, nil, "out")
    frames(st, V, c, kAt(opp, 230), 20)
    T.eq(#logs, 2, "out without a divider: nothing more")
    -- a plain return back over the divider carries no nodiv
    st.path = two
    frames(st, V, c, kAt(opp, 260), 10)
    frames(st, V, c, kAt(own, 280), 10)
    T.eq(#logs, 4)
    T.eq(logs[4].phase, "leave")
    T.eq(logs[4].nodiv, nil, "a return over the divider: no nodiv")
  end)
end)

T.test("vown opp: the leave's dur and oncoming car are its candidate's first frame's, the enter's t0 its "
  .. "first frame (Codex L1 B)", function()
  onRun(function(st, V)
    local own, opp = lanes(st, V)
    local logs, c = sink()
    local tr = {class = "oncoming", ds = 80, speed = 15, cosPsi = -1, len = 4.5}
    st.traffic = {tracks = {[42] = tr}}
    frames(st, V, c, kAt(own, 100), 2)
    local tEnter = st.t + DT
    frames(st, V, c, kAt(opp, 110), 20)
    T.eq(#logs, 1, "the enter")
    T.ok(math.abs(st.opp.t0 - tEnter) < 1e-9, "t0 = the enter candidate's first frame")
    -- the first frame back: the car 50 m off; then it closes in during the debounce
    tr.ds = 50
    frames(st, V, c, kAt(own, 130), 1)
    T.eq(#logs, 1, "the leave not yet confirmed")
    tr.ds = 30
    frames(st, V, c, kAt(own, 131), 10)
    T.eq(#logs, 2, "the leave")
    local f = logs[2]
    T.eq(f.dur, 20 * DT, "dur to the return's first frame, not the confirmation")
    T.eq(f.onc_d, 50 - (3.8 + 0.9) / 2 - 2.25, "the gap at the return's first frame")
    T.eq(f.onc_t, math.floor((50 - 2.35 - 2.25) / 35 * 100 + 0.5) / 100, "its time gap")
    T.eq(f.nodiv, nil)
  end)
end)

-- The run's start marks the log active (phase "on", once per run): a run
-- that never crosses logs that one record, so the analysis reads 0 s in the
-- opposing lane, not an older version's unknown.
T.test("vown opp: a run without a crossing logs exactly the one \"on\" record", function()
  local game = newGame({})
  startOwn(game)
  for _ = 1, 60 do H.step(game) end
  local recs = H.events(game, "opp")
  if #recs == 0 then recs = H.events(game, "veh_opp") end
  T.eq(#recs, 1, "one opp record")
  T.eq(recs[1] and recs[1].rec.phase, "on")
end)
