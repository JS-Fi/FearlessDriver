-- q134b (docs/briefs/q134_standing_car.md): the standstill escalation's level in fearless_vown
-- (VEH.escalate): derived from how long the own car and the standing blocker have both stood still
-- since stuckWait was reached, reset by any movement or a changed blocker, logged when it rises.
local T = require("testlib")
local S = require("sim")
local CL = require("chain_lib")
local P = require("fearless/path")
local PR = require("fearless/profile")

local function unit()
  local nodes = {}
  for y = 0, 400, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3} end
  local raw = P.build(nodes, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 0})
  CL.start(game, nodes, raw, 0, PR.defaults("test|esc|0", {model = "test", config = "esc", hash = "0"}), "line = full")
  S.step(game)
  local vown = CL.vown(game)
  local st = vown.debugState()
  local sent = {}
  local c = {send = function(kind, _, f) sent[#sent + 1] = {kind = kind, f = f} end}
  return vown.debugVeh(), st, c, sent
end

-- A standing car (track 7) standing for stillFor s; the own car at speed u.
local function scene(st, stillFor, speed)
  st.traffic = st.traffic or {}
  st.traffic.tracks = st.traffic.tracks or {}
  st.traffic.tracks[7] = {speed = speed or 0, stillFor = stillFor}
end

local OBS = {id = "park7", track = 7, d = 12.5, lat = 0.4}

-- Steps the clock dt s at a time while the standing car stood still for 100 s already.
local function runFor(VEH, st, c, seconds, k, obs, dt)
  local lv
  for _ = 1, math.floor(seconds / (dt or 0.5)) do
    st.t = st.t + (dt or 0.5)
    scene(st, 100)
    local e = VEH.escalate(c, k, obs or OBS)
    lv = e and e.level or 0
  end
  return lv
end

T.test("escalate: levels come after stuckWait + 8 / 15 / 30 s of standstill, not before", function()
  local VEH, st, c, sent = unit()
  local wait = VEH.style().stuckWait
  T.eq(VEH.ESCALATE_S[1], 8) T.eq(VEH.ESCALATE_S[2], 15) T.eq(VEH.ESCALATE_S[3], 30)
  local k = {u = 0, speed = 0}
  st.t = 100
  scene(st, 100)
  T.eq(VEH.escalate(c, k, OBS), nil, "the first call: not yet")
  T.eq(runFor(VEH, st, c, wait + 7, k), 0, "stuckWait + 7 s: no level")
  T.eq(runFor(VEH, st, c, 1.5, k), 1, "stuckWait + 8 s: level 1")
  T.eq(runFor(VEH, st, c, 6, k), 1, "still level 1")
  T.eq(runFor(VEH, st, c, 1.5, k), 2, "stuckWait + 15 s: level 2")
  T.eq(runFor(VEH, st, c, 12, k), 2, "still level 2")
  T.eq(runFor(VEH, st, c, 2, k), 3, "stuckWait + 30 s: level 3")
  local levels = {}
  for _, e in ipairs(sent) do if e.kind == "evade_escalate" then levels[#levels + 1] = e.f.level end end
  T.eq(table.concat(levels, ","), "1,2,3", "one log event per rise")
  T.eq(sent[1].f.id, "park7", "with the obstacle's id")
  local e = VEH.escalate(c, k, OBS)
  T.eq(type(e.movable), "function", "the evader's movable predicate")
end)

T.test("escalate: the blocker's own standstill counts too (it started to stand late)", function()
  local VEH, st, c = unit()
  local k = {u = 0, speed = 0}
  st.t = 100
  scene(st, 3)
  VEH.escalate(c, k, OBS)
  -- the own car stood 20 s, the blocker only 6 s: held = min(20, 6) - stuckWait
  st.t = 120
  scene(st, 6)
  T.eq(VEH.escalate(c, k, OBS), nil, "no level: the blocker stood too briefly")
end)

T.test("escalate: any own movement resets it, a moving blocker or another blocker too", function()
  local VEH, st, c = unit()
  local still = {u = 0, speed = 0}
  st.t = 100
  scene(st, 100)
  VEH.escalate(c, still, OBS)
  T.eq(runFor(VEH, st, c, 12, still), 1, "level 1")
  -- the own car creeps (above STILL_V 0.3): back to the start
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, {u = 0.6, speed = 0.6}, OBS), nil, "moving: reset")
  T.eq(runFor(VEH, st, c, 5, still), 0, "and it counts from the new standstill")
  T.eq(runFor(VEH, st, c, 6, still), 1, "level 1 again after stuckWait + 8 s")
  -- the blocker moves
  st.t = st.t + 0.5
  scene(st, 0, 2)
  T.eq(VEH.escalate(c, still, OBS), nil, "a moving blocker: reset")
  -- a blocker that is not near is none the car waits behind: no level, no reset (q140)
  scene(st, 100)
  T.eq(runFor(VEH, st, c, 12, still), 1, "level 1")
  local far = {id = "park9", track = 7, d = 40, lat = 0.4}
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, still, far), nil, "a far blocker: no level")
  st.t = st.t + 0.5
  scene(st, 100)
  T.eq(VEH.escalate(c, still, OBS).level, 1, "and the near one's clock went on")
  -- another blocker (another track that began to stand late): its own stillFor limits the level
  st.traffic.tracks[9] = {speed = 0, stillFor = 3}
  local other = {id = "park9", track = 9, d = 12.5, lat = 0.4}
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, still, other), nil, "a blocker that stood for 3 s only: no level")
end)

-- (q140) The 0.4.29 drive (ge_t 253-314): the pass planner and the parked probe passed the standing car 24662
-- between them and the probe reported nothing for seconds at a time (or the car beyond, 24754), which reset
-- the clock: level 1 came after 22 s instead of 10, level 2 was lost again.
T.test("escalate q140: a lapse of the probe or another car's turn does not reset the clock, the car's movement does", function()
  local VEH, st, c, sent = unit()
  local still = {u = 0, speed = 0}
  st.t = 100
  scene(st, 100)
  st.traffic.tracks[9] = {speed = 0, stillFor = 100}
  local far = {id = "park9", track = 9, d = 39.5, lat = -2.4}
  VEH.escalate(c, still, OBS)
  -- 5 s of the near car, then a 4 s lapse (the pass plan owns it: no obstacle, escMotion alone), a turn of the
  -- far car, a 3 s lapse, the near car again
  T.eq(runFor(VEH, st, c, 5, still), 0, "stuckWait + 3 s")
  for _ = 1, 8 do st.t = st.t + 0.5 VEH.escMotion(still) end
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, still, far), nil, "the far car: no level")
  for _ = 1, 6 do st.t = st.t + 0.5 VEH.escMotion(still) end
  T.eq(runFor(VEH, st, c, 4, still), 1, "level 1 at stuckWait + 8 s from the first report, not from the lapse")
  T.eq(runFor(VEH, st, c, 7.5, still), 2, "level 2 at +15 s")
  local levels = {}
  for _, e in ipairs(sent) do if e.kind == "evade_escalate" then levels[#levels + 1] = e.f.level end end
  T.eq(table.concat(levels, ","), "1,2", "one event per rise")
  -- the car's own movement in a frame without any probe report still ends it
  st.t = st.t + 0.5
  VEH.escMotion({u = 0.6, speed = 0.6})
  T.eq(st.esc, nil, "movement without a probe call")
  scene(st, 100)
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, still, OBS), nil, "counted from the new standstill")
end)

-- (q140 review) A blocker that left in a probe lapse ends its wait: a new near blocker standing long
-- does not inherit the old clock; one replacing a still-standing blocker continues it.
T.test("escalate q140 review: a new blocker after the old one left starts a new clock", function()
  local VEH, st, c = unit()
  local still = {u = 0, speed = 0}
  st.t = 100
  scene(st, 100)
  VEH.escalate(c, still, OBS)
  T.eq(runFor(VEH, st, c, 20, still), 2, "level 2 behind car 7")
  -- car 7 drives off during a lapse; car 9 (standing for 100 s) is reported next
  for _ = 1, 4 do st.t = st.t + 0.5 VEH.escMotion(still) end
  scene(st, 0, 5)
  st.traffic.tracks[9] = {speed = 0, stillFor = 100}
  local nine = {id = "park9", track = 9, d = 14, lat = 0.4}
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, still, nine), nil, "no inherited level")
  T.eq(runFor(VEH, st, c, 5, still, nine), 0, "stuckWait + 3 s from car 9's first report")
  T.eq(runFor(VEH, st, c, 6, still, nine), 1, "level 1 at stuckWait + 8 s of car 9")
  -- a missing obstacle or distance neither errs nor resets
  T.eq(VEH.escalate(c, still, nil), nil, "no obstacle")
  T.eq(VEH.escalate(c, still, {id = "x", track = 9}), nil, "no distance")
  T.eq(runFor(VEH, st, c, 0.5, still, nine), 1, "the clock went on")
end)

-- (q140 review) VEH.recover starts the wait anew.
T.test("escalate q140 review: the escalation clock is cleared on the same run's recovery", function()
  local src = io.open("mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua"):read("*a")
  local body = src:match("function VEH%.recover%(c, k%)(.-)\nend\n")
  T.ok(body and body:find("st%.esc = nil") ~= nil, "VEH.recover clears st.esc")
  local tick = src:match("function VEH%.tick%(r, c%)(.-)projectionHold")
  T.ok(tick and tick:find("VEH%.escMotion%(k%)") ~= nil, "escMotion runs before the projection hold's early return")
end)

T.test("escalate: only a static obstacle's constraint is movable (never a car's)", function()
  local VEH = unit()
  T.eq(VEH.escalateMovable({id = 8}), true, "a static obstacle")
  T.eq(VEH.escalateMovable({id = VEH.PK.id(7)}), false, "a parked car's")
  T.eq(VEH.escalateMovable({id = VEH.PS.id(7)}), false, "an overtake's")
  T.eq(VEH.escalateMovable({}), false, "no id")
end)

-- (q134b review 4) A car rolling backwards is not standing still.
T.test("escalate review: the own car rolling backwards resets it (absolute speed)", function()
  local VEH, st, c = unit()
  local still = {u = 0, speed = 0}
  st.t = 100
  scene(st, 100)
  VEH.escalate(c, still, OBS)
  T.eq(runFor(VEH, st, c, 12, still), 1, "level 1")
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, {u = -0.8, speed = 0.8}, OBS), nil, "rolling back: reset")
  T.eq(runFor(VEH, st, c, 5, still), 0, "counted from the new standstill")
  -- a sideways slide the body speed shows but u does not
  st.t = st.t + 0.5
  T.eq(VEH.escalate(c, {u = 0, speed = 0.6}, OBS), nil, "sliding: reset")
end)

-- (q134b review 3) An escalated flip's line may not cross the divider, whatever the reservation says.
T.test("escalate review: VEH.accept refuses a flip candidate whose line leaves the own half", function()
  local VEH, st, c = unit()
  local SP = require("fearless/speed")
  st.obstacle, st.traffic, st.dims, st.sightDist = nil, {tracks = {}, clock = 0, okT = 0},
    {front = 3.7, rear = 0.9, halfWidth = 0.925}, 400
  -- the line crosses the divider over s 100-140, well before the blocker's front face (y 220)
  local pts = {}
  for i = 0, 80 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
  local path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = (p.s >= 100 and p.s <= 140) and -0.5 or 1.75, 3.5, 1, 1 end
  local prof = SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 30, v0 = 30,
    sStart = 50})
  local cons = {id = "obs", front = {x = 0, y = 220}, back = {x = 0, y = 230}, reach = 10}
  local function sol(cand) return {path = path, prof = prof, s = 50, v = 30, list = {cons}, c = cand} end
  T.eq(VEH.accept(c, cons, sol({})), true, "an ordinary pass: the early crossing needs no reservation")
  st.resRefused = nil
  local ok, why = VEH.accept(c, cons, sol({flip = true}))
  T.eq(ok, false, "the flip candidate is refused")
  T.eq(why, "flip_divider", "for the divider")
  -- a flip line that stays on its own half is judged as any other
  for _, p in ipairs(path.pts) do p.dev = 1.75 end
  T.eq(VEH.accept(c, cons, sol({flip = true})), true, "a flip line on the own half is accepted")
  -- (re-review) a crossing beyond the blocker's back face and reach (y 300-340) counts for a flip too
  for _, p in ipairs(path.pts) do p.dev = (p.s >= 300 and p.s <= 340) and -0.5 or 1.75 end
  st.resRefused = nil
  local ok2, why2 = VEH.accept(c, cons, sol({flip = true}))
  T.eq(ok2, false, "a late crossing: the flip candidate is refused")
  T.eq(why2, "flip_divider", "for the divider")
  -- (re-review) a later decision whose list carries a flipped old constraint, without a flip candidate of its own
  local flippedOld = {id = "old", flipped = true}
  T.eq(VEH.flipCrosses(cons, {path = path, s = 50, c = {}, list = {flippedOld, cons}}), true,
    "a flipped old constraint in the list: the crossing counts")
  T.eq(VEH.flipCrosses(cons, {path = path, s = 50, c = {}, list = {cons}}), false, "no flip: not this check's")
  for _, p in ipairs(path.pts) do p.dev = 1.75 end
  T.eq(VEH.flipCrosses(cons, {path = path, s = 50, c = {}, list = {flippedOld, cons}}), false, "own half: fine")
end)
