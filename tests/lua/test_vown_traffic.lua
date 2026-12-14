-- The own driver among other cars (docs/v0.4-traffic-plan.md 5, 8 item 2,
-- 10.2, 10.3, 10.12): fearless_main with the real vehicle side on the fake
-- car and scripted cars (tests/lua/fake_traffic.lua). The following bound,
-- the comfort gap, the vehicle guard and TRAFFIC_WAIT. Any contact between
-- the own body and another car's, checked every frame, fails the test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local W = require("fake_world")
local main, vown, newGame, step, events, trail, startOwn, geState =
  H.main, H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it; the
-- track 1.6 m plus the tyres): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end
local OWN_FRONT = 2.16

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function guardEvents(game, action, from)
  local out = {}
  for _, e in ipairs(events(game, "veh_guard", from)) do
    if action == nil or e.rec.action == action then out[#out + 1] = e.rec end
  end
  return out
end

-- Steps until done(game, st) or maxS of game time, checking contact every
-- frame (the first contact is recorded with the time). onFrame(game, st)
-- before done. Returns the frames stepped (nil: timed out), the contacts.
local function drive(game, F, maxS, done, onFrame)
  local hit = nil
  local t1 = game.t + maxS
  while game.t < t1 do
    step(game)
    local ids = FT.touching(F, ownBox(game))
    if #ids > 0 and not hit then hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if onFrame then onFrame(game, st) end
    if done and done(game, st) then return true, hit end
  end
  return false, hit
end

local function ended(game)
  local s = geState(game)
  return s == "parked" or s == "manual"
end

-- A straight north from (0, 0); the scripted cars' lane on the right (x = 1.75).
local function north(y0, y1) return {{1.75, y0, 0}, {1.75, y1, 0}} end

T.test("vown traffic: rebasing while following preserves the pass planner's bumper gap", function()
  local game = newGame({segments = {{len = 900}}, car = {x = 1.75, speed = 20}})
  -- Keep following, with the pass planner reporting its gap on each gain skip.
  game.venv.require("fearless/style").fearless.passGain = 100
  local lead = {id = 27575, path = north(55, 900), speed = 20, len = 4.5, wid = 1.9}
  local traffic = FT.install(game, {lead})
  local runId = startOwn(game)
  local function checkGap(from)
    local skip
    T.ok(H.stepUntil(game, function()
      for _, e in ipairs(events(game, "pass", from)) do
        if e.rec.id == lead.id and e.rec.why == "gain" then skip = e.rec return true end
      end
    end, 360), "the pass planner logged its gap")
    local box = FT.boxes(traffic)[lead.id]
    local gap = box.y - box.hl - (game.car.y + OWN_FRONT)
    T.ok(abs(skip.gap - gap) < 1, string.format("planner gap %.2f m, bumper gap %.2f m", skip.gap, gap))
  end
  checkGap(1)
  for _ = 1, 300 do step(game) end

  local dx, dy = 9503.57, -3375
  local car = game.car
  FC.place(car, car.x + dx, car.y + dy, car.th, FC.speed(car))
  for _, p in ipairs(lead.path) do p[1], p[2] = p[1] + dx, p[2] + dy end
  for _, node in pairs(game.mapNodes) do node.pos = node.pos + W.vec3(dx, dy, 0) end
  W.setGpsRoute(game, game.names)
  W.trackGpsRoute(game)
  local from = #game.events + 1
  main(game).onBeamNGEarthRebased({distance = sqrt(dx * dx + dy * dy)})
  local rebase = events(game, "rebase", from)[1].rec
  step(game)
  T.eq(vown(game).debugState().seq, rebase.seq, "the shifted window was accepted")
  checkGap(from)
  T.eq(main(game).getState().run_id, runId, "following continues in the same run")
end)


-- 1. A stopped car in our lane; TRAFFIC_WAIT; it leaves and we drive on ----------------------------

-- The own car at 30 m/s, a car standing in the lane `ahead` m ahead (default 150); it leaves
-- after wait s. Returns the facts the tests check. (0.4.3 fearless mode: a
-- same-way car standing style.stuckWait is gone round when there is room -
-- test_vown_standing; here a car facing the other way stands beside it in
-- the oncoming lane and leaves with it, so the own car is trapped and waits.)
-- kerb (m, optional): the stopped car that far kerbside of its lane's centre
-- (it drives on there), the own line's offset off it towards the oncoming
-- side that much larger (0.4.4 P7).
-- (q164d) The 60 / 68 / 24 fps tests below pass STOPPED_AT = 85 m, the kerb tests keep 150 m. The smoother comfort
-- braking (q164) has the car at ~17-19 m/s when it decides, where the old pumping left it at ~21 m/s, so from 150 m a legal level-0 shoulder line (the edge margin +0.09 m at
-- 60 / 68 fps) was accepted and the car never stood behind the car (this test is about standing and the escalation).
-- From 85 m the car is still too fast for a level-0 line (speed / late / edge, as on main from 150 m) and brakes to a
-- stop, then the level-3 shoulder pass from standstill takes it as before. Only the spawn distance changed.
-- (Round 1: a ditch or a narrower road either still evades or blocks level 3 too: its line from standstill reaches
-- further out than the level-0 line.)
local STOPPED_AT = 85

local function stoppedCar(fps, wait, kerb, ahead)
  ahead = ahead or 150
  local game = newGame({noPass = true, segments = {{len = 900}}, car = {speed = 30}})
  if fps then game.frameDt = function() return 1 / fps end end
  local r = {game = game, minGap = math.huge, waitT = nil, parkedEarly = false}
  -- it leaves wait s after the own car began waiting behind it
  local function speed(t)
    if not r.tGo or t < r.tGo then return 0 end
    return min(20, 2.5 * (t - r.tGo))
  end
  local x301 = 1.75 + (kerb or 0)
  local F = FT.install(game, {{id = 301, path = {{x301, ahead + 2.25, 0}, {x301, 2000, 0}}, speed = speed, len = 4.5,
    wid = 1.9},
    {id = 309, path = {{-1.75, ahead + 2.25, 0}, {-1.75, -2000, 0}}, speed = speed, len = 4.5, wid = 1.9}})
  r.F = F
  local ev0 = #game.events + 1
  startOwn(game)
  local ok, hit = drive(game, F, wait + 80, ended, function(g, st)
    local box = FT.boxes(F)[301]
    -- (q156) measured while the car is still ahead: escalation level 3 may pass it on the shoulder
    -- (a side gap, no bumper gap; any contact is r.hit)
    if box and box.y > g.car.y and abs(g.car.x - box.x) < (box.hw or 0.95) + OWN_HW then r.minGap = min(r.minGap, (box.y - box.hl) - (g.car.y + OWN_FRONT)) end
    if st and st.trafficWait and not r.waitT then r.waitT, r.tGo = g.t, g.t + wait end
    if st and st.trafficWait then r.waited = g.t - r.waitT end
    if not r.tGo and geState(g) == "parked" then r.parkedEarly = true end
  end)
  r.ok, r.hit, r.ev0 = ok, hit, ev0
  r.endY = game.car.y
  return r
end

local function checkStopped(r, label)
  local game = r.game
  T.ok(r.ok, label .. ": the run ended: " .. trail(game))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(not r.parkedEarly, label .. ": never parked behind the car")
  T.ok(r.waitT ~= nil, label .. ": TRAFFIC_WAIT")
  local w = guardEvents(game, "wait", r.ev0)[1]
  local go = guardEvents(game, "go", r.ev0)[1]
  T.ok(w and w.id == 301, label .. ": veh_guard wait logged for the car")
  T.ok(go and go.id == 301, label .. ": veh_guard go logged")
  T.ok(msg(game, "parked", "arrived"), label .. ": arrived at the goal: " .. trail(game) .. " y " .. r.endY)
  T.ok(r.minGap > 0, label .. ": the least bumper gap " .. r.minGap)
  return w, go
end

-- (q156) The car and the one beside it in the oncoming lane block the road for 60 s: the own car waits
-- (TRAFFIC_WAIT, held still) until the standstill escalation's level 3 (stuckWait + ESCALATE_S[3]) lets its
-- corners over the shoulder allowance by cons EDGE_EXTRA3 and passes the car on the right shoulder.
T.test("vown traffic: a car stopped in our lane 85 m ahead at 30 m/s -> stops behind it, TRAFFIC_WAIT, "
  .. "escalation level 3 passes it on the shoulder, drives on to the goal", function()
  local r = stoppedCar(nil, 60, nil, STOPPED_AT)
  checkStopped(r, "60 fps")
  T.ok(r.waited and r.waited > 30, "waited until level 3: " .. tostring(r.waited))
  local seq = {}
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    seq[#seq + 1] = string.format("%s@%d(%s)", e.rec.action, e.frame, tostring(e.rec.waited or e.rec.tc))
  end
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no emergency braking for a car seen " .. STOPPED_AT .. " m ahead")
  T.eq(#guardEvents(r.game, "wait", r.ev0), 1, "one wait, held still (no creeping, no wait/go flapping): " .. table.concat(seq, " "))
  local lvl3, done = false, nil
  for _, e in ipairs(events(r.game, "evade_escalate", r.ev0)) do if e.rec.level == 3 then lvl3 = true end end
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "start" and e.rec.id == "veh:301" then done = done or e.rec end
  end
  T.ok(lvl3, "escalation level 3 reached")
  T.ok(done and done.shoulder == true, "the pass started on the shoulder after level 3")
  local lead = events(r.game, "lead", r.ev0)[1]
  T.ok(lead and lead.rec.phase == "new" and lead.rec.id == 301, "lead logged")
  io.write(string.format("vown traffic: stopped car, 60 fps: the least gap %.2f m, waited %.1f s\n", r.minGap,
    r.waited or -1))
end)

for _, fps in ipairs({24, 68}) do
  T.test("vown traffic: the stopped car at " .. fps .. " fps, a short wait", function()
    local r = stoppedCar(fps, 5, nil, STOPPED_AT)
    checkStopped(r, fps .. " fps")
    io.write(string.format("vown traffic: stopped car, %d fps: the least gap %.2f m\n", fps, r.minGap))
  end)
end

-- (0.4.4 P7) The followed car 0.5 / 0.65 m kerbside of its lane's centre (as
-- the own line drifting that far towards the oncoming side: full mode's
-- CENTRE floor, the re-anchoring; P3d): it stays the lead whatever the line's
-- offset past it (fearless/guard leadStop's hold), so the own car stops behind
-- it, waits and follows it to the goal - never past it without a pass plan
-- (noPass: none fits). Before the hold the lead was dropped once the line's
-- offset passed the corridor ((1.9 + 1.85) / 2 + 0.5 m) on the window's last
-- stretch (the line at the CENTRE floor's far side, ~0.3-0.75 m over the
-- centre) and the car overtook the followed car at ~34 m/s with ~0.6 m beside
-- it: the least gap -35.1 m (0.5 m) / -56.3 m (0.65 m) at 24 fps.
for _, kerb in ipairs({0.5, 0.65}) do
  T.test("vown traffic: the stopped car " .. kerb .. " m kerbside of its lane's centre (24 fps, a short wait) -> it "
    .. "stays the lead (held), never passed without a plan", function()
    local r = stoppedCar(24, 5, kerb)
    checkStopped(r, kerb .. " m kerbside")
    local holds, gone = {}, {}
    for _, e in ipairs(events(r.game, "lead", r.ev0)) do
      if e.rec.phase == "hold" then holds[#holds + 1] = e.rec end
      if e.rec.phase == "free" then gone[#gone + 1] = e.rec end
    end
    T.ok(holds[1] and holds[1].id == 301, "the lead held beyond the corridor (lead hold logged)")
    T.eq(#gone, 0, "never released by the clearance (a drift is not another lane)")
    local starts = 0
    for _, e in ipairs(events(r.game, "pass", r.ev0)) do
      if e.rec.phase == "start" then starts = starts + 1 end
    end
    T.eq(starts, 0, "no pass started")
    io.write(string.format("vown traffic: stopped car %.2f m kerbside: the least gap %.2f m, held at gap %s\n", kerb,
      r.minGap, tostring(holds[1] and holds[1].gap)))
  end)
end

-- 2. Following on a straight; the car ahead brakes in an emergency ----------------------------------

-- The own car and the car ahead (45 m ahead) both at v; after settle s of
-- following the car ahead brakes at decel to a stop (and stays). fade(game)
-- at fadeAt s (the brakes heat up). Returns the facts.
local function follow(v, decel, settle, fadeAt, car)
  car = car or {}
  car.speed = v
  local game = newGame({noPass = true, segments = {{len = 3000}}, car = car})
  local r = {game = game, minGap = math.huge, samples = {}}
  local function speed(t)
    if not r.tBrake or t < r.tBrake then return v end
    return max(0, v - decel * (t - r.tBrake))
  end
  local F = FT.install(game, {{id = 302, path = north(45 + 2.25, 4000), speed = speed, len = 4.5, wid = 1.9}})
  r.ev0 = #game.events + 1
  startOwn(game)
  local t0 = game.t
  -- the end: stopped behind it, or (0.4.3 fearless mode) a manoeuvre round it
  -- committed once it stood style.stuckWait (the gaps up to then measured)
  r.ok, r.hit = drive(game, F, settle + 25, function(g, st)
    if r.tBrake and g.t > r.tBrake + 3 and st and st.ev and st.ev.rec then r.round = g.t - r.tBrake end
    return r.tBrake and g.t > r.tBrake + 3 and (FC.speed(g.car) < 0.05 or r.round ~= nil)
  end, function(g, st)
    local box = FT.boxes(F)[302]
    local gap = (box.y - box.hl) - (g.car.y + OWN_FRONT)
    r.minGap = min(r.minGap, gap)
    local el = g.t - t0
    if fadeAt and not r.faded and el >= fadeAt then
      r.faded = true
      g.car.p.brakeThermalEfficiency = 0.5
    end
    if not r.tBrake and el >= settle then r.tBrake, r.vAt, r.gapAt = g.t, FC.speed(g.car), gap end
    r.samples[#r.samples + 1] = {t = el, gap = gap, v = FC.speed(g.car), stop = st and st.lim and st.lim.stop}
  end)
  return r
end

-- The following bound as a bumper gap (fearless/guard leadStop, style
-- fearless) behind a lead not braking hard and the comfort gap g* (guard
-- comfort) at v behind a car at vL, stopping capability a, the lead's
-- assumed braking the same (q117).
local function gStar(v, vL, a) return max(5, v * 0.5) + max(0, (v * v - vL * vL) / (2 * a)) end
local function bound(v, vL, a) return 0.5 * max(5, v * 0.5) + (v * v - vL * vL) / (2 * a) end

-- The mean gap, speed and g* over [t0, t1] s of the run behind a car at vL,
-- the least margin over the bound there.
local function steady(r, t0, t1, vL)
  local n, gap, v, vLo, vHi, gs, worst = 0, 0, 0, math.huge, -math.huge, 0, math.huge
  for _, s in ipairs(r.samples) do
    if s.t >= t0 and s.t <= t1 then
      n, gap, v = n + 1, gap + s.gap, v + s.v
      vLo, vHi = min(vLo, s.v), max(vHi, s.v)
      local a = s.stop or 7
      gs = gs + gStar(s.v, vL or s.v, a)
      worst = min(worst, s.gap - bound(s.v, vL or s.v, a))
    end
  end
  return gap / n, v / n, vLo, vHi, gs / n, worst
end

for _, decel in ipairs({10, 9}) do
  T.test("vown traffic: following at 25 m/s, the car ahead brakes at " .. decel .. " m/s^2 to a stop -> no contact",
    function()
      local r = follow(25, decel, 25)
      T.ok(r.ok, "stopped behind it or going round it: " .. trail(r.game))
      T.eq(r.hit, nil, "no contact")
      T.ok(r.minGap > 0, "the least gap " .. r.minGap)
      local gap, v, vLo, vHi, gs, worst = steady(r, 20, 25, 25)
      T.ok(abs(v - 25) < 1 and vLo > 24 and vHi < 26, string.format("steady at 25 m/s: %.2f (%.2f .. %.2f)", v, vLo, vHi))
      -- "fearless" follows close: the steady gap near g* (q117: 0.5 s), above the bound
      T.ok(abs(gap - gs) < 0.3 * gs, string.format("steady gap %.2f m within 30 %% of g* %.2f m", gap, gs))
      T.ok(worst > -0.5, string.format("steady gap above the following bound: the least margin %.2f m", worst))
      T.ok(geState(r.game) == "driving", "the run goes on: " .. geState(r.game))
      io.write(string.format("vown traffic: following 25 m/s: steady gap %.2f m (g* %.2f m) at %.2f m/s; ahead brakes"
        .. " %d m/s^2: the least gap %.2f m, guard brakes %d, round it from %.2f s after the brake\n", gap, gs, v,
        decel, r.minGap, #guardEvents(r.game, "brake", r.ev0), r.round or -1))
    end)
end

-- (q116, log 20261207_170111: 67 m behind a 20 m/s lead) an unmeasured car without ABS that really brakes at 8.
for _, v in ipairs({20, 30}) do
  T.test("vown traffic: no ABS, unmeasured, following at " .. v .. " m/s -> ~0.5-0.7 s behind; the car ahead brakes at "
    .. "8 m/s^2 -> no contact", function()
    local r = follow(v, 8, 25, nil, {abs = false, brakeMax = 8})
    local gap, vm = steady(r, 20, 25, v)
    io.write(string.format("vown traffic: no ABS at %d m/s: steady gap %.2f m (%.2f s), the least gap %.2f m, stopCap %.2f\n",
      v, gap, gap / vm, r.minGap, r.samples[#r.samples].stop or -1))
    T.ok(gap / vm > 0.45 and gap / vm < 0.7, "the gap in s: " .. gap / vm)
    T.eq(r.hit, nil, "no contact")
    T.ok(r.ok and r.minGap > 0, "stopped behind it or going round it: " .. trail(r.game))
  end)
end

T.test("vown traffic: following at 25 m/s, the brakes fade to half -> the gap grows; the car ahead brakes at "
  .. "10 m/s^2 -> no contact", function()
  local r = follow(25, 10, 30, 15)
  T.ok(r.ok, "stopped behind it or going round it: " .. trail(r.game))
  T.eq(r.hit, nil, "no contact")
  local before = steady(r, 10, 15)
  local after = steady(r, 25, 30)
  T.ok(after > before + 5, string.format("the gap grows with the stopping capability: %.2f -> %.2f m", before, after))
  io.write(string.format("vown traffic: brake fade: steady gap %.2f -> %.2f m; the least gap %.2f m, guard brakes %d\n",
    before, after, r.minGap, #guardEvents(r.game, "brake", r.ev0)))
end)

-- 3. Following through bends; oncoming cars on a wide winding road -------------------------------

-- Bends both ways with straights between (about 1.5 km).
local BENDS = {{len = 80}, {r = 120, deg = 50, right = true}, {len = 60}, {r = 100, deg = 60}, {len = 60},
  {r = 150, deg = 45, right = true}, {len = 80}, {r = 120, deg = 70}, {len = 60}, {r = 110, deg = 50, right = true},
  {len = 80}, {r = 140, deg = 40}, {len = 200}}

-- The route's node polyline (reversed: from the far end back).
local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function bumperGap(game, box)
  local c = game.car
  local fx, fy = c.x + cos(c.th) * OWN_FRONT, c.y + sin(c.th) * OWN_FRONT
  local rx, ry = box.x - cos(box.yaw) * box.hl, box.y - sin(box.yaw) * box.hl
  return sqrt((rx - fx) ^ 2 + (ry - fy) ^ 2)
end

-- Line mode "centre": the right lane's car ahead is in the driving path's
-- corridor; in the racing line's mode a bend can put the own path outside it
-- (the fake map has no lane counts here, so the lane mode of 10.3, which
-- keeps the own lane behind a car ahead, does not apply: test_vown_lane).
T.test("vown traffic: following a car at 15 m/s through bends (centre line) -> about its speed, the gap above the "
  .. "following bound, no emergency braking, no contact", function()
  local game = newGame({noPass = true, segments = BENDS, car = {speed = 15}})
  main(game).setLine("centre", true)
  local F = FT.install(game, {{id = 303, path = routeLine(game), s0 = 45 + 2.25, speed = 15, offset = 1.75, len = 4.5,
    wid = 1.9}})
  local ev0 = #game.events + 1
  startOwn(game)
  local t0 = game.t
  local worst, worstAt, samples = math.huge, nil, {}
  local ok, hit = drive(game, F, 75, ended, function(g, st)
    local box = FT.boxes(F)[303]
    local el = g.t - t0
    if not box or el > 70 then return end
    local gap, v = bumperGap(g, box), FC.speed(g.car)
    local a = st and st.lim and st.lim.stop or 7
    local b = bound(v, 15, a)
    if gap - b < worst then worst, worstAt = gap - b, el end
    samples[#samples + 1] = {t = el, gap = gap, v = v, gs = gStar(v, 15, a)}
  end)
  T.eq(hit, nil, "no contact")
  T.ok(worst > -0.5, string.format("the gap never below the following bound: %.2f m at %.1f s", worst, worstAt or -1))
  local n, gap, vs, vLo, vHi, gs = 0, 0, 0, math.huge, -math.huge, 0
  for _, s in ipairs(samples) do
    if s.t >= 30 and s.t <= 70 then
      n, gap, vs, gs = n + 1, gap + s.gap, vs + s.v, gs + s.gs
      vLo, vHi = min(vLo, s.v), max(vHi, s.v)
    end
  end
  gap, gs = gap / n, gs / n
  T.ok(vLo > 14 and vHi < 16, string.format("steady at 15 +- 1 m/s: %.2f .. %.2f", vLo, vHi))
  T.ok(abs(gap - gs) < 0.3 * gs, string.format("steady gap %.2f m within 30 %% of g* %.2f m", gap, gs))
  T.eq(#guardEvents(game, "brake", ev0), 0, "no emergency braking")
  io.write(string.format("vown traffic: following 15 m/s in bends: steady gap %.2f m (g* %.2f m) at %.2f m/s"
    .. " (%.2f .. %.2f), the least margin over the bound %.2f m\n", gap, gs, vs / n, vLo, vHi, worst))
  T.ok(ok or geState(game) == "driving", "the run goes on: " .. trail(game))
end)

-- (0.4.4 P7) A moving lead changes lanes on a wide road (hw 6 m: the own
-- line about the centre, x 0): from straight ahead to 3.5 m over (a lane's
-- worth). Followed normally through the change (held: still the lead while it
-- is only partly over, where the corridor alone dropped it at x -2.4), released
-- once the line's clearance past it is a lane's (fearless/guard LEAD_FREE_GAP)
-- held vown LEAD_FREE_T s ("lead" free logged), then driven on past it.
T.test("vown traffic: a moving lead changes lanes -> followed through the change, released once a lane over",
  function()
  local game = newGame({noPass = true, segments = {{len = 1200}}, car = {speed = 12}, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = 6 end
  end})
  local F = FT.install(game, {{id = 302, path = {{0, 40 + 2.25, 0}, {0, 250, 0}, {-3.5, 300, 0},
    {-3.5, 4000, 0}}, speed = 12, len = 4.5, wid = 1.9}})
  local ev0 = #game.events + 1
  startOwn(game)
  local led, xAt, minGap = false, nil, math.huge
  local ok, hit = drive(game, F, 60, function() return xAt ~= nil and game.car.y > 400 end, function(g, st)
    local box = FT.boxes(F)[302]
    if not box then return end
    if box.x > -2.4 then minGap = min(minGap, bumperGap(g, box)) end
    local id = st and st.lead and st.lead.id
    if id == 302 then led = true elseif led and not xAt then xAt = box.x end
  end)
  T.eq(hit, nil, "no contact")
  T.ok(ok, "released and driven on: " .. trail(game))
  T.ok(led, "followed")
  T.ok(xAt and xAt < -3.2, "still the lead until it is (nearly) a lane over: its x at the release " .. tostring(xAt))
  T.ok(minGap > 4, "the gap kept while it was in our corridor: " .. minGap)
  local free = nil
  for _, e in ipairs(events(game, "lead", ev0)) do
    if e.rec.phase == "free" and e.rec.id == 302 then free = e.rec end
  end
  T.ok(free and free.gap >= 1.4, "lead free logged with the clearance: " .. tostring(free and free.gap))
  io.write(string.format("vown traffic: lane-changing lead: released at x %.2f, the least gap %.2f m\n", xAt or 0,
    minGap))
end)

-- 10 oncoming cars in their lane on a wide winding road (hw 6 m), 3.5 m
-- from the centre (the outer half of their lane): line mode "centre" on a
-- map without lane counts (so no lane mode: the centre line), the own car
-- about the road's centre, the two as far apart as two lane centres of a
-- 7 m road. 0.4.0 10.2's stand-in for the lane mode; the real case, a 7 m
-- road with lanes and the cars at their lane centre in the lane mode, is
-- test_vown_lane's "10 oncoming cars". The guard's prediction widens by
-- 0.2 + 0.15 t m a side (0.65 m at 3 s) and the centre line's smoothing
-- cuts a bend's inside by up to the 0.75 m corridor (0.5 m measured here):
-- at the lane centre (3 m) the 1.1 m side gap left nothing and the guard
-- braked twice in these bends; with hw 5 even a straight's 0.6 m gap is
-- below the growth.
T.test("vown traffic: 10 oncoming cars in their lane on a wide winding road (centre line) -> no emergency braking, "
  .. "no contact", function()
  local game = newGame({segments = BENDS, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = 6 end
  end})
  main(game).setLine("centre", true)
  local back = routeLine(game, true)
  local cars = {}
  for i = 1, 10 do
    cars[i] = {id = 400 + i, path = back, s0 = 150 + 70 * (i - 1), speed = 15, offset = 3.5, len = 4.5, wid = 1.9}
  end
  local F = FT.install(game, cars)
  local ev0 = #game.events + 1
  startOwn(game)
  local met, passed = {}, 0
  local ok, hit = drive(game, F, 120, ended, function(g, st)
    for id, b in pairs(FT.boxes(F)) do
      -- passed: the car is behind the own one along its heading
      if not met[id] and (b.x - g.car.x) * cos(g.car.th) + (b.y - g.car.y) * sin(g.car.th) < 0 then
        met[id], passed = true, passed + 1
      end
    end
  end)
  T.ok(ok, "arrived: " .. trail(game))
  T.ok(msg(game, "parked", "arrived"), "parked arrived: " .. trail(game))
  T.eq(hit, nil, "no contact")
  T.eq(passed, 10, "met all ten")
  local br = guardEvents(game, "brake", ev0)
  T.eq(#br, 0, "no emergency braking: " .. (br[1] and string.format("id %s tc %s v %s", tostring(br[1].id),
    tostring(br[1].tc), tostring(br[1].v)) or ""))
end)

-- 4. A car on the wrong side stops in front of us ------------------------------------------------

-- The side gap (m) between the own body and a car's on the north-south
-- straight while they overlap along it (as test_vown_standing's).
local function sideGap(own, b)
  if abs(own.y - b.y) > own.hl + b.hl + 0.3 then return nil end
  local ext = abs(sin(own.yaw - math.pi / 2)) * own.hl + own.hw
  if b.x > own.x then return (b.x - b.hw) - (own.x + ext) end
  return (own.x - ext) - (b.x + b.hw)
end

-- The own car at 25 m/s on a straight; a car heading south in our lane
-- brakes to a stop once it is 100 m ahead. plain: without the style's grip
-- prior and the drivable-curvature mean (the vehicle Lua's gripShare nil,
-- fearless/speed CURVE_MEAN_K off, restored after the run whatever happens).
-- Returns the facts the tests check.
local function wrongSide(plain)
  local game = newGame({noPass = true, segments = {{len = 1500}}, car = {speed = 25}})
  local sty, sp = game.venv.require("fearless/style").fearless, game.venv.require("fearless/speed")
  local share, meanK = sty.gripShare, sp.CURVE_MEAN_K
  if plain then sty.gripShare, sp.CURVE_MEAN_K = nil, math.huge end
  local r = {game = game, waited = false, gap = math.huge, vMin = math.huge, sideGap = sty.sideGap}
  local function speed(t)
    if not r.tBrake or t < r.tBrake then return 15 end
    return max(0, 15 - 8 * (t - r.tBrake))
  end
  local ok, err = pcall(function()
    -- heading south in our lane (x = +1.75: right of south is -x)
    local F = FT.install(game, {{id = 501, path = {{0, 300, 0}, {0, -1000, 0}}, speed = speed, offset = -1.75,
      len = 4.5, wid = 1.9}})
    r.ev0 = #game.events + 1
    startOwn(game)
    -- (plain: the premise is no way round, the guard's wait: the oncoming swerve (q140a) is a way round)
    if plain then vown(game).debugVeh().SWERVE_ON = false end
    local _, hit = drive(game, F, 20, nil, function(g, st)
      local b = FT.boxes(F)[501]
      if b and not r.tBrake and b.y - g.car.y < 100 then r.tBrake = g.t end
      r.waited = r.waited or (st and st.trafficWait ~= nil)
      if b then
        local gp = sideGap(ownBox(g), b)
        if gp then r.gap = min(r.gap, gp) end
      end
      if r.tBrake then r.vMin = min(r.vMin, FC.speed(g.car)) end
    end)
    r.hit = hit
  end)
  sty.gripShare, sp.CURVE_MEAN_K = share, meanK
  if not ok then error(err, 0) end
  r.br = guardEvents(game, "brake", r.ev0)
  return r
end

-- The premise of this case is the stop (no way round when it is checked):
-- run without the grip prior and the curve mean, as before 0.4.3 5b.
T.test("vown traffic: an oncoming car in our lane stops in front of us -> the guard brakes, no contact, the run "
  .. "waits behind it (no park, no stop)", function()
  local r = wrongSide(true)
  local game, br = r.game, r.br
  T.eq(r.hit, nil, "no contact")
  T.ok(#br >= 1 and br[1].id == 501, "the guard braked for it: " .. #br)
  T.eq(geState(game), "driving", "the run goes on: " .. trail(game))
  T.ok(r.waited, "TRAFFIC_WAIT behind the stopped car")
  T.eq(msg(game, "parked"), nil, "no park")
  T.eq(msg(game, "stopping"), nil, "no run-level stop")
  io.write(string.format("vown traffic: wrong-side car: guard brake at tc %s, v %s, best %s\n",
    tostring(br[1] and br[1].tc), tostring(br[1] and br[1].v), tostring(br[1] and br[1].best)))
end)

-- With the defaults (0.4.3 5b: the grip prior) the way round fits when it is
-- checked, so fearless swerves past without stopping (stop only when the way
-- round does not fit), at least the side gap of a car gone round
-- (style.sideGap, as test_vown_standing).
T.test("vown traffic: an oncoming car in our lane stops in front of us, the defaults -> swerves past it, no "
  .. "contact, no park, side gap >= sideGap", function()
  local r = wrongSide(false)
  local game = r.game
  T.eq(r.hit, nil, "no contact")
  T.eq(geState(game), "driving", "the run goes on: " .. trail(game))
  T.eq(msg(game, "parked"), nil, "no park")
  T.eq(msg(game, "stopping"), nil, "no run-level stop")
  T.ok(r.vMin > 1, string.format("no stop on the way round: the least speed %.2f m/s", r.vMin))
  T.ok(r.gap < math.huge, "passed beside it")
  T.ok(r.gap >= r.sideGap - 1e-6, string.format("side gap %.2f m >= %.2f m", r.gap, r.sideGap))
  io.write(string.format("vown traffic: wrong-side car, defaults: side gap %.2f m (bound %.2f), least v %.2f m/s, "
    .. "waited %s, guard brakes %d\n", r.gap, r.sideGap, r.vMin, tostring(r.waited), #r.br))
end)

-- 4. Steady pedals while following and cruising (0.4.2 9d) ----------------------------------------

-- The pedals over [t0, t1] s of a run: switches (the active pedal turning
-- from throttle > 0.02 to brake > 0.02 or back), the throttle's mean, std
-- and largest value, the speed's range. step(game) per frame (default the
-- GE step; onFrame(game, st) after it).
local function pedalStats(game, maxS, t0, t1, onFrame)
  local r = {switches = 0, n = 0, thrMax = 0, vLo = math.huge, vHi = -math.huge, brkN = 0, range5 = 0}
  local bin, bLo, bHi = nil, nil, nil
  local act, sx, sxx = nil, 0, 0
  local start = game.t
  while game.t < start + maxS do
    step(game)
    local st = vown(game).debugState()
    if onFrame then onFrame(game, st) end
    local el = game.t - start
    if el >= t0 and el <= t1 then
      local vals = game.car.electrics.values
      local thr, brk = vals.throttle or 0, vals.brake or 0
      local a = thr > 0.02 and "t" or (brk > 0.02 and "b" or nil)
      if a then
        if act and a ~= act then r.switches = r.switches + 1 end
        act = a
      end
      r.n, sx, sxx = r.n + 1, sx + thr, sxx + thr * thr
      r.thrMax = max(r.thrMax, thr)
      local v = FC.speed(game.car)
      r.vLo, r.vHi = min(r.vLo, v), max(r.vHi, v)
      r.coast = st and st.plan and st.plan.coast
      if brk > 0.02 then r.brkN = r.brkN + 1 end
      -- the speed's range within each 5 s of the span (a slow drift is no saw)
      local b = math.floor((el - t0) / 5)
      if b ~= bin then bin, bLo, bHi = b, v, v end
      bLo, bHi = min(bLo, v), max(bHi, v)
      r.range5 = max(r.range5, bHi - bLo)
    end
  end
  r.thrMean = sx / max(r.n, 1)
  r.thrStd = sqrt(max(sxx / max(r.n, 1) - r.thrMean * r.thrMean, 0))
  r.perFive = r.switches * 5 / (t1 - t0)
  return r
end

-- Behind a car at a steady 21 m/s on a straight (the 0.4.1 log 184508,
-- luxsedan ~832-838 s: throttle <-> brake every 0.2-0.4 s). car: the fake
-- car's options (a gearbox, the drive's lag behind the pedals).
local function followSteady(fps, car)
  car.speed = 21
  local game = newGame({noPass = true, segments = {{len = 3000}}, car = car})
  game.frameDt = function() return 1 / fps end
  local F = FT.install(game, {{id = 304, path = north(45 + 2.25, 4000), speed = 21, len = 4.5, wid = 1.9}})
  startOwn(game)
  local worst, hit = math.huge, nil
  local r = pedalStats(game, 70, 20, 70, function(g, st)
    local box = FT.boxes(F)[304]
    local gap = (box.y - box.hl) - (g.car.y + OWN_FRONT)
    local v = FC.speed(g.car)
    if g.t > 20 then worst = min(worst, gap - bound(v, 21, st and st.lim and st.lim.stop or 7)) end
    if not hit and #FT.touching(F, ownBox(g)) > 0 then hit = g.t end
  end)
  r.worst, r.hit, r.game = worst, hit, game
  return r
end

for _, case in ipairs({{fps = 60, car = {}, tag = "60 fps"},
  {fps = 20, car = {gearbox = FC.MANUAL6, pedalTau = 0.1}, tag = "20 fps, gearbox, pedal lag 0.1 s"}}) do
  T.test("vown traffic: following a car at a steady 21 m/s (" .. case.tag .. ") -> a steady part throttle, no "
    .. "throttle <-> brake flapping", function()
    local r = followSteady(case.fps, case.car)
    T.eq(r.hit, nil, "no contact")
    T.ok(geState(r.game) == "driving", "the run goes on: " .. trail(r.game))
    T.ok(r.perFive <= 1, string.format("throttle <-> brake switches %d over 50 s (%.2f per 5 s)", r.switches, r.perFive))
    T.ok(r.thrStd <= 0.1, string.format("the throttle steady: std %.3f (mean %.3f)", r.thrStd, r.thrMean))
    T.ok(r.thrMax < 0.5, string.format("no throttle swings (0 <-> 0.6): the largest %.2f", r.thrMax))
    T.ok(r.vLo > 20.5 and r.vHi < 21.5, string.format("about the car's speed: %.2f .. %.2f", r.vLo, r.vHi))
    T.ok(r.worst > -0.5, string.format("the gap above the following bound: the least margin %.2f m", r.worst))
    io.write(string.format("vown traffic: steady following 21 m/s, %s: %d switches / 50 s, throttle mean %.3f std %.3f"
      .. " max %.2f, v %.2f .. %.2f, coast %s, bound margin %.2f m\n", case.tag, r.switches, r.thrMean, r.thrStd, r.thrMax,
      r.vLo, r.vHi, tostring(r.coast), r.worst))
  end)
end

-- Free cruise at a speed cap: at 10 fps the scan's ray budget caps the speed
-- at its reach ("reach", test_vown), a car with the power to hold it.
T.test("vown traffic: free cruise at the scan's speed cap (10 fps, pedal lag 0.1 s) -> a steady part throttle",
  function()
  local game = newGame({segments = {{len = 6000}}, car = {speed = 30, powerAccel = 260, drag = 0.00016, pedalTau = 0.1}})
  game.frameDt = function() return 1 / 10 end
  startOwn(game)
  local lims = {}
  local r = pedalStats(game, 80, 40, 80, function(g, st)
    if g.t > 40 and st and st.plan then lims[tostring(st.plan.lim)] = (lims[tostring(st.plan.lim)] or 0) + 1 end
  end)
  T.ok(geState(game) == "driving", "the run goes on: " .. trail(game))
  T.ok((lims.reach or 0) > 0, "at the scan's cap")
  T.ok(r.perFive <= 1, string.format("throttle <-> brake switches %d over 40 s", r.switches))
  T.ok(r.thrStd <= 0.1, string.format("the throttle steady: std %.3f (mean %.3f)", r.thrStd, r.thrMean))
  T.ok(r.vHi - r.vLo < 1, string.format("a steady speed: %.2f .. %.2f", r.vLo, r.vHi))
  io.write(string.format("vown traffic: free cruise at the reach cap, 10 fps: %d switches / 40 s, throttle mean %.3f"
    .. " std %.3f max %.2f, v %.2f .. %.2f, coast %s\n", r.switches, r.thrMean, r.thrStd, r.thrMax, r.vLo, r.vHi,
    tostring(r.coast)))
end)

-- Cruising towards the route window's moving end (0.4.3 P, the play test
-- 26.11., log 195647 ge 1164-1208, luxsedan: the profile's braking ~1.7
-- m/s^2 under the window length's 2.5, plan.lim none <-> window every 1-3
-- frames, 11-25 throttle <-> brake switches in 4 s). A lower grip gives the
-- low braking here. noWant: GE ignores the car's win_want (the window stays
-- GE's own length, as where Earth's local route ends: the end moves on with
-- the car and binds). dirty: the profile rebuilt every that many frames
-- (the game's radar and limit rebuilds).
local function dropWant(game)
  local M = rawget(game.genv, "fearless_main")
  local on = M.onVehicleMessage
  M.onVehicleMessage = function(m, ...)
    if type(m) == "table" and m.kind == "win_want" then return end
    return on(m, ...)
  end
end

-- The route windows GE queued for the car (fearless_vdrive.setPath) held
-- back: delay(t) -> s to hold the one queued at t (its order kept), or false
-- to drop it. Call after each step (the queue is drained at the next).
local function windowHold(delay)
  local held = {}
  return function(game)
    local q, keep = game.vehQueue, {}
    for _, code in ipairs(q) do
      if code:find("setPath(", 1, true) then
        local d = delay(game.t)
        if d then
          local due = game.t + d
          if held[#held] then due = max(due, held[#held].due) end
          held[#held + 1] = {due = due, code = code}
        end
      else
        keep[#keep + 1] = code
      end
    end
    while held[1] and held[1].due <= game.t + 1e-9 do
      keep[#keep + 1] = table.remove(held, 1).code
    end
    game.vehQueue = keep
  end
end

-- A deterministic jitter in [0, span] s (a Park-Miller sequence).
local function jitter(span, seed)
  local x = seed or 12345
  return function()
    x = (x * 16807) % 2147483647
    return span * x / 2147483647
  end
end

local function windowCruise(cs)
  local game = newGame({segments = {{len = cs.len or 12000}}, car = {speed = cs.v0, pedalTau = 0.1,
    frictionCoefScale = cs.mu, powerAccel = cs.power, drag = cs.power and 0.00016 or nil}})
  game.frameDt = function() return 1 / cs.fps end
  startOwn(game)
  if cs.noWant then dropWant(game) end
  local hold = cs.delay and windowHold(cs.delay) or nil
  local n, moving, frames, winMax = 0, 0, 0, 0
  local r = pedalStats(game, 60, 20, 60, function(g, st)
    if hold then hold(g) end
    n = n + 1
    if st and n % cs.dirty == 0 then st.profDirty = true end
    if g.t > 20 and st and st.plan then
      frames = frames + 1
      if st.plan.v_end then moving = moving + 1 end
      winMax = max(winMax, st.win and st.win.length or 0)
    end
  end)
  r.moving, r.frames, r.winMax, r.game = moving, frames, winMax, game
  return r
end

for _, cs in ipairs({
  {fps = 60, v0 = 30, mu = 0.45, dirty = 2, noWant = true, tag = "~36 m/s, 60 fps"},
  {fps = 20, v0 = 30, mu = 0.45, dirty = 3, noWant = true, tag = "~37 m/s, 20 fps"},
  {fps = 60, v0 = 60, mu = 0.55, power = 260, dirty = 2, noWant = true, tag = "~62 m/s, 60 fps"},
  {fps = 30, v0 = 60, mu = 0.55, power = 260, dirty = 3, noWant = true, tag = "~62 m/s, 30 fps"},
  -- the windows' period jittered to 0.5 +- 0.2 s (0.4.3 review: the end's speed fades after VEH.END_KEEP s)
  {fps = 60, v0 = 30, mu = 0.45, dirty = 2, noWant = true, delay = jitter(0.2, 4711),
    tag = "~36 m/s, 60 fps, windows 0.5 +- 0.2 s"},
  {fps = 20, v0 = 30, mu = 0.45, dirty = 3, noWant = true, delay = jitter(0.2, 99),
    tag = "~37 m/s, 20 fps, windows 0.5 +- 0.2 s"}}) do
  T.test("vown traffic: cruising towards the moving route window's end (" .. cs.tag .. ", pedal lag 0.1 s, the"
    .. " profile rebuilt every " .. cs.dirty .. " frames) -> no throttle <-> brake saw", function()
    local r = windowCruise(cs)
    local brk = r.brkN / max(r.n, 1)
    io.write(string.format("vown traffic: window-end cruise, %s: %d switches / 40 s, brake %.1f %%, throttle mean %.3f"
      .. " std %.3f, v %.2f .. %.2f (5 s range %.2f), window %.0f m\n", cs.tag, r.switches, 100 * brk, r.thrMean,
      r.thrStd, r.vLo, r.vHi, r.range5, r.winMax))
    T.ok(geState(r.game) == "driving", "the run goes on: " .. trail(r.game))
    T.ok(r.moving > 0.9 * r.frames, string.format("the window's end measured moving: %d of %d frames", r.moving,
      r.frames))
    T.ok(r.perFive <= 1, string.format("throttle <-> brake switches %d over 40 s (%.2f per 5 s)", r.switches, r.perFive))
    T.ok(brk < 0.02, string.format("the brake on %.1f %% of the frames", 100 * brk))
    T.ok(r.thrStd <= 0.1, string.format("the throttle steady: std %.3f (mean %.3f)", r.thrStd, r.thrMean))
    T.ok(r.range5 < 1, string.format("the speed steady: at most %.2f m/s within 5 s (%.2f .. %.2f)", r.range5, r.vLo,
      r.vHi))
  end)
end

-- Windows that stop arriving (0.4.3 review): the stale window's end no
-- longer moves, so the car brakes towards it. The end's speed (VEH.endV) is
-- kept END_KEEP s after the last window and faded out by END_FADE; with
-- END_HOLD's 1.5 s the brake came 1.08 s after the gap (0.03 s with the
-- end's speed 0). zero: the end's speed set to 0 when the gap starts (the
-- reference). Returns the brake's delay (s) after the first missing window.
local function windowGap(fps, zero)
  local game = newGame({segments = {{len = 12000}}, car = {speed = 30, pedalTau = 0.1, frictionCoefScale = 0.45}})
  game.frameDt = function() return 1 / fps end
  startOwn(game)
  dropWant(game)
  local t0 = game.t + 25
  local gapAt = nil
  local hold = windowHold(function(t)
    if t < t0 then return 0 end
    gapAt = gapAt or t
    return false
  end)
  local tBrake, vEndAtGap = nil, nil
  while game.t < t0 + 6 and not tBrake do
    step(game)
    hold(game)
    local st = vown(game).debugState()
    if gapAt and not vEndAtGap then
      vEndAtGap = st and st.plan and st.plan.v_end or 0
      if zero and st and st.endM then st.endM.v = 0 end
    end
    if gapAt and game.car.electrics.values.brake and game.car.electrics.values.brake > 0.02 then tBrake = game.t end
  end
  return {game = game, delay = gapAt and tBrake and tBrake - gapAt, vEnd = vEndAtGap}
end

for _, fps in ipairs({60, 20}) do
  T.test("vown traffic: the route windows stop arriving during a window-end cruise (" .. fps .. " fps) -> the brake"
    .. " starts at most 0.5 s later than with the end's speed 0", function()
    local r, r0 = windowGap(fps), windowGap(fps, true)
    T.ok(r.vEnd and r.vEnd > 10, string.format("the end measured moving at the gap: %s m/s", tostring(r.vEnd)))
    T.ok(r.delay and r0.delay, string.format("the brake engaged: %s s (reference %s s)", tostring(r.delay),
      tostring(r0.delay)))
    if r.delay and r0.delay then
      T.ok(r.delay - r0.delay <= 0.5, string.format("the brake %.2f s after the gap, %.2f s with vEnd 0", r.delay,
        r0.delay))
    end
    io.write(string.format("vown traffic: window gap, %d fps: brake %.2f s after the gap (vEnd 0: %.2f s), vEnd %.1f"
      .. " m/s\n", fps, r.delay or -1, r0.delay or -1, r.vEnd or -1))
  end)
end

-- With the car's want (VEH.brakeWant) GE cuts a window long enough for the
-- profile's braking: its end no longer binds the speed.
T.test("vown traffic: under a low profile braking the car wants a window long enough for it -> the window's end"
  .. " does not bind", function()
  local WIN = require("env").newEnv({}).require("fearless/window")
  local r = windowCruise({fps = 60, v0 = 30, mu = 0.45, dirty = 2})
  local st = vown(r.game).debugState()
  local v = FC.speed(r.game.car)
  T.ok(geState(r.game) == "driving", "the run goes on: " .. trail(r.game))
  T.ok(msg(r.game, "win_want") ~= nil, "a win_want sent")
  T.ok(r.winMax > WIN.length(v) + 50, string.format("the window %.0f m, GE's own %.0f m at %.1f m/s", r.winMax,
    WIN.length(v), v))
  T.ok(v > 40, string.format("the speed not bound at the short window's ~35 m/s: %.1f m/s", v))
  T.ok(r.perFive <= 1 and r.brkN == 0, string.format("no saw: %d switches, %d brake frames", r.switches, r.brkN))
  io.write(string.format("vown traffic: window want under a low braking: window %.0f m (GE's own %.0f m) at %.1f m/s,"
    .. " brake %.2f m/s^2, %d switches\n", r.winMax, WIN.length(v), v, st.lim and st.lim.brake or -1, r.switches))
end)

-- The goal approach: a still end keeps the full planned braking. The
-- route ends at len m; a goal that does not move (mu 1: no window want, the
-- same windows as before the change) and one entering the window after a
-- cruise on its moving end (mu 0.45, noWant). HEAD's (2e39197) numbers:
-- the stop's y, the peak deceleration over 0.2 s and the braking's start
-- after the goal entered the window (a deceleration over 0.8 m/s^2).
local function goalRun(cs)
  local game = newGame({segments = {{len = cs.len}}, car = {speed = cs.v0, pedalTau = 0.1, frictionCoefScale = cs.mu}})
  game.frameDt = function() return 1 / cs.fps end
  startOwn(game)
  if cs.noWant then dropWant(game) end
  local hist, peak, tSeen, tBrake = {}, 0, nil, nil
  local t1, back = game.t + 400, math.floor(0.2 * cs.fps)
  while game.t < t1 and geState(game) == "driving" do
    step(game)
    local st = vown(game).debugState()
    local v = FC.speed(game.car)
    hist[#hist + 1] = {t = game.t, v = v}
    local h = hist[#hist - back]
    if tSeen and h then
      local a = (h.v - v) / (game.t - h.t)
      peak = max(peak, a)
      if not tBrake and a > 0.8 then tBrake = game.t end
    end
    if not tSeen and st and st.path and st.goalS and st.goalS <= st.path.length then tSeen = game.t end
  end
  return {game = game, y = game.car.y, peak = peak, delay = tSeen and tBrake and tBrake - tSeen}
end

for _, cs in ipairs({
  {fps = 60, v0 = 30, len = 1500, mu = 1, y = 1499.00, peak = 5.10, delay = 5.20, tag = "a still goal from 30 m/s"},
  {fps = 60, v0 = 60, len = 2500, mu = 1, y = 2499.01, peak = 5.19, delay = 6.05, tag = "a still goal from 60 m/s"},
  {fps = 60, v0 = 30, len = 3000, mu = 0.45, noWant = true, y = 2998.77, peak = 2.34, delay = 0.02,
    tag = "the goal after a window-end cruise, 60 fps"},
  {fps = 20, v0 = 30, len = 3000, mu = 0.45, noWant = true, y = 2998.75, peak = 2.38, delay = 0.05,
    tag = "the goal after a window-end cruise, 20 fps"}}) do
  T.test("vown traffic: " .. cs.tag .. " -> the stop and its braking as before (a still end brakes in full)", function()
    local r = goalRun(cs)
    T.eq(geState(r.game), "parked", "parked at the goal: " .. trail(r.game))
    T.ok(abs(r.y - cs.y) < 0.1, string.format("stopped at y %.2f (before %.2f)", r.y, cs.y))
    T.ok(r.peak < cs.peak + 0.1, string.format("the peak deceleration %.2f m/s^2 (before %.2f)", r.peak, cs.peak))
    T.ok(r.delay and r.delay <= cs.delay + 0.5, string.format("the braking %.2f s after the goal came into the window"
      .. " (before %.2f)", r.delay or -1, cs.delay))
    io.write(string.format("vown traffic: %s: stop y %.2f (before %.2f), peak %.2f (%.2f), braking +%.2f s (%.2f)\n",
      cs.tag, r.y, cs.y, r.peak, cs.peak, r.delay or -1, cs.delay))
  end)
end

-- No throttle sawing in a bend (the 0.4.2 play test, log 185926 ~357-360 s,
-- luxsedan accelerating through an R 95 m bend: the throttle reversed by
-- 0.05-0.15 at almost every 20 Hz sample, 3.4 a second). In the game the
-- profile is rebuilt from the car's place nearly every frame; the plan's
-- acceleration at the car then depended on where it was between two path
-- samples (fearless/speed forward pass), so it is rebuilt every frame here.
-- Reversals: two successive 20 Hz throttle steps over 0.05, opposite signs
-- (the log's measure). Before the fix: 1.72 / 1.79 a second.
for _, case in ipairs({{car = {}, tag = "20 fps"},
  {car = {gearbox = FC.MANUAL6, pedalTau = 0.1}, tag = "20 fps, gearbox, pedal lag 0.1 s"}}) do
  T.test("vown traffic: accelerating and cruising through an R 100 m bend, the profile rebuilt every frame ("
    .. case.tag .. ") -> no throttle sawing", function()
    local car = {speed = 8}
    for k, v in pairs(case.car) do car[k] = v end
    local game = newGame({segments = {{len = 60}, {r = 100, deg = 170}, {len = 400}}, car = car})
    game.frameDt = function() return 1 / 20 end
    startOwn(game)
    local xs, tOn, t1 = {}, 0, game.t + 30
    while game.t < t1 do
      local st0 = vown(game).debugState()
      if st0 then st0.profDirty = true end
      step(game)
      local st = vown(game).debugState()
      if st and st.plan and abs(st.plan.k or 0) > 0.004 then
        local thr = game.car.electrics.values.throttle or 0
        xs[#xs + 1] = thr
        if thr > 0.02 then tOn = tOn + 1 / 20 end
      end
    end
    local rev = 0
    for i = 2, #xs - 1 do
      local d1, d2 = xs[i] - xs[i - 1], xs[i + 1] - xs[i]
      if abs(d1) > 0.05 and abs(d2) > 0.05 and d1 * d2 < 0 then rev = rev + 1 end
    end
    local span = #xs / 20
    T.ok(geState(game) == "driving", "the run goes on: " .. trail(game))
    T.ok(span > 10 and tOn > 4, string.format("in the bend %.1f s, %.1f s of it on the throttle", span, tOn))
    T.ok(rev / span <= 1, string.format("throttle reversals %d over %.1f s (%.2f a second)", rev, span, rev / span))
    io.write(string.format("vown traffic: R 100 m bend, profile rebuilt every frame, %s: %d throttle reversals over"
      .. " %.1f s (%.2f / s), %.1f s on the throttle\n", case.tag, rev, span, rev / span, tOn))
  end)
end

-- A free drive through an R 25 m roundabout built like the snapped route:
-- nodes 3.7-9.4 m apart, each up to 0.35 m off the circle (the 0.4.2 play
-- test, log 223149 634-672 s: the 3-point curvature 0.022-0.065, v 8 <->
-- 9.7 m/s every ~1.5 s, throttle up to 1 and brake 0.92 at the entry).
-- Before the fix: 20 fps 5 switches over 12.6 s (1.98 per 5 s), the throttle
-- 0.80 inside the entry braking (the plan +3 m/s^2 for 4 m into the ramp),
-- steering reversals 0.7 / s; 60 fps 3 (1.16 per 5 s). The 20 fps steering
-- keeps a damped recovery after the entry (the car enters ~1 m/s faster).
for _, case in ipairs({{fps = 60, perFive = 1, thr = 0.6, steer = 0.2},
    {fps = 20, perFive = 1.5, thr = 0.6, steer = 0.6}}) do
  T.test(string.format("vown traffic: free through an R 25 m roundabout of irregular nodes (%d fps, gearbox, pedal"
    .. " lag 0.1 s) -> no throttle <-> brake pumping, no steering jitter", case.fps), function()
    local R25 = 25
    local game = newGame({segments = {{len = 60}, {r = R25, deg = 300,
      steps = {6.6, 4.1, 8.0, 3.8, 7.4, 4.5, 9.4, 5.3, 3.7, 6.7},
      jitter = {0.3, -0.2, 0.1, -0.35, 0.25, 0, -0.15, 0.2, -0.3}}, {len = 300}},
      car = {speed = 8, gearbox = FC.MANUAL6, pedalTau = 0.1}})
    game.frameDt = function() return 1 / case.fps end
    startOwn(game)
    local act, sw, span, thrMax = nil, 0, 0, 0
    local srev, prevS, prevSD = 0, nil, nil
    local t1 = game.t + 25
    while game.t < t1 do
      step(game)
      local st = vown(game).debugState()
      if st and st.plan and abs(st.plan.k or 0) > 0.6 / R25 and FC.speed(game.car) > 3 then
        local vals = game.car.electrics.values
        local thr, brk, s = vals.throttle or 0, vals.brake or 0, vals.steering_input or 0
        span = span + 1 / case.fps
        local a = thr > 0.02 and "t" or (brk > 0.02 and "b" or nil)
        if a then
          if act and a ~= act then sw = sw + 1 end
          act = a
        end
        if prevS and abs(s - prevS) > 0.004 then
          local d = s - prevS
          if prevSD and d * prevSD < 0 then srev = srev + 1 end
          prevSD = d
        end
        prevS, thrMax = s, max(thrMax, thr)
      end
    end
    local perFive, steer = sw * 5 / max(span, 1), srev / max(span, 1)
    T.ok(span > 10, string.format("in the roundabout %.1f s", span))
    T.ok(perFive <= case.perFive, string.format("throttle <-> brake switches %d over %.1f s (%.2f per 5 s)", sw, span,
      perFive))
    T.ok(thrMax < case.thr, string.format("no throttle burst inside the entry braking: the largest %.2f", thrMax))
    T.ok(steer <= case.steer, string.format("steering reversals %d (%.2f a second)", srev, steer))
    io.write(string.format("vown traffic: R 25 m roundabout of irregular nodes, %d fps: %d switches over %.1f s (%.2f"
      .. " per 5 s), throttle max %.2f, steering reversals %.2f / s\n", case.fps, sw, span, perFive, thrMax, steer))
  end)
end

-- Behind a car at a steady 17 m/s down a descent (the 0.4.2 play test, log
-- 223149 ~285 s, nine on a 13 % descent: throttle <-> brake 12 times in 5 s,
-- the throttle 0 <-> 0.7). The profile's ramp down to the car ahead's
-- stopping point brakes with the stopping capability less the descent's
-- pull; the comfort gap was sized on the level capability and fell inside
-- that ramp, so the car rode the hard stop's ramp (the plan's acceleration
-- +3.7 / -4 between two path samples) instead of the comfort target. The
-- ground and the car ahead's path follow the grade. Before the fix: 118
-- switches over 40 s at 13 % (20 fps), 10 at 5 % (60 fps, the comfort
-- target's 0.25 m/s steps). The 5 % case keeps a known residual (14
-- switches / 40 s, the comfort target's COMFORT_MOVE steps; a 0.1 m/s step
-- lost the plan's continuity in a pass): its bound is 2 per 5 s until the
-- tighter following of the pass prediction task replaces the steps.
local function followDescent(fps, grade)
  local R = require("fake_rays")
  local world = R.newWorld({ground = function(_, y) return grade * y end})
  local game = newGame({noPass = true, segments = {{len = 3000}},
    car = {speed = 17, world = world, gearbox = FC.MANUAL6, pedalTau = 0.1}})
  game.frameDt = function() return 1 / fps end
  local y0 = 45 + 2.25
  local F = FT.install(game, {{id = 305, path = {{1.75, y0, grade * y0}, {1.75, 4000, grade * 4000}}, speed = 17,
    len = 4.5, wid = 1.9}})
  startOwn(game)
  local worst, hit = math.huge, nil
  local r = pedalStats(game, 60, 20, 60, function(g, st)
    local box = FT.boxes(F)[305]
    local gap = (box.y - box.hl) - (g.car.y + OWN_FRONT)
    local v = FC.speed(g.car)
    local a = (st and st.lim and st.lim.stop or 7) + 9.81 * grade
    if g.t > 20 then worst = min(worst, gap - bound(v, 17, a)) end
    if not hit and #FT.touching(F, ownBox(g)) > 0 then hit = g.t end
  end)
  r.worst, r.hit, r.game = worst, hit, game
  return r
end

for _, case in ipairs({{fps = 20, grade = -0.13}, {fps = 60, grade = -0.13},
    {fps = 60, grade = -0.05, perFive = 2}}) do
  T.test(string.format("vown traffic: following a car at a steady 17 m/s down a %d %% descent (%d fps, gearbox, pedal"
    .. " lag 0.1 s) -> no throttle <-> brake pumping", math.floor(-case.grade * 100 + 0.5), case.fps), function()
    local r = followDescent(case.fps, case.grade)
    T.eq(r.hit, nil, "no contact")
    T.ok(geState(r.game) == "driving", "the run goes on: " .. trail(r.game))
    T.ok(r.perFive <= (case.perFive or 1),
      string.format("throttle <-> brake switches %d over 40 s (%.2f per 5 s)", r.switches, r.perFive))
    T.ok(r.thrMax < 0.3, string.format("no throttle swings (0 <-> 0.7): the largest %.2f", r.thrMax))
    T.ok(r.vLo > 16.5 and r.vHi < 17.5, string.format("about the car's speed: %.2f .. %.2f", r.vLo, r.vHi))
    T.ok(r.worst > -0.5, string.format("the gap above the descent's following bound: the least margin %.2f m", r.worst))
    io.write(string.format("vown traffic: following 17 m/s down %.0f %%, %d fps: %d switches / 40 s, throttle max %.2f,"
      .. " v %.2f .. %.2f, bound margin %.2f m\n", -case.grade * 100, case.fps, r.switches, r.thrMax, r.vLo, r.vHi,
      r.worst))
  end)
end

-- 0.4.8 fix C (log 231239, 23:15:12, ge_t 376.8): handed back to the AI at
-- 52.6 m/s with a lead 226 m ahead at 14 m/s, the car braked at brake 1.0
-- for ~2 s (52 -> 32 m/s, lim "vehicle"). The comfort target (fearless/guard
-- comfort: vL + COMFORT_K (gap - g*), g* sized on the own speed now, ~190 m
-- at 52 m/s) appeared at once at ~22 m/s as the whole profile's cap, where
-- ~4 m/s^2 was needed; the same step comes whenever a slow lead appears
-- (a respawn, a crest) inside the comfort's reach of a fast car.
-- appear: the lead is not there at the start and comes in at 226 m ahead
-- after 1 s of the own drive (FT.respawn); else it is there at the hand-back.
local function fastApproach(appear)
  local v0, vL, gap0 = 52, 14, 226
  local game = newGame({noPass = true, segments = {{len = 6000}}, car = {speed = v0}})
  local F = FT.install(game, {{id = 307, path = north(0, 7000), s0 = gap0 + OWN_FRONT + 2.25, speed = vL,
    len = 4.5, wid = 1.9, gone = appear or nil}})
  local r = {game = game, aMax = 0, ev0 = #game.events + 1, minGap = math.huge}
  startOwn(game)
  local t0, hist, vIn = game.t, {}, nil
  r.ok, r.hit = drive(game, F, 45, nil, function(g)
    local el, v = g.t - t0, FC.speed(g.car)
    if appear and not r.tIn and el >= 1 then
      r.tIn, vIn = el, v
      FT.respawn(F, 307, g.car.y + OWN_FRONT + gap0 + 2.25)
    end
    if not appear or r.tIn then
      hist[#hist + 1] = {t = el, v = v}
      while #hist > 1 and hist[1].t < el - 0.5 do table.remove(hist, 1) end
      if #hist > 1 and hist[#hist].t - hist[1].t >= 0.45 then
        local a = (hist[1].v - v) / (hist[#hist].t - hist[1].t)
        if a > r.aMax then r.aMax, r.tMax, r.vMax = a, el, v end
      end
      local box = FT.boxes(F)[307]
      local gap = (box.y - box.hl) - (g.car.y + OWN_FRONT)
      r.minGap, r.gap, r.v = min(r.minGap, gap), gap, v
    end
  end)
  r.vIn = vIn or v0
  return r
end

for _, appear in ipairs({false, true}) do
  T.test("vown traffic: at 52 m/s, a lead at 14 m/s 226 m ahead " .. (appear and "comes in during the drive"
    or "at the hand-back") .. " -> comfort braking (<= 5 m/s^2), no guard brake, settles at the follow gap",
    function()
      local r = fastApproach(appear)
      T.eq(r.hit, nil, "no contact")
      T.ok(r.vIn > 45, string.format("fast when the lead is first seen: %.2f m/s", r.vIn))
      T.ok(r.aMax <= 5, string.format("the braking over any 0.5 s stays comfort: the largest %.2f m/s^2 (at %.2f s,"
        .. " %.2f m/s)", r.aMax, r.tMax or -1, r.vMax or -1))
      T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no veh_guard brake")
      local gs = gStar(14, 14, 7)
      T.ok(abs(r.v - 14) < 1, string.format("at the lead's speed in the end: %.2f m/s", r.v))
      T.ok(abs(r.gap - gs) < 0.4 * gs, string.format("at the follow gap in the end: %.2f m (g* %.2f m)", r.gap, gs))
      T.ok(geState(r.game) == "driving", "the run goes on: " .. trail(r.game))
      io.write(string.format("vown traffic: fast approach (%s): seen at %.2f m/s, the hardest braking %.2f m/s^2,"
        .. " the end gap %.2f m (g* %.2f) at %.2f m/s, the least gap %.2f m\n", appear and "appears" or "hand-back",
        r.vIn, r.aMax, r.gap, gs, r.v, r.minGap))
    end)
end

-- 0.4.8 fix F (Codex's re-review of fix C, F1): the 226 m hand-back
-- approach, the lead braking at 2 m/s^2 one second into the entry (to
-- vEnd: a stop, or 5 m/s). The entry's ramp kept 4 m/s^2 while the lead's
-- stopping point drew in; the hard stop stopped fitting and the car stepped
-- to full brake, 1.62 m short (Codex). With the entry's rate raised to the
-- relative need it brakes smoothly: no 0.5 s step far above the need, no
-- guard brake. need: the constant rate that brings the car to the lead's
-- motion now (its speed and its 2 m/s^2 down to vEnd) 4 m behind it, the
-- largest after the lead's braking began. Measured while the car is in the
-- lead's lane behind it (a standing lead may be gone round).
-- 0.4.8 fix G (G1, Codex's 2nd re-review): the same with the lead braking at
-- 4 m/s^2: the entry cleared at need 5.29 (> 0.7 x stopCap) while obsHard
-- was false, a flat target, full pedal and 9.82 m/s^2 over 0.5 s. Now the
-- ramp stays on, its rate clamped to stopCap(): no full pedal.
for _, c in ipairs({{2, 0}, {2, 5}, {4, 0}, {4, 5}}) do
  local aL, vEnd = c[1], c[2]
  T.test("vown traffic: fix F1, at 52 m/s the 226 m lead brakes at " .. aL .. " m/s^2 to " .. vEnd .. " m/s 1 s"
    .. " into the entry -> braking rises smoothly with the need, no guard brake, >= 4 m behind, no contact", function()
    local v0, vL0, gap0 = 52, 14, 226
    local tB = nil
    local function vLAt(t) return tB and t > tB and max(vEnd, vL0 - aL * (t - tB)) or vL0 end
    local game = newGame({noPass = true, segments = {{len = 6000}}, car = {speed = v0}})
    local F = FT.install(game, {{id = 307, path = north(0, 7000), s0 = gap0 + OWN_FRONT + 2.25, speed = vLAt,
      len = 4.5, wid = 1.9}})
    local ev0 = #game.events + 1
    startOwn(game)
    local t0, hist = game.t, {}
    tB = t0 + 1
    local aMax, tMax, vMax, need, needAt, minGap, brkMax = 0, nil, nil, 0, 0, math.huge, 0
    local ok, hit = drive(game, F, 30, nil, function(g)
      local el, v = g.t - t0, FC.speed(g.car)
      hist[#hist + 1] = {t = el, v = v}
      while #hist > 1 and hist[1].t < el - 0.5 do table.remove(hist, 1) end
      local box = FT.boxes(F)[307]
      local gap = (box.y - box.hl) - (g.car.y + OWN_FRONT)
      if abs(g.car.x - box.x) < 1.9 and gap > -1 then
        local vl = vLAt(g.t)
        local dv = max(0, v - vl)
        -- the lead's distance to its end speed (it brakes at aL until vEnd)
        local sL = vl > vEnd and (vl * vl - vEnd * vEnd) / (2 * aL) or 0
        local tL = vl > vEnd and (vl - vEnd) / aL or 0
        -- crude: stop/match against the lead's end state from now
        local room = gap - 4 + sL - vEnd * tL
        local nd = g.t > tB and dv > 0 and (v * v - vEnd * vEnd) / (2 * max(1, room + vEnd * (v - vEnd) / max(1, v)))
          or 0
        if #hist > 1 and hist[#hist].t - hist[1].t >= 0.45 then
          local a = (hist[1].v - v) / (hist[#hist].t - hist[1].t)
          if a > aMax then aMax, tMax, vMax, needAt = a, el, v, nd end
        end
        need, minGap = max(need, nd), min(minGap, gap)
        brkMax = max(brkMax, g.car.electrics.values.brake or 0)
      end
    end)
    T.eq(hit, nil, "no contact")
    T.eq(#guardEvents(game, "brake", ev0), 0, "no veh_guard brake")
    T.ok(minGap >= 4, string.format("the least gap %.2f m", minGap))
    T.ok(aMax <= need + 2, string.format("no step far above the need: the largest 0.5 s braking %.2f m/s^2 (at %.2f"
      .. " s, %.2f m/s, the need there %.2f), the largest need %.2f", aMax, tMax or -1, vMax or -1, needAt, need))
    T.ok(brkMax < 0.95, string.format("no full pedal: the largest brake input %.2f", brkMax))
    io.write(string.format("vown traffic: fix F1 lead at %d m/s^2 to %d: the hardest braking %.2f m/s^2 at %.2f s"
      .. " (%.2f m/s, need there %.2f), the largest need %.2f m/s^2, the least gap %.2f m, brake max %.2f\n", aL,
      vEnd, aMax, tMax or -1, vMax or -1, needAt, need, minGap, brkMax))
  end)
end

-- 0.4.8 fix F (F2, unit): an entry open for lead A (307); B (308, moving,
-- its speed known) becomes the lead inside its g* (not far). The entry
-- stayed keyed to A and B inherited its ramp (Codex: a 12 m/s lead 163 m
-- ahead changed comfortId, comfortIn.id still A). Now an entry whose id is
-- not the lead's, or whose track generation changed, ends before the
-- opening checks; they then open one for B only when B passes them (far).
T.test("vown traffic: fix F2, VEH.comfortFilter: an entry for lead A ends when B leads (or A's track is a new"
  .. " car); one opens for B only on its own checks", function()
  local game = newGame({noPass = true, segments = {{len = 6000}}, car = {speed = 30}})
  FT.install(game, {})
  startOwn(game)
  local VEH, st = vown(game).debugVeh(), vown(game).debugState()
  st.traffic.tracks[307] = st.traffic.tracks[307] or {gen = 1}
  st.traffic.tracks[308] = st.traffic.tracks[308] or {gen = 1}
  local function openA()
    st.comfortIn, st.comfortF, st.comfortV, st.comfortId, st.comfortT = nil, nil, nil, nil, st.t
    VEH.comfortFilter(20, 307, 45, false, true, true)
    T.ok(st.comfortIn and st.comfortIn.id == 307, "the entry opens for A")
  end
  openA()
  st.comfortV = 20
  VEH.comfortFilter(19, 308, 45, false, true, false)
  T.ok(st.comfortIn == nil, "B inside its g*: A's entry ends, none for B: " .. tostring(st.comfortIn
    and st.comfortIn.id))
  openA()
  st.comfortV = 20
  VEH.comfortFilter(19, 308, 45, false, true, true)
  T.ok(st.comfortIn and st.comfortIn.id == 308, "B from beyond its g*: a new entry for B")
  openA()
  st.comfortV = 20
  st.traffic.tracks[307].gen = 2
  VEH.comfortFilter(19, 307, 45, false, true, false)
  T.ok(st.comfortIn == nil, "A's track a new car (generation): the entry ends")
end)

-- 0.4.19 (log 0.4.18 t 660): a lead first seen standing (speed 0.01, not "moving") and then pulling
-- away (0 -> 14 m/s) from beyond its g*: comfortV was already set for the same id and generation, so
-- the entry never opened and the static stop was a wall (46 -> 29 m/s at 8-10 m/s^2). The moving state
-- is kept (st.comfortMoving): the same lead turning moving opens the entry.
T.test("vown traffic: VEH.comfortFilter opens the entry when the same lead goes from not moving to moving",
  function()
    local game = newGame({noPass = true, segments = {{len = 6000}}, car = {speed = 30}})
    FT.install(game, {})
    startOwn(game)
    local VEH, st = vown(game).debugVeh(), vown(game).debugState()
    st.traffic.tracks[307] = st.traffic.tracks[307] or {gen = 1}
    st.comfortIn, st.comfortF, st.comfortV, st.comfortId, st.comfortMoving, st.comfortT = nil, nil, nil, nil, nil, st.t
    -- standing: no entry, and comfortV set as leadStep does
    VEH.comfortFilter(0, 307, 45, false, false, true)
    st.comfortV = 0
    T.ok(st.comfortIn == nil, "a standing lead: no entry")
    T.eq(st.comfortMoving, false, "the not moving state is remembered")
    VEH.comfortFilter(0, 307, 45, false, false, true)
    T.ok(st.comfortIn == nil, "still standing: still none")
    -- it pulls away from beyond its g*: the entry opens (the same id and generation)
    st.comfortF = nil
    VEH.comfortFilter(14, 307, 45, false, true, true)
    T.ok(st.comfortIn and st.comfortIn.id == 307, "the same lead turning moving opens the entry")
    T.eq(st.comfortMoving, true, "the moving state is remembered")
    -- the entry ended while the lead goes on moving (the car at its speed): not re-opened
    st.comfortIn = nil
    VEH.comfortFilter(14, 307, 45, false, true, true)
    T.ok(st.comfortIn == nil, "a lead moving all along: no new entry once ended")
  end)

-- 0.4.8 fix F (F3, unit): the speculative profiles (VEH.wishProf, the
-- pass's; VEH.departProf, the departure's) leave the live comfort entry as
-- it was: rebuildProfile re-bases its ramp (ce.v, ce.t) on the speculative
-- speed and may end it (obsHard). wishProf builds without it (no "entry"
-- in its profile); departProf with it, restored after.
T.test("vown traffic: fix F3, wishProf and departProf leave the live comfort entry (and its ramp) as it was",
  function()
    local game = newGame({noPass = true, segments = {{len = 6000}}, car = {speed = 30}})
    FT.install(game, {})
    startOwn(game)
    for _ = 1, 3 do step(game) end
    local VEH, st = vown(game).debugVeh(), vown(game).debugState()
    local function live()
      local e = {a = 4, id = 307, band = {1, 0.8}, v = 30, t = st.t - 1}
      st.comfortIn, st.comfortV = e, 10
      return e
    end
    local e = live()
    local wl = VEH.wishLead
    VEH.wishLead = function(_, s) return s + 300, 10, 307, nil, 295 end
    local ok, prof = pcall(VEH.wishProf, st.path, 10, 40, {999}, nil)
    VEH.wishLead = wl
    T.ok(ok, "wishProf runs: " .. tostring(prof))
    local entry = false
    for _, l in ipairs(prof.lim) do entry = entry or l == "entry" end
    T.ok(not entry, "the speculative pass profile has no entry ramp")
    T.ok(st.comfortIn == e and e.v == 30 and e.t == st.t - 1, string.format("wishProf: the live entry kept: %s v %s",
      tostring(st.comfortIn == e), tostring(e.v)))
    e = live()
    local t1 = e.t
    VEH.departProf(10, 40)
    T.ok(st.comfortIn == e and e.v == 30 and e.t == t1, string.format("departProf: the live entry kept: %s v %s",
      tostring(st.comfortIn == e), tostring(e.v)))
  end)
