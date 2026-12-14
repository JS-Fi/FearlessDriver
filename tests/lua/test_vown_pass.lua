-- The overtake of a slower car ahead (docs/v0.4-traffic-plan.md 3.7, 5, 8
-- item 5, 10.5; 0.4.0 subtask 10.5 part B): fearless_main with the real
-- vehicle side on the fake car, lane counts on the fake map's edges and
-- scripted cars (tests/lua/fake_traffic.lua). A slower car ahead in the own
-- lane is passed as a bounded manoeuvre (fearless/pass: a synthetic probe for
-- the evader) once the oncoming lane is free and seen, the moving footprints
-- validate and a way back exists; it is given up before the divider and,
-- after it, either finished or ended behind the lead (the locked choice).
-- Any contact between the own body and another car's, checked every frame,
-- fails the test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local R = require("fake_rays")
local W = require("fake_world")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it; the
-- track 1.6 m plus the tyres): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local OWN_FRONT, OWN_REAR = 2.16, 2.44
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

local function corners(b)
  local fx, fy = cos(b.yaw), sin(b.yaw)
  local out = {}
  for _, k in ipairs({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}) do
    out[#out + 1] = {b.x + k[1] * b.hl * fx + k[2] * b.hw * fy, b.y + k[1] * b.hl * fy - k[2] * b.hw * fx}
  end
  return out
end

-- The side gap (m) between the own body and a car's (across the car's
-- heading, the own corners) while they overlap along it, or nil.
local function sideGap(own, b)
  local fx, fy = cos(b.yaw), sin(b.yaw)
  if abs((own.x - b.x) * fx + (own.y - b.y) * fy) > own.hl + b.hl then return nil end
  local lo, hi = huge, -huge
  for _, q in ipairs(corners(own)) do
    local l = (q[1] - b.x) * fy - (q[2] - b.y) * fx -- right-positive
    lo, hi = min(lo, l), max(hi, l)
  end
  return max(lo - b.hw, -hi - b.hw)
end

-- The own rear's distance ahead of a car's front (along the car's heading).
local function aheadGap(own, b)
  return (own.x - b.x) * cos(b.yaw) + (own.y - b.y) * sin(b.yaw) - own.hl - b.hl
end

-- Lane counts on every edge of the route (as test_vown_lane laneTrack).
local function laneTrack(g, lanes)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end

-- The route's node polyline (reversed: from the far end back).
local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function arcs(line)
  local S = {0}
  for i = 2, #line do
    S[i] = S[i - 1] + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2)
  end
  return S
end

local function guardEvents(game, action, from)
  local out = {}
  for _, e in ipairs(events(game, "veh_guard", from)) do
    if action == nil or e.rec.action == action then out[#out + 1] = e.rec end
  end
  return out
end

-- The "pass" records of one phase (nil: all), optionally of one why.
local function passes(game, from, phase, why)
  local out = {}
  for _, e in ipairs(events(game, "pass", from)) do
    if (phase == nil or e.rec.phase == phase) and (why == nil or e.rec.why == why) then out[#out + 1] = e.rec end
  end
  return out
end

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

-- A car in the own lane (north, x = +1.75) at s, speed m/s or function(t).
local function laneCar(id, line, s, speed)
  return {id = id, path = line, s0 = s, speed = speed, offset = 1.75, len = 4.5, wid = 1.9}
end

-- An oncoming car (south, its lane x = -1.75) starting s m before the far end.
local function oncomingCar(id, back, Lb, s, speed, gone)
  return {id = id, path = back, s0 = Lb - s, speed = speed, offset = 1.75, len = 4.5, wid = 1.9, gone = gone}
end

-- (q117) The scenes staged on the old following gap (a start from ~1 s behind, a respawn or a lead's change at a
-- moment set by it): driven with a style without followT, as before. By the start of their names. G1b's respawn
-- 152 m ahead met out there is a matter of luck on the old gap too (contacts with the cars 12 or 24 m nearer).
local OLD_GAP = {
  "vown pass R1: the age pad capped, every re-plan's end beyond the probe",
  "vown pass R1: the age pad below the cap, the plan grown beyond it -> t",
  "vown pass: a same-direction car appears in the return gap -> abort ret",
  "vown pass: ample time to meet reduces the return peak at 45 fps",
  "vown pass: ample time to meet reduces the return peak at 68 fps",
  "vown pass: the lead speeds up before the divider -> abort rebuild or v",
  "vown pass q106: a lead that speeds up a lot on a free road is passed, ",
  "vown pass N2b: back behind a lead sped up to 22 m/s, no oncoming car -",
  "vown pass q77: a respawn beyond the gap front does not interrupt the r",
  "vown pass q77: a persistent young return conflict aborts before the di",
  "vown pass PD: the four-car platoon, an oncoming car with room for the ",
  "vown pass: the decision latency, closing on the lead (measured, 0.4.6 ",
  "vown pass: the decision latency, following the lead (measured, 0.4.6 L",
  "vown pass: a between-reuse waits for the background verdict; a divider",
  "vown pass: the background probe refuses a between-reused way out -> gi",
  "vown pass: a between-reuse's verdict held past the divider -> given up",
  "vown pass: a between-reuse's verdict in time -> the pass crosses, not ",
  "vown pass 0.4.8 A1: an oncoming car respawned 110 m ahead (v 0, then 1",
  "vown pass 0.4.8 G1b: as G1 with the slot's front car ~30 / ~36 / ~43 m",
  "vown pass F6: an oncoming car 10 m ahead closing at 40 m/s, the lead 1"}
-- (q122) The way back behind a lead that speeds up, and the line spares that came before the stretch: scenes about
-- those mechanics run without it (style.stretchT nil); with it the pass goes on (the q122 tests).
-- (q124c) Scenes about the oncoming lane's pass on a road whose near side has the room: without the near-side pass.
local NO_NEAR = {"vown pass: the wide 1 + 1 road, an oncoming car that would meet the pass -> over"}
local noNear = false
local NO_STRETCH = {
  "vown pass: a clear oncoming lane allows the full curvature limit",
  "vown pass: a newly observed oncoming car cancels a clear-lane limit",
  "vown pass: a bad picture cancels a clear-lane limit between",
  "vown pass: the lead speeds up before the divider -> abort rebuild or v",
  "vown pass q93: a lead that speeds up a little on a free road is passed",
  "vown pass q106: a lead that speeds up a lot on a free road is passed",
  "vown pass Q68: lead drift before the divider aborts only when the exit",
  "vown pass N2b: back behind a lead sped up to 22 m/s"}
local oldGap, noStretch = false, false
local T = setmetatable({test = function(name, fn)
  return T.test(name, function()
    oldGap, noStretch = false, false
    for _, p in ipairs(OLD_GAP) do oldGap = oldGap or name:sub(1, #p) == p end
    noNear = false
    for _, p in ipairs(NO_NEAR) do noNear = noNear or name:sub(1, #p) == p end
    for _, p in ipairs(NO_STRETCH) do noStretch = noStretch or name:sub(1, #p) == p end
    fn()
  end)
end}, {__index = T})

-- One scenario. o = {segments, lanes (default "-+"), speed, x (the own car's start), fps, maxS, ownW
-- (the own body's width, getInitialWidth; the side gaps still use OWN_HW
-- unless ownHW, the half-width of the checked body),
-- world (fake_rays world of the car), setup = function(g) (the map after
-- the lanes), cars = function(game, line, back, Lback) -> fake_traffic
-- cars, onFrame = function(game, st, r), until = function(game, st, r)}.
-- Returns r: contact, the least side gap per car beside the own body, the
-- pass (its start and done: time, own y), the least gap ahead of the passed
-- car once back in the lane, veh_ms peak.
local function run(o)
  local car = {speed = o.speed or 0, world = o.world, x = o.x}
  local game = newGame({segments = o.segments, car = car, setup = function(g)
    laneTrack(g, o.lanes or "-+")
    if o.setup then o.setup(g) end
  end})
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  if o.ownW then game.venv.obj.getInitialWidth = function() return o.ownW end end
  -- veh_ms in wall time (fake_world's HighPerfTimer counts game time)
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  local F = FT.install(game, o.cars(game, line, back, S[#S]))
  local r = {game = game, F = F, ev0 = #game.events + 1, gap = {}, vehMs = 0, vMin = huge, maxX = -huge}
  if oldGap then game.venv.require("fearless/style").fearless.followT = nil end
  if noNear then game.venv.require("fearless/shoulder").plan = function() return {ok = false, why = "off"} end end
  if noStretch then game.venv.require("fearless/style").fearless.stretchT = nil end
  startOwn(game)
  -- the game's own style table (each game loads its modules afresh): o.style edits it before the drive
  -- (q106) o.short: the pass line without the long spare, for the mechanics of a planned end out of reach
  if o.short then vown(game).debugVeh().PASS_LONG_V = 1000 end
  if o.noGapNow then vown(game).debugVeh().PASS_GAPNOW_NOW = false end
  if o.style then o.style(vown(game).debugVeh().STYLE, game.venv.require("fearless/grip")) end
  r.t0 = game.t
  local t1 = game.t + (o.maxS or 60)
  while game.t < t1 do
    step(game)
    local own = ownBox(game)
    if o.ownHW then own.hw = o.ownHW end
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if st then
      r.vehMs = max(r.vehMs, st.vehMs or 0)
      local ps = st.pass
      if ps and not r.p0 then r.p0 = {t = game.t, x = game.car.x, y = game.car.y} end
      if ps and ps.done and not r.p1 then
        r.p1 = {t = game.t, y = game.car.y}
        local b = FT.boxes(F)[ps.plan.id]
        if b then r.retGap = aheadGap(own, b) end
      end
    end
    local boxes = FT.boxes(F)
    for _, c in ipairs(F.cars) do
      local b = not c.gone and boxes[c.id]
      local g = b and sideGap(own, b)
      if g then r.gap[c.id] = min(r.gap[c.id] or huge, g) end
    end
    r.maxX = max(r.maxX, -own.x)
    r.vMin = min(r.vMin, FC.speed(game.car))
    if o.onFrame then o.onFrame(game, st, r) end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended = true
      break
    end
    if o["until"] and o["until"](game, st, r) then break end
  end
  return r
end

-- The facts of a finished pass for the report line.
local function passLine(r, id)
  local s = passes(r.game, r.ev0, "start")[1]
  local d = passes(r.game, r.ev0, "done")[1]
  return string.format("start dPass %s tPass %s marginA %s, done gap %s t %s; driven %.1f m in %.2f s, side gap %.2f m, "
    .. "gap ahead at the return %.2f m, veh_ms %.3f", tostring(s and s.dPass), tostring(s and s.tPass),
    tostring(s and s.marginA), tostring(d and d.gap), tostring(d and d.t),
    r.p1 and r.p0 and r.p1.y - r.p0.y or -1, r.p1 and r.p0 and r.p1.t - r.p0.t or -1, r.gap[id] or -1,
    r.retGap or -1, r.vehMs)
end

-- 1. A straight, no oncoming car --------------------------------------------------------------------

-- A 1500 m straight with a lane each way, the own car at 20 m/s, a car at
-- VL m/s (default 15) in the own lane 80 m ahead: passed over the free
-- oncoming lane and back into the own lane ahead of it.
local function straight(fps, VL, style)
  local r = run({segments = {{len = 1500}}, speed = 20, fps = fps, maxS = 45, style = style,
    cars = function(_, line) return {laneCar(601, line, 80, VL or 15)} end,
    ["until"] = function(g, st, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  local label = (fps or 60) .. " fps" .. (VL and (", the lead at " .. VL .. " m/s") or "")
    .. (style and " (style edited)" or "")
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(#passes(r.game, r.ev0, "start") >= 1, label .. ": a pass started: " .. trail(r.game))
  T.ok(r.p1 ~= nil, label .. ": the pass done")
  T.eq(#passes(r.game, r.ev0, "abort"), 0, label .. ": no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.4, string.format("%s: the side gap %.2f m", label, r.gap[601] or -1))
  T.ok(r.retGap and r.retGap >= 2, string.format("%s: back ahead of the passed car: %.2f m", label, r.retGap or -1))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, label .. ": no guard braking")
  local own = ownBox(r.game)
  T.ok(own.x > 0.8, string.format("%s: back in the own lane: x %.2f", label, own.x))
  -- the window's ~300 m would cut the sight short of the need (0.4.2
  -- review): the sight asked GE for a window over the tracking's range
  local want, long = events(r.game, "win_want", r.ev0)[1], 0
  for _, e in ipairs(events(r.game, "path", r.ev0)) do if (e.rec.len or 0) > 600 then long = long + 1 end end
  T.ok(want and (want.rec.len or 0) >= 600, label .. ": a longer window wanted: " .. tostring(want and want.rec.len))
  T.ok(long > 0, label .. ": windows over 600 m sent: " .. long)
  io.write(string.format("vown pass: straight, %s: %s\n", label, passLine(r, 601)))
  return r
end

T.test("vown pass: a straight, a car at 15 m/s ahead, no oncoming car -> passed, back in the own lane ahead of it",
  function()
    local r = straight(nil)
    local decisions = events(r.game, "dec", r.ev0)
    local start
    for _, e in ipairs(decisions) do
      if e.rec.act == "start" then start = e.rec break end
    end
    T.ok(start, "commit logged to GE")
    T.eq(start.kind, "pass", "decision kind survives vehicle transport")
    T.eq(start.decision_kind, nil, "wire field is absent from the log")
    T.eq(start.tgt, 601, "lead id")
    local legacyStart = passes(r.game, r.ev0, "start")[1]
    T.ok(start.gen and start.x.dPass, "generation and commit features")
    T.eq(start.x.marginA, legacyStart.marginA, "finite validation margins only")
    T.eq(start.why, legacyStart.sight_by, "commit reason")
    local count = 0
    for _, e in ipairs(events(r.game, "dec_out", r.ev0)) do
      if e.rec.did == start.did then
        count = count + 1
        T.eq(e.rec.res, "done", "GE outcome")
        T.ok(e.rec.t_man > 0 and e.rec.t_wait > 0, "waiting and manoeuvre durations")
        T.eq(e.rec.gap, passes(r.game, r.ev0, "done")[1].gap, "measured gap")
      end
    end
    T.eq(count, 1, "one outcome at GE")
  end)

T.test("vown pass: the straight at 24 fps", function() straight(24) end)

-- 0.4.8 fix L (the customer's scintilla shadow run, 46-86 m/s, a car every 2-4 s): the sight scan keeps running
-- while the car drives with no lead, so a lead that appears right after another at 80 m/s finds a valid sight the
-- first frame the sight is wanted (before: the scan began with it, nil for its first frames: a "sight" hold).
T.test("vown pass: a lead appearing at 80 m/s after a stretch with none -> a valid sight the first frame it is "
  .. "wanted, no sight hold", function()
  local respawnT, first, vAt
  local r = run({segments = {{len = 5000}}, speed = 80, maxS = 6,
    cars = function(_, line)
      local c = laneCar(601, line, 0, 40)
      c.gone = true
      return {c}
    end,
    onFrame = function(game, st, rr)
      if not respawnT and game.t - rr.t0 >= 2 then
        respawnT = game.t
        FT.respawn(rr.F, 601, game.car.y + 150)
      elseif respawnT and not first and st then
        local ob = st.obstacle
        if st.sightDist ~= nil or (ob and (ob.src == "traffic" or ob.src == "pass")) then
          first, vAt = {sight = st.sightDist, src = ob and ob.src}, FC.speed(game.car)
        end
      end
    end,
    ["until"] = function(_, _, rr) return first ~= nil and rr.game.t > respawnT + 0.5 end})
  T.ok(first, "the sight wanted after the lead appeared")
  if first then
    io.write(string.format("vown pass: fix L: first wanted frame v %.1f sight %s src %s\n", vAt or -1,
      tostring(first.sight), tostring(first.src)))
    T.ok(vAt and vAt > 70, "at speed " .. tostring(vAt))
    T.ok(type(first.sight) == "number" and first.sight > 400, "a valid sight the first frame "
      .. tostring(first.sight))
  end
  local holds = 0
  for _, e in ipairs(passes(r.game, r.ev0, "skip", "sight")) do
    if e.sight == nil then holds = holds + 1 end
  end
  T.eq(holds, 0, "no sight hold with sight nil")
end)
T.test("vown pass: the straight at 68 fps", function() straight(68) end)

-- 1b. Close behind a slow lead (0.4.3) -------------------------------------------------------------

-- The bumper gap (m) from the own front to a car's rear ahead (along its heading).
local function behindGap(own, b)
  return (b.x - own.x) * cos(b.yaw) + (b.y - own.y) * sin(b.yaw) - own.hl - b.hl
end

-- A 2000 m straight, the own car at 20 m/s, a car at 12 m/s CLOSE_LEAD_D m
-- ahead, the oncoming lane free, at fps: the car closes to the comfort gap
-- (~14 m). (60 m. The plain case at 24 fps is phase-sensitive: its third
-- evader attempt is refused "speed" (the ready gap follows) or, a frame
-- later, accepted from ~34 m. The 0.4.3 5e one-observation delay (tr.fresh)
-- shifted every step by one traffic period and tipped 60 m to the
-- acceptance (53 m was used meanwhile); a plausible first observation is
-- trusted again (only a rejected velocity, tr.velBad, waits), so 60 m holds.)
local CLOSE_LEAD_D = 60
-- The pass-ready fallback's start (0.4.7 pass-047 1b): from 60 m the plain
-- case at 24 fps refused its line out only through the evader's box carried
-- with the path (its "rebuild" reject, the line 7.7 m short of sEnd at 6.13
-- s, then "speed"); on the road's own box it passes from the comfort gap at
-- 5.96 s as with passSideGap. From 35 m the car is at the comfort gap before
-- the line out is asked for: refused "speed" at 22 and 24 fps alike, the
-- ready gap from ~4.3 s.
local READY_LEAD_D = 35
-- The fearless style (passSideGap, 0.4.3 Q2): the probe occupies only the
-- lead's body, so the line out from the comfort gap is not too sharp and the
-- pass starts from there, no pass-ready gap wanted. plain (a style without
-- passSideGap: the lead's whole lane occupied): the line out is too sharp at
-- 12 m/s (the evader's "speed": the longer reaction of a low frame rate),
-- so it falls back to the pass-ready gap with the pedals released
-- (VEH.readyGap) and passes from there; without it the car trails the lead
-- at the comfort gap. plain also drops the style's grip prior (gripShare,
-- 0.4.3 M / 5b): at 20 m/s its lateral share 0.6 makes the line out from the
-- comfort gap drivable (the pass starts at 5.96 s at 24 fps from 60 m, as with
-- passSideGap), and the pass-ready fallback this case covers would not run.
local function noPassSideGap(STY)
  STY.fearless.passSideGap = nil
  STY.fearless.gripShare = nil
end
-- (0.4.8 N5) The pass-ready fallback's cases: the pass's racing share on asphalt (fearless/grip RACE_PAVED 0.7,
-- the evader's line out takes it) makes the line out from the comfort gap drivable as the prior did (both 24 fps
-- cases then pass from close behind, no ready gap wanted), so these drop it too to keep the fallback covered.
local function noPassSideGapNoRace(STY, GRIP)
  noPassSideGap(STY)
  GRIP.RACE_PAVED = nil
end
local function closeLead(fps, plain, direct, dist, style)
  local label = fps .. " fps" .. (plain and " (no passSideGap)" or "")
  local r = run({segments = {{len = 2000}}, speed = 20, fps = fps, maxS = 60,
    style = plain and (style or noPassSideGap) or nil,
    cars = function(_, line) return {laneCar(601, line, dist or CLOSE_LEAD_D, 12)} end,
    onFrame = function(game, st, rr)
      if not st or st.pass then return end
      local b = FT.boxes(rr.F)[601]
      local g = b and behindGap(ownBox(game), b)
      if not g then return end
      if not st.ready then
        if not rr.r0 then rr.gapMin = min(rr.gapMin or huge, g) end
        return
      end
      rr.r0 = rr.r0 or game.t
      rr.gapLo = min(rr.gapLo or huge, g)
      rr.gapMax = max(rr.gapMax or 0, g)
      -- the pedals (test_vown_traffic's flapping count: throttle or brake >
      -- 0.02); the drop back from the lead's speed on (the closing over)
      local vals = game.car.electrics.values
      local thr, brk = vals.throttle or 0, vals.brake or 0
      local a = thr > 0.02 and "t" or (brk > 0.02 and "b" or nil)
      if a then
        if rr.act and a ~= rr.act then rr.switches = (rr.switches or 0) + 1 end
        rr.act = a
      end
      rr.slowed = rr.slowed or FC.speed(game.car) <= 12
      if rr.slowed then rr.brk = max(rr.brk or 0, brk) end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  local ready = passes(r.game, r.ev0, "ready")[1]
  io.write(string.format("vown pass: close behind a slow lead, %s: ready at %.2f s g %s (from %s), gap %.1f, then "
    .. "%.1f .. %.1f m, %d switches, brake %.3f, start at %.2f s; %s\n", label, r.r0 and r.r0 - r.t0 or -1,
    tostring(ready and ready.g), tostring(ready and ready.gap0), r.gapMin or -1, r.gapLo or -1, r.gapMax or -1,
    r.switches or 0, r.brk or 0, r.p0 and r.p0.t - r.t0 or -1, passLine(r, 601)))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.p1 ~= nil, label .. ": the pass done")
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, label .. ": no guard braking")
  if not plain or direct then
    -- bolder (0.4.3 Q2): from the comfort gap, before Q2 12.4 s at 24 fps
    T.ok(r.p0 ~= nil and r.p0.t - r.t0 <= 10, string.format("%s: the pass started within 10 s: %.2f s", label,
      r.p0 and r.p0.t - r.t0 or -1))
    T.ok(r.gap[601] and r.gap[601] >= 0.35, string.format("%s: the side gap %.2f m", label, r.gap[601] or -1))
    return
  end
  T.ok(r.p0 ~= nil and r.p0.t - r.t0 <= 20, string.format("%s: the pass started within 20 s: %.2f s", label,
    r.p0 and r.p0.t - r.t0 or -1))
  T.ok(ready ~= nil, label .. ": a pass-ready gap wanted: " .. trail(r.game))
  T.ok((r.switches or 0) <= 1, string.format("%s: no throttle <-> brake flapping: %d switches", label, r.switches or 0))
  T.ok((r.brk or 0) <= 0.1, string.format("%s: the drop back a lift (no more than a light brake): %.3f", label,
    r.brk or 0))
end

T.test("vown pass: close behind a slow lead at 24 fps -> passes from the comfort gap (passSideGap)",
  function() closeLead(24) end)
T.test("vown pass: close behind a slow lead at 22 fps -> passes from the comfort gap", function() closeLead(22) end)
T.test("vown pass: no passSideGap, close behind a slow lead at 24 fps, its line out too sharp from there -> drops "
  .. "back (a lift), passes", function() closeLead(24, true, nil, READY_LEAD_D, noPassSideGapNoRace) end)
-- 0.4.5 PC 1: at 22 fps the 600 m sight scan's result used to be dropped the frame after it was done (reserve
-- SIGHT_MOVE 5 m), the pass held "sight" until the car had closed in to where its line out was too sharp, and it
-- passed from the pass-ready gap (started 15.86 s); with SIGHT_MOVE 15 the sight is known in time and it passes
-- from the comfort gap as with passSideGap (started 6.36 s). The 24 fps case above still covers the fallback (from
-- READY_LEAD_D since 0.4.7 pass-047 1b).
T.test("vown pass: no passSideGap, close behind a slow lead at 22 fps -> the sight in time, passes from the comfort "
  .. "gap", function() closeLead(22, true, true) end)

-- The same at 24 fps without passSideGap (the ready gap's mechanism, 0.4.3
-- Q2); once the pass-ready gap is wanted, fearless/pass plan
-- answers "horizon" (the pass wanted, not possible yet) for HZ_T s. The
-- ready gap holds over it (VEH.PASS_UNWANTED: only "gain" and "lead" drop
-- it), the unchanged skip is logged again after PASS_LOG_REPEAT s with the
-- count and its values, and the pass follows once plans come again.
T.test("vown pass: no passSideGap, a horizon skip while the pass-ready gap is wanted -> the gap held, the skip logged "
  .. "again", function()
  local HZ_T = 6.5
  local r = run({segments = {{len = 2500}}, speed = 20, fps = 24, maxS = 70, style = noPassSideGapNoRace,
    cars = function(_, line) return {laneCar(601, line, READY_LEAD_D, 12)} end,
    onFrame = function(game, st, rr)
      if not st then return end
      if not rr.wrapped then
        rr.wrapped = true
        local PS = vown(game).debugVeh().PS
        local plan0 = PS.plan
        PS.plan = function(...)
          if rr.hz0 and game.t < rr.hz0 + HZ_T then
            return nil, "horizon", {sub = "need", need = 650, bound = 600, cars = 1, vWish = 20, vL = 12, gap = 15,
              tPass = 5}
          end
          return plan0(...)
        end
      end
      if st.ready and not rr.hz0 then rr.hz0 = game.t end
      if rr.hz0 and game.t < rr.hz0 + HZ_T then
        rr.hzFrames = (rr.hzFrames or 0) + 1
        if not (st.ready and st.ready.id == 601) then rr.lost = rr.lost or game.t - rr.hz0 end
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.hz0 ~= nil, "a pass-ready gap wanted: " .. trail(r.game))
  T.ok((r.hzFrames or 0) > HZ_T * 20, "the horizon injected")
  T.eq(r.lost, nil, string.format("the ready gap held over the horizon skips (lost after %.2f s)", r.lost or -1))
  local hz = passes(r.game, r.ev0, "skip", "horizon")
  T.ok(#hz >= 2, "the unchanged horizon skip logged again: " .. #hz)
  local a, b = hz[1], hz[2]
  T.ok(a and a.sub == "need" and a.need == 650 and a.bound == 600 and a.cars == 1 and a.vWish == 20 and a.vL == 12
    and a.gap == 15 and a.tPass == 5, "its values logged")
  T.eq(a and a.n, nil, "the first one without a count")
  T.ok(b and (b.n or 0) >= 1, "the second with the count of the skips between: " .. tostring(b and b.n))
  T.ok(r.p0 ~= nil and r.p0.t > r.hz0 + HZ_T, "the pass after the horizon")
  T.ok(r.p1 ~= nil, "the pass done")
  T.ok(r.gap[601] and r.gap[601] >= 0.4, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  io.write(string.format("vown pass: horizon while ready: ready at %.2f s, %d horizon records (n %s), start at %.2f "
    .. "s; %s\n", r.hz0 - r.t0, #hz, tostring(b and b.n), r.p0 and r.p0.t - r.t0 or -1, passLine(r, 601)))
end)

-- 1c. The acceptance's re-plan (0.4.2 play test) ---------------------------------------------------

for _, delay in ipairs({0, 0.15, 0.45}) do
T.test("vown pass Q68: a window rebuild " .. delay .. " s into prep keeps the probed corridor and starts on time", function()
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 15,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      local obs = st and st.passObs
      local cur = st and st.ev.cur
      if rr.rebuilt or not (obs and cur) then return end
      rr.first = rr.first or game.t
      if game.t < rr.first + delay then return end
      rr.rebuilt, rr.window = game.t, st.win
      local P = game.venv.require("fearless/path")
      local WIN = game.venv.require("fearless/window")
      local back = P.pointAt(st.passPlan.path, obs.probe.sBack)
      local pts = {}
      for i, p in ipairs(st.win.srcPts) do
        pts[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw, lf = p.lf, lb = p.lb}
      end
      pts[1].y = pts[1].y - 8
      game.venv.fearless_vdrive.setPath(st.runId, st.seq + 1, pts, st.goalW, WIN.packLanes(pts))
      T.ok(st.win ~= rr.window, "the newer window was installed during prep")
      rr.shift = P.project(st.win, back.x, back.y, nil, back.z).s - obs.probe.sBack
    end,
    ["until"] = function(_, _, rr) return rr.p0 ~= nil end})
  T.ok(r.shift and abs(r.shift) > 2, "the rebuilt window has a different arc-length origin")
  T.ok(r.p0 and r.p0.t - r.rebuilt <= 2, "started within the original prep cycle: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "skip", "rebuild"), 0, "no rebuild refusal")
end)
end

-- The straight of 1; at the acceptance (VEH.passAccept) the fresh plan from
-- the car (a decision older than PASS_REPLAN_AGE) is made to end D m beyond
-- the probe's back. Within PASS_SHORT_TOL it is accepted (the end taken at
-- the back), beyond it refused "rebuild" (the play test refused 0.57 m).
local function holdPrepWindow(game, st)
  if not (st and st.passObs) then return end
  for i = #game.vehQueue, 1, -1 do
    if game.vehQueue[i]:find("setPath(", 1, true) then table.remove(game.vehQueue, i) end
  end
end

local function rebuildBy(D)
  local seen = {n = 0, d = {}}
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 25,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      holdPrepWindow(game, st)
      if rr.wrapped or not st then return end
      rr.wrapped = true
      -- (0.4.6 L: the injected re-plan runs in a decision with its own probe, not one taken on a moved probe)
      game.venv.require("fearless/evader").PROBE_SHIFT_MAX = 0
      local V = vown(game).debugVeh()
      V.PASS_SPARE, V.PASS_LONG_V = 0, 1000 -- (q93: the injected end is measured from the probe's back)
      local PS, accept0 = V.PS, V.passAccept
      local plan0, inAcc = PS.plan, false
      V.passAccept = function(...)
        inAcc = true
        local ok, a, b = pcall(accept0, ...)
        inAcc = false
        if not ok then error(a) end
        return a, b
      end
      PS.plan = function(...)
        local p, why, info = plan0(...)
        local s = vown(game).debugState()
        local pb = s.passObs and s.passObs.probe
        if inAcc and p and pb and s.passPlan and s.passPlan.path then
          -- D beyond the back on the probe's path, on the window the fresh plan is made on
          local P = game.venv.package.loaded["fearless/path"]
          local q = P.pointAt(s.passPlan.path, pb.sBack + D)
          local d = P.project(s.win, q.x, q.y, nil, q.z).s - p.sEnd
          p.sEnd, p.sRet, p.dPass = p.sEnd + d, p.sRet + d, p.dPass + d
          seen.n = seen.n + 1
        end
        return p, why, info
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  for _, e in ipairs(passes(r.game, r.ev0, "skip", "rebuild")) do
    if e.sEnd and e.sBack then seen.d[#seen.d + 1] = e.sEnd - e.sBack end
  end
  T.ok(seen.n >= 1, "the acceptance re-planned: " .. trail(r.game))
  return r, seen
end

-- (q131 review F1) A fresh plan of another mode (an oncoming plan, a lanes plan at a 2+1 stretch) is never the same
-- pass, rolled window or not: refused "rebuild".
T.test("vown pass: the acceptance's fresh plan of another mode -> refused rebuild", function()
  local seen = 0
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 12,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      holdPrepWindow(game, st)
      if rr.wrapped or not st then return end
      rr.wrapped = true
      local V = vown(game).debugVeh()
      local PS, accept0 = V.PS, V.passAccept
      local plan0, inAcc = PS.plan, false
      V.passAccept = function(...)
        inAcc = true
        local ok, a, b = pcall(accept0, ...)
        inAcc = false
        if not ok then error(a) end
        return a, b
      end
      PS.plan = function(...)
        local p, why, info = plan0(...)
        if inAcc and p then
          p.mode = "lanes"
          seen = seen + 1
        end
        return p, why, info
      end
    end})
  T.ok(seen >= 1, "the acceptance re-planned")
  T.ok(#passes(r.game, r.ev0, "skip", "rebuild") >= 1, "refused rebuild: " .. trail(r.game))
  T.eq(r.p0, nil, "no pass started on a plan of another mode")
end)

T.test("vown pass: the acceptance's fresh plan 1 m beyond the probe's back -> accepted", function()
  local r, seen = rebuildBy(1)
  T.ok(r.p0 ~= nil, "a pass started")
  T.eq(#seen.d, 0, "no rebuild refusal for the end")
  T.ok(r.p1 ~= nil, "the pass done")
  T.ok(r.gap[601] and r.gap[601] >= 0.4, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.ok(r.retGap and r.retGap >= 2, string.format("back ahead of the passed car: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: re-plan 1 m beyond the back: %d re-plans, %s\n", seen.n, passLine(r, 601)))
end)

T.test("vown pass: the acceptance's fresh plan 3 m beyond the probe's back -> refused rebuild", function()
  local r, seen = rebuildBy(3)
  T.eq(r.p0, nil, "no pass started")
  T.ok(#seen.d >= 1, "refused rebuild")
  for _, d in ipairs(seen.d) do T.near(d, 3, 0.05, "logged 3 m beyond") end
  io.write(string.format("vown pass: re-plan 3 m beyond the back: %d re-plans, %d refusals\n", seen.n, #seen.d))
end)

-- (0.4.8 fix K R1, 15:56) The probe pads are one decision's: a started pass clears passShort and passAge of its
-- lead, so a new pass of the same lead starts with no stale pad (before: kept per lead id for its life, a start
-- carried ~45 m of stale pad). (The acceptance re-plans with an end 15 m beyond the plan's: one rebuild refusal at
-- least, so both pads were set before the start.)
T.test("vown pass R1: a refused re-plan, then the start -> the probe pads cleared at the start", function()
  local X = 15
  local pads = nil
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 25,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      holdPrepWindow(game, st)
      if st and st.pass and not pads then
        pads = {short = st.passShort and st.passShort.id == st.pass.plan.id and st.passShort.d or nil,
          age = st.passAge and st.passAge.id == st.pass.plan.id and st.passAge.a or nil}
      end
      if rr.wrapped or not st then return end
      rr.wrapped = true
      game.venv.require("fearless/evader").PROBE_SHIFT_MAX = 0
      local V = vown(game).debugVeh()
      V.PASS_SPARE, V.PASS_LONG_V = 0, 1000 -- (q93: the injected end is measured from the probe's back)
      local PS, accept0 = V.PS, V.passAccept
      local plan0, inAcc = PS.plan, false
      V.passAccept = function(...)
        inAcc = true
        local ok, a, b = pcall(accept0, ...)
        inAcc = false
        if not ok then error(a) end
        if a == false and b == "rebuild" and not rr.p0 then rr.refused = (rr.refused or 0) + 1 end
        return a, b
      end
      PS.plan = function(...)
        local p, why, info = plan0(...)
        if inAcc and p and not rr.once then
          rr.once = true
          p.sEnd, p.sRet, p.dPass = p.sEnd + X, p.sRet + X, p.dPass + X
        end
        return p, why, info
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  local refused = r.refused or 0
  T.ok(r.p0 ~= nil, "a pass started: " .. trail(r.game))
  T.ok(refused >= 1, "a rebuild refusal before the start: " .. refused)
  T.ok(pads and pads.short == nil and pads.age == nil, string.format("no pad kept at the start: short %s age %s",
    tostring(pads and pads.short), tostring(pads and pads.age)))
  io.write(string.format("vown pass R1: fresh end %d m beyond: %d rebuild refusals, start at %.2f s, pads at the start "
    .. "%s / %s\n", X, refused, r.p0 and r.p0.t - r.t0 or -1, tostring(pads and pads.short),
    tostring(pads and pads.age)))
end)

-- (0.4.8 fix K R1, 15:56 rebuild churn) The age pad at PASS_PAD_MAX (here 5 m, standing in for the 30 m cap a long
-- decision at speed reaches) and every acceptance's re-plan ending 15 m beyond the plan's end (the passed car's
-- travel outrunning the prediction): the shortfall the capped age pad cannot cover goes to passShort, so at most two
-- rebuild refusals, then a start (before: the same refusal again and again, no start). Two, not one: the forced 5 m
-- cap leaves about 3 m of residual on the second decision (its ~0.86 s at 15 m/s needs ~15 m of age pad), just over
-- PASS_SHORT_TOL; the third decision starts.
T.test("vown pass R1: the age pad capped, every re-plan's end beyond the probe -> at most two rebuilds, then a start",
  function()
  local X = 15
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 25,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      holdPrepWindow(game, st)
      if rr.wrapped or not st then return end
      rr.wrapped = true
      game.venv.require("fearless/evader").PROBE_SHIFT_MAX = 0
      local V = vown(game).debugVeh()
      V.PASS_PAD_MAX = 5
      local PS, accept0 = V.PS, V.passAccept
      local plan0, inAcc = PS.plan, false
      V.passAccept = function(...)
        inAcc = true
        local ok, a, b = pcall(accept0, ...)
        inAcc = false
        if not ok then error(a) end
        if a == false and b == "rebuild" and not rr.p0 then rr.refused = (rr.refused or 0) + 1 end
        return a, b
      end
      PS.plan = function(...)
        local p, why, info = plan0(...)
        if inAcc and p then p.sEnd, p.sRet, p.dPass = p.sEnd + X, p.sRet + X, p.dPass + X end
        return p, why, info
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p0 ~= nil, "a pass started: " .. trail(r.game))
  T.ok((r.refused or 0) <= 2, "at most two rebuild refusals before the start: " .. tostring(r.refused))
  io.write(string.format("vown pass R1 chain: %d rebuild refusals, start at %.2f s\n", r.refused or 0,
    r.p0 and r.p0.t - r.t0 or -1))
end)

-- (0.4.19 68b) The lead at 14 m/s and its measured 1.45 s decision give a 25.4 m age pad. Keep the
-- added growth fixed across retries so the next probe's learned pad can cover it.
local function rebuildBelowCap(extra, fps, changedId)
  return run({segments = {{len = 1500}}, speed = 20, fps = fps, maxS = 25,
    cars = function(_, line) return {laneCar(601, line, 80, 14)} end,
    onFrame = function(game, st, rr)
      holdPrepWindow(game, st)
      if rr.wrapped or not st then return end
      rr.wrapped = true
      st.passAge = {id = 601, a = 1.45}
      game.venv.require("fearless/evader").PROBE_SHIFT_MAX = 0
      local V = vown(game).debugVeh()
      V.PASS_SPARE, V.PASS_LONG_V = 0, 1000 -- (q93: the injected end is measured from the probe's back)
      local PS, accept0 = V.PS, V.passAccept
      local plan0, inAcc = PS.plan, false
      V.passAccept = function(...)
        inAcc = true
        local ok, a, b = pcall(accept0, ...)
        inAcc = false
        if not ok then error(a) end
        if a == false and b == "rebuild" and not rr.p0 then
          rr.refused = (rr.refused or 0) + 1
          rr.shortSeen = max(rr.shortSeen or 0, st.passShortYoung and st.passShortYoung.byShape[rr.shape] or 0)
        end
        return a, b
      end
      PS.plan = function(...)
        local p, why, info = plan0(...)
        if inAcc and p then
          local pp = st.passPlan
          if not rr.inj then
            rr.pad0, rr.shape = pp.pad, V.passShape(pp)
            rr.inj = extra(st, p, pp)
          end
          p.sEnd, p.sRet, p.dPass = p.sEnd + rr.inj, p.sRet + rr.inj, p.dPass + rr.inj
          if changedId then p.ids = {changedId} end
        end
        return p, why, info
      end
    end,
    ["until"] = function(game, st, rr)
      if changedId then return rr.refused ~= nil and #passes(game, rr.ev0, "skip", "rebuild") > 0 end
      if rr.p0 then
        rr.youngCleared = st.passShortYoung == nil
        return true
      end
    end})
end

T.test("vown pass R1: the age pad below the cap, the plan grown beyond it -> the shortfall learned, then a start",
  function()
  local r = rebuildBelowCap(function(_, _, pp) return pp.pad + 6.3 end)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p0 ~= nil, "a pass started: " .. trail(r.game))
  T.ok((r.refused or 0) >= 1 and r.refused <= 2, "one or two rebuild refusals: " .. tostring(r.refused))
  T.ok(r.pad0 and r.pad0 > 20 and r.pad0 < 30, "the first probe's pad below the cap: " .. tostring(r.pad0))
  local e = passes(r.game, r.ev0, "skip", "rebuild")[1]
  T.ok(e and e.short, "the first refusal logs the learned short")
  T.near(e.short, e.sEnd - e.sBack + 2, 0.1, "short covers the end beyond the back plus the tolerance")
  T.ok(e.short >= 8.3 - 0.1 and e.short <= 25, "short covers the injected 6.3 m plus tolerance within the cap")
  T.near(r.shortSeen, e.short, 0.01, "the measured short was stored for the probe's shape")
  T.ok(r.youngCleared, "the start cleared the learned short")
end)

T.test("vown pass 68b: a 21 m overshoot below the age pad cap -> at most two rebuilds, then a start", function()
  local r = rebuildBelowCap(function(st, p) return st.passObs.probe.sBack + 21 - p.sEnd end, 30)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p0 ~= nil, "a pass started: " .. trail(r.game))
  T.ok((r.refused or 0) >= 1 and r.refused <= 2, "one or two rebuild refusals: " .. tostring(r.refused))
  local e = passes(r.game, r.ev0, "skip", "rebuild")[1]
  T.ok(e and e.short, "the first refusal logs the learned short")
  T.near(e.sEnd - e.sBack, 21, 0.05, "the fresh end overshot the probe by 21 m")
  T.near(e.age, 1.5, 0.3, "the decision took about 1.5 s")
  T.ok(r.shortSeen > 0 and r.shortSeen <= 25, "the learned short stayed within 25 m: " .. tostring(r.shortSeen))
end)

T.test("vown pass 68b: the passed ids change at acceptance -> no learned short", function()
  local r = rebuildBelowCap(function(_, _, pp) return pp.pad + 6.3 end, nil, 602)
  T.eq(r.refused, 1, "the changed shape was refused")
  local e = passes(r.game, r.ev0, "skip", "rebuild")[1]
  T.ok(e and e.sEnd - e.sBack > 2, "the changed shape still overshot the probe")
  T.eq(e.short, nil, "no short logged for the changed shape")
  local st = vown(r.game).debugState()
  T.eq(st.passShortYoung, nil, "no shape-specific short stored")
  T.eq(st.passShort, nil, "no capped short stored")
end)

-- (0.4.10 game test 4.12., 18 "rebuild" refusals) A new lead's first probe was padded by PASS_AGE0 0.5 s while
-- the decision took ~1.1 s (0.7-2.0 s): the fresh plan ended ~10 m beyond the probe's back and every new lead's
-- (and every abort's) first probe was refused "rebuild". Now the car's running decision age (st.passAgeEst)
-- carries across leads and pass ends (PASS_AGE0 0.5 s kept for the run's first decision). Two leads in turn (601,
-- then 602 further on): 601's first probe may still be rebuilt once, 602's first probe is taken, no rebuild
-- refusal. (The simulated decisions take 0.67-0.85 s; without the running age 602's first probe was refused
-- "rebuild", its end 117 m on the candidate's line beyond the probe's.)
T.test("vown pass AGE: a later lead's first probe -> no rebuild refusal, the running decision age kept", function()
  -- (q164d) 602 at 14 m/s (was 13): with the smoother following (q164c) the own car approaches the slower 602 at ~16 m/s
  -- and still braking when its first probe comes (main ~20 m/s), so the fresh plan ends 3.5 m beyond the probe's back
  -- (the age pad covers the lead's advance, not the own car's slowing during the decision): one benign "rebuild"
  -- refusal at age 0.72, taken at the next probe. At 14 m/s the first probe falls in the same state as on main
  -- (v 24.5 m/s, age 0.68 s, no refusal in both trees).
  local r = run({segments = {{len = 3000}}, speed = 22, maxS = 45,
    cars = function(_, line) return {laneCar(601, line, 80, 15), laneCar(602, line, 200, 14)} end,
    onFrame = function(game, st, rr)
      if not st then return end
      if not rr.wrapped then
        -- (each acceptance's decision age logged)
        rr.wrapped, rr.ages = true, {}
        local V = vown(game).debugVeh()
        local accept0 = V.passAccept
        V.passAccept = function(...)
          local s0 = vown(game).debugState()
          local plan = s0 and s0.passPlan
          if plan and plan.t then rr.ages[#rr.ages + 1] = string.format("%s:%.2f", tostring(plan.id), s0.t - plan.t) end
          return accept0(...)
        end
      end
      if st.pass and st.pass.done and not rr.estDone then rr.estDone = st.passAgeEst end
      if st.pass and not st.pass.done then
        rr.ids = rr.ids or {}
        rr.ids[st.pass.plan.id] = rr.ids[st.pass.plan.id] or game.t
      end
    end,
    ["until"] = function(g, _, rr) return rr.ids ~= nil and rr.ids[602] ~= nil and g.t > rr.ids[602] + 1 end})
  T.eq(r.hit, nil, "no contact")
  local rebuilds = passes(r.game, r.ev0, "skip", "rebuild")
  local starts = {}
  for _, e in ipairs(passes(r.game, r.ev0, "start")) do starts[#starts + 1] = tostring(e.id) end
  T.ok(r.ids and r.ids[601] and r.ids[602], "both leads passed: " .. table.concat(starts, " ") .. " " .. trail(r.game))
  local later = {}
  for _, e in ipairs(rebuilds) do if e.id == 602 then later[#later + 1] = e end end
  local first = #rebuilds - #later
  T.ok(first <= 1, "the first lead's probe rebuilt at most once: " .. first)
  local b = later[1]
  T.eq(#later, 0, "no rebuild refusal for the later lead: " .. (b and string.format("id %s age %s sEnd %s sBack %s pad %s",
    tostring(b.id), tostring(b.age), tostring(b.sEnd), tostring(b.sBack), tostring(b.pad)) or ""))
  T.ok(r.estDone ~= nil and r.estDone > 0.5, "the running decision age kept past the pass: " .. tostring(r.estDone))
  io.write(string.format("vown pass AGE: starts %s, rebuilds %d, decision ages %s, running age at the first done %s\n",
    table.concat(starts, " "), #rebuilds, table.concat(r.ages or {}, " "), tostring(r.estDone)))
end)

-- 2. An oncoming car appears during the pass -------------------------------------------------------

-- A 2000 m straight, the lead at 15 m/s 80 m ahead; an oncoming car at
-- 20 m/s comes in D m ahead of the own car once when(ps, game, rr) holds
-- for the committed pass (a car over the crest the sight did not reach).
local function appear(when, D)
  local Lb
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 60,
    cars = function(_, line, back, L)
      Lb = L
      return {laneCar(601, line, 80, 15), oncomingCar(602, back, L, 0, 20, true)}
    end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not rr.spawned and ps and when(ps, game, rr) then
        rr.spawned = {t = game.t, y = game.car.y, crossed = ps.crossed}
        FT.respawn(rr.F, 602, Lb - (game.car.y + D))
      end
      -- the meeting: where the own body and the passed car were then
      local bs = rr.spawned and not rr.met and FT.boxes(rr.F)
      if bs and bs[602] and bs[602].y < game.car.y then
        rr.met = {t = game.t, x = ownBox(game).x, y = game.car.y, leadY = bs[601] and bs[601].y}
      end
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 12 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.spawned ~= nil, "the oncoming car came in: " .. trail(r.game))
  return r
end

local function lockLine(r)
  local out = {}
  for _, l in ipairs(passes(r.game, r.ev0, "lock")) do
    out[#out + 1] = string.format("%s (a %s, b %s)", tostring(l.choice), tostring(l.marginA), tostring(l.marginB))
  end
  return table.concat(out, ", ")
end

T.test("vown pass: an oncoming car appears before the divider -> abort, following again", function()
  local r = appear(function(ps) return not ps.crossed end, 350)
  local ab = passes(r.game, r.ev0, "abort")
  T.ok(#ab >= 1 and ab[1].crossed == false, "aborted before the divider: " .. tostring(ab[1] and ab[1].why))
  T.eq(ab[1] and ab[1].why, "oncoming", "the oncoming car")
  T.ok(r.met and r.met.x > 0.8, string.format("in the own lane at the meeting: x %.2f", r.met and r.met.x or -9))
  -- (a later pass may start while it is still ahead: its footprint clears it, the line leaves beside it)
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[602] or -1))
  io.write(string.format("vown pass: appears before the divider: abort %s at t %s, gap to the oncoming %.2f m\n",
    tostring(ab[1] and ab[1].why), tostring(ab[1] and ab[1].t), r.gap[602] or -1))
end)

T.test("vown pass: a same-direction car appears in the return gap -> abort return_car", function()
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 15,
    cars = function(_, line, back, L)
      local ret = laneCar(603, line, 0, 0)
      ret.gone = true
      return {laneCar(601, line, 80, 15), oncomingCar(602, back, L, 0, 20, true), ret}
    end,
    onFrame = function(game, st, rr)
      if rr.spawned or not (st and st.pass and not st.pass.crossed) then return end
      local vv = vown(game).debugVeh()
      local P = game.venv.require("fearless/path")
      local pr = P.project(st.path, game.car.x, game.car.y)
      local _, s1 = vv.passInterval(st.path, pr.s, vv.passView(st.pass.plan, st.path))
      if not s1 then return end
      local q = P.pointAt(st.path, s1 - st.dims.front)
      FT.respawn(rr.F, 603, q.y)
      rr.spawned = true
    end,
    ["until"] = function(_, _, rr) return #passes(rr.game, rr.ev0, "abort") > 0 end})
  T.ok(r.spawned, "a car appeared in the return gap")
  local ab = passes(r.game, r.ev0, "abort")[1]
  T.ok(ab and ab.crossed == false, "aborted before the divider: " .. trail(r.game))
  T.eq(ab.car, 603, "the return car")
  T.eq(ab.why, "return_car", "the reservation's abort reason")
  T.eq(r.hit, nil, "no contact")
end)

T.test("vown pass: acceptance waits for a braking lead to steady", function()
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 15,
    cars = function(_, line, back, L) return {laneCar(601, line, 80, 15), oncomingCar(602, back, L, 900, 20)} end,
    onFrame = function(game, _, rr)
      if rr.hooked then return end
      rr.hooked = true
      local vv = vown(game).debugVeh()
      local accept = vv.passAccept
      vv.passAccept = function(c, cons, sol, pw, v)
        rr.firstAccept = rr.firstAccept or game.t
        if game.t >= rr.firstAccept + 0.5 then return accept(c, cons, sol, pw, v) end
        local lead = vown(game).debugState().traffic.tracks[601]
        local accel = lead.accel
        lead.accel = -5
        local ok, why = accept(c, cons, sol, pw, v)
        lead.accel = accel
        T.eq(ok, false, "the braking lead's pass was refused")
        T.eq(why, "lead_braking", "the acceptance reason")
        return ok, why
      end
    end,
    ["until"] = function(_, _, rr) return rr.p0 ~= nil end})
  T.ok(#passes(r.game, r.ev0, "skip", "lead_braking") > 0, "the braking lead was skipped")
  T.ok(r.p0 and r.p0.t >= r.firstAccept + 0.5, "started when the lead was steady: " .. trail(r.game))
end)

-- Re-review of 5e/5f #2: getObjects gone mid-pass returns no new observation, so passStep's check before the
-- divider did not run and the pass crossed on a stale picture; an invalid or stale picture ends it there
T.test("vown pass: getObjects gone before the divider -> abort picture, not crossed", function()
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 40,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not rr.cut and ps and not ps.crossed then
        rr.cut = {t = game.t}
        rr.mm = game.venv.mapmgr
        rr.orig = rr.mm.getObjects
        rr.mm.getObjects = nil
      end
      -- (back after 0.5 s: the abort's message reaches GE meanwhile)
      if rr.cut and rr.orig and game.t > rr.cut.t + 0.5 then rr.mm.getObjects, rr.orig = rr.orig, nil end
    end,
    ["until"] = function(g, _, rr) return rr.cut ~= nil and g.t > rr.cut.t + 2 end})
  if r.mm and r.orig then r.mm.getObjects = r.orig end
  T.eq(r.hit, nil, "no contact")
  T.ok(r.cut ~= nil, "a pass started: " .. trail(r.game))
  local ab = passes(r.game, r.ev0, "abort")
  T.eq(ab[1] and ab[1].why, "picture", "aborted: the picture")
  T.eq(ab[1] and ab[1].crossed, false, "before the divider")
  T.eq(#passes(r.game, r.ev0, "done"), 0, "not passed on a stale picture")
  io.write(string.format("vown pass: getObjects gone at t %.2f: abort %s at %s\n", r.cut and r.cut.t or -1,
    tostring(ab[1] and ab[1].why), tostring(ab[1] and ab[1].t)))
end)

-- Codex re-review 3 of 5e/5f: passPicture read the last observation's ps.crossed; a car already over the divider at
-- the commitment (the flag still false) had its pass aborted for the picture with the body over it. Before the
-- divider is read from the car's position now: across, the pass goes on (its crossing taken); before it, aborted
T.test("vown pass: an invalid picture between observations aborts only a pass physically before the divider "
  .. "(re-review 3)", function()
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P = game.venv.require("fearless/path")
  local keys = {"pass", "path", "dims", "rhd"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local picOk, passEnd = V.picOk, V.passEnd
  local ended = nil
  V.picOk = function() return false end
  V.passEnd = function(_, _, phase, why)
    ended = {phase = phase, why = why}
    return true
  end
  local ok, err = pcall(function()
    -- a straight along +y, the pass line over the divider (dev -0.5) from s 40 to 100
    local pts = {}
    for i = 0, 30 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
    local path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
    for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = (p.s >= 40 and p.s <= 100) and -0.5 or 1.75, 3.5, 1, 1 end
    st.path, st.dims, st.rhd = path, {front = 3.7, rear = 0.9, halfWidth = 0.925}, false
    local function pass() return {id = "pass:601", plan = {mode = "oncoming", path = path, sIn = 40, id = 601,
      ids = {601}}, t0 = st.t, crossed = false} end
    local k = {u = 20}
    -- the body over the divider (rear axle at s 60), the flag still false: goes on, crossed now
    st.pass, ended = pass(), nil
    V.passPicture({send = function() end}, k, {s = 60, lat = 0})
    T.eq(ended, nil, "over the divider: not aborted (" .. tostring(ended and ended.why) .. ")")
    T.eq(st.pass and st.pass.crossed, true, "its crossing taken")
    -- before it (rear axle at s 10): aborted for the picture
    st.pass, ended = pass(), nil
    V.passPicture({send = function() end}, k, {s = 10, lat = 0})
    T.eq(ended and ended.why, "picture", "before the divider: aborted, the picture")
  end)
  V.picOk, V.passEnd = picOk, passEnd
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

T.test("vown pass: an oncoming car appears just after the divider, the lead ahead -> back behind it", function()
  local r = appear(function(ps) return ps.crossed end, 300)
  local bk = passes(r.game, r.ev0, "back")
  T.ok(#bk >= 1, "the way back: " .. lockLine(r))
  T.ok(r.met and r.met.x > 0.8, string.format("in the own lane at the meeting: x %.2f", r.met and r.met.x or -9))
  T.ok(r.met and r.met.leadY and r.met.y < r.met.leadY, "behind the lead at the meeting")
  io.write(string.format("vown pass: appears after the divider: %s; back gap %s m at t %s\n", lockLine(r),
    tostring(bk[1] and bk[1].gap), tostring(bk[1] and bk[1].t)))
end)

-- Trigger a return behind the lead with an oncoming car or by having the lead speed up.
local function passReturn(fps, o)
  local Lb, spawnT, leadAccT
  local close = o.distance == 90
  local function leadSpeed(t)
    if not leadAccT then return 15 end
    return min(26, 15 + 5 * max(0, t - leadAccT))
  end
  local function oncomingSpeed(t)
    if not close then return 20 end
    return t < (spawnT or t) + 0.5 and 0 or 15
  end
  local r = run({segments = {{len = 3000}}, speed = close and 29.5 or 20, fps = fps, maxS = 28, short = true,
    setup = o.wide and function(g)
      for _, n in pairs(g.mapNodes) do n.radius = 3.8 end
    end,
    cars = function(_, line, back, L)
      Lb = L
      local lead = laneCar(601, line, close and 60 or 80, o.distance and (close and 19.8 or 15) or leadSpeed)
      local oncoming = oncomingCar(602, back, L, 0, oncomingSpeed, true)
      if o.wide then lead.offset, oncoming.offset = 1.9, 1.9 end
      return {lead, oncoming}
    end,
    onFrame = function(g, st, rr)
      if not st then return end
      local veh = vown(g).debugVeh()
      if o.immediate and not rr.immediate then
        local jumpCheck = veh.jumpCheck
        veh.jumpCheck = function(old, new, c, why, kind, target, dist, urgent)
          return jumpCheck(old, new, c, why, kind, target, dist, urgent or kind == "pass_back")
        end
        rr.immediate = true
      end
      local boxes = FT.boxes(rr.F)
      if st.pass and st.pass.crossed then
        if not o.distance then
          leadAccT = leadAccT or g.t
        elseif not spawnT and (not close or boxes[601].y - g.car.y <= 25) then
          spawnT = g.t
          FT.respawn(rr.F, 602, Lb - (g.car.y + o.distance))
        end
      end
      local row = st.maneuver and st.maneuver.row
      if row and row.kind == "pass_back" and not rr.backT then
        rr.backT = g.t
        rr.limit = st.aimBlend and st.aimBlend.curvatureLimit
      end
      if o.interrupt and rr.backT and not rr.interrupted then o.interrupt(g, st, rr, veh, Lb) end
      local own, oncoming = ownBox(g), boxes[602]
      if rr.backT and not rr.metT then
        local inLane = true
        for _, corner in ipairs(corners(own)) do inLane = inLane and corner[1] > 0 end
        rr.inLaneT = inLane and (rr.inLaneT or g.t) or nil
        if oncoming and oncoming.y - own.y <= own.hl + oncoming.hl then rr.metT = g.t end
      end
    end,
    ["until"] = function(g, _, rr)
      return rr.interrupted or (rr.backT and (not o.distance or rr.metT) and g.t > max(rr.metT or 0, rr.backT + 6.5))
    end})
  for _, e in ipairs(events(r.game, "maneuver", r.ev0)) do
    local row = e.rec
    if row.kind == "pass_out" and not r.out then r.out = row end
    if row.kind == "pass_back" and not r.back then
      r.back, r.returnPeak = row, row.lat_peak
    elseif r.back and row.kind == "line_other" and abs(row.t0 - r.back.t0 - r.back.dur) < 1e-6 then
      -- A refresh can replace the anchored return path before lateral movement begins.
      r.returnPeak = max(r.returnPeak, row.lat_peak)
    end
  end
  return r
end

local function checkReturn(r, label)
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.out and r.back, label .. ": both maneuvers logged")
  T.ok(r.inLaneT and r.metT and r.inLaneT < r.metT, label .. ": whole body in the own lane before the meeting")
  io.write(string.format("vown pass Q51C %s: out lat_peak %.5f aim_jump %.5f; back lat_peak %.5f aim_jump %.5f "
    .. "steer_rate_peak %.5f ttc0 %.3f blend_t %.3f, return peak %.5f, in lane %.3f s before the meeting\n",
    label, r.out.lat_peak, r.out.aim_jump, r.back.lat_peak, r.back.aim_jump, r.back.steer_rate_peak,
    r.back.ttc0 or -1, r.back.blend_t, r.returnPeak, r.metT - r.inLaneT))
end

for _, fps in ipairs({45, 60, 68}) do
  T.test("vown pass: ample time to meet reduces the return peak at " .. fps .. " fps", function()
    local immediate = passReturn(fps, {distance = 300, wide = true, immediate = true})
    local limited = passReturn(fps, {distance = 300, wide = true})
    checkReturn(immediate, fps .. " fps immediate")
    checkReturn(limited, fps .. " fps limited")
    T.eq(immediate.back.blend_t, 0, "immediate return has no limit")
    T.eq(limited.limit, "pass_back", "the switch limits curvature")
    T.eq(limited.back.target, 602, "return time is to the oncoming car")
    T.ok(limited.back.ttc0 >= 3, "ample time at the switch")
    T.near(limited.back.blend_t, 3, 1e-9, "the return uses the lane-entry duration")
    T.ok(limited.returnPeak < immediate.returnPeak, "lower lateral peak over the return")
    T.near(limited.out.lat_peak, immediate.out.lat_peak, 1e-9, "the outbound peak is unaffected")
  end)
end

T.test("vown pass: a clear oncoming lane allows the full curvature limit on the way back", function()
  local immediate = passReturn(60, {wide = true, immediate = true})
  local limited = passReturn(60, {wide = true})
  for _, r in ipairs({immediate, limited}) do
    T.eq(r.hit, nil, "no contact")
    T.ok(r.back and r.out, "both maneuvers logged")
    T.eq(r.back.ttc0, nil, "no meeting time in the log")
    T.eq(r.back.dist0, nil, "no meeting distance in the log")
    io.write(string.format("vown pass Q51C 60 fps clear lane: out lat_peak %.5f aim_jump %.5f; "
      .. "back lat_peak %.5f aim_jump %.5f, blend_t %.3f, return peak %.5f\n",
      r.out.lat_peak, r.out.aim_jump, r.back.lat_peak, r.back.aim_jump, r.back.blend_t, r.returnPeak))
  end
  T.eq(immediate.back.blend_t, 0, "immediate return has no limit")
  T.eq(limited.limit, "pass_back", "the limit survives the first frame with no oncoming track")
  T.near(limited.back.blend_t, 3, 1e-9, "a clear lane gets the maximum duration")
  T.ok(limited.returnPeak < immediate.returnPeak, "lower lateral peak over the return")
end)

T.test("vown pass: a newly observed oncoming car cancels a clear-lane limit that frame", function()
  local r = passReturn(60, {wide = true, interrupt = function(g, st, rr, veh, Lb)
    if not rr.spawned and g.t - rr.backT >= 0.05 then
      T.eq(st.aimBlend and st.aimBlend.curvatureLimit, "pass_back", "return still limited before the new car")
      T.eq(st.traffic.tracks[602], nil, "no meeting track yet")
      FT.respawn(rr.F, 602, Lb - (g.car.y + 110))
      rr.spawned = g.t
    elseif rr.spawned then
      if not st.traffic.tracks[602] then
        T.eq(st.aimBlend and st.aimBlend.curvatureLimit, "pass_back", "limit holds until the car is observed")
        return
      end
      local _, ttc, id = veh.passBackMeeting(FC.speed(g.car))
      T.eq(id, 602, "the new track supplies the meeting")
      T.ok(ttc and ttc < veh.LANE_ENTRY_TTC - veh.BLEND_RESERVE, "new meeting is too close")
      T.ok(not veh.aimBlendBlocked() and not st.vehBrake, "general blockers have not cut the limit")
      T.eq(st.aimBlend, nil, "curvature limit cleared on the first observation")
      io.write(string.format("vown pass Q51C 60 fps new oncoming: ttc %.3f at %.3f s into the return\n",
        ttc, g.t - rr.backT))
      rr.interrupted = true
    end
  end})
  T.ok(r.interrupted, "reached the first observation of the oncoming car")
end)

T.test("vown pass: a bad picture cancels a clear-lane limit between observations", function()
  local r = passReturn(60, {wide = true, interrupt = function(g, st, rr, veh)
    if not rr.change then
      T.eq(rr.limit, "pass_back", "the return starts with a good picture")
      rr.change = st.traffic.okT
      st.traffic.readBad = true
    else
      T.eq(st.traffic.okT, rr.change, "no new observation yet")
      T.ok(not veh.picOk(), "the picture is bad")
      T.eq(st.aimBlend, nil, "curvature limit cleared before steering")
      rr.interrupted = true
    end
  end})
  T.ok(r.interrupted, "reached the frame after the picture went bad")
end)

T.test("vown pass: a back-now return stays immediate even with an ample closing-time estimate", function()
  for _, distance in ipairs({90, 260}) do
    local r = passReturn(60, {distance = distance})
    checkReturn(r, "60 fps back now, " .. distance .. " m")
    T.eq(r.back.ttc0 >= 3, distance == 260, "the scenarios straddle the TTC threshold")
    T.eq(r.limit, nil, "back now has no curvature limit")
    T.eq(r.back.blend_t, 0, "back now logs immediate steering")
    if distance == 90 then
      local back = passes(r.game, r.ev0, "back")[1]
      T.ok(back and back.trigger == "oncoming" and back.ttc and back.ttc < 3 and back.oncGap,
        "the urgent oncoming meeting sent the pass back")
    end
  end
end)

for _, signal in ipairs({"oncoming TTC", "lead gap"}) do
  T.test("vown pass: " .. signal .. " cancels the curvature limit on the next frame", function()
    local r = passReturn(60, {distance = 300, wide = true, interrupt = function(g, st, rr, veh)
      if not rr.change then
        T.eq(rr.limit, "pass_back", "the limit is active at the switch")
        rr.change = {frame = g.frame, observation = st.traffic.okT}
        if signal == "oncoming TTC" then
          st.traffic.tracks[602].ds = 60 -- About 1.6 s at the current closing speed.
        else
          T.ok(st.lead, "the lead is tracked on the return line").gap = 2
        end
      else
        T.eq(g.frame, rr.change.frame + 1, "checked on the first frame after the change")
        T.eq(st.traffic.okT, rr.change.observation, "the check runs between traffic observations")
        T.ok(not veh.aimBlendBlocked(), "no general blocker accounts for the cutoff")
        T.eq(st.aimBlend, nil, "curvature limit cleared before steering")
        rr.interrupted = true
      end
    end})
    T.ok(r.interrupted, "the return reached the cutoff check")
  end)
end

T.test("vown pass: an oncoming car appears with the own car alongside the lead -> finished", function()
  local r = appear(function(ps, game, rr)
    local b = FT.boxes(rr.F)[601]
    return ps.crossed and b and game.car.y > b.y
  end, 400)
  T.ok(#passes(r.game, r.ev0, "done") >= 1, "finished: " .. lockLine(r))
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no way back")
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.5, string.format("the oncoming car met clear: %.2f m", r.gap[602] or -1))
  io.write(string.format("vown pass: appears alongside: %s; gap to the oncoming %.2f m\n", lockLine(r),
    r.gap[602] or -1))
end)

-- 3. No pass where it cannot be seen or does not fit ------------------------------------------------

-- An oncoming car 450 m ahead at 20 m/s, a car at 15 m/s 80 m ahead: the
-- pass would still be on its lane when it comes -> skip "oncoming", the car
-- follows; once it has gone by the lead is passed.
T.test("vown pass: an oncoming car far but in conflict -> skip oncoming, following, passed after it", function()
  local metT
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 45,
    cars = function(_, line, back, Lb) return {laneCar(601, line, 80, 15), oncomingCar(602, back, Lb, 450, 20)} end,
    onFrame = function(game, _, rr)
      local b = FT.boxes(rr.F)[602]
      if not metT and b and b.y < game.car.y then metT = game.t end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(#passes(r.game, r.ev0, "skip", "oncoming") >= 1, "skipped for the oncoming car: " .. trail(r.game))
  T.ok(metT ~= nil, "the oncoming car went by")
  T.ok(r.p0 == nil or (metT and r.p0.t > metT - 2), string.format("no pass until it is near: start %.2f, met %.2f",
    r.p0 and r.p0.t or -1, metT or -1))
  T.ok(r.p1 ~= nil, "passed after it")
  io.write(string.format("vown pass: far oncoming: met at %.2f s, the pass started %.2f s, %s\n", metT or -1,
    r.p0 and r.p0.t or -1, passLine(r, 601)))
end)

-- (0.4.8 Codex fix 4) The least applicable sight margin over frames ({sight, need, t, y}): per frame the larger of
-- sight - need and, with the bold start's need bNeed, sight - bNeed, each with reserve SIGHT_MOVE's 10 m tolerance
-- (>= 0: fine). -> {m, sight, need, t, y} of the least frame, or nil without frames.
local function leastSightMargin(frames, bNeed)
  local least
  for _, f in ipairs(frames or {}) do
    local m = f.sight - f.need + 10
    if bNeed then m = max(m, f.sight - bNeed + 10) end
    if not least or m < least.m then least = {m = m, sight = f.sight, need = f.need, t = f.t, y = f.y} end
  end
  return least
end

-- The sight now and the need the logic would ask of it now: the logic's own
-- functions (fearless/reserve sightStep with the car's ray as fearless_vown
-- VEH.ray, sightNeed with opts.commit as passAccept and passStep) on the
-- window from the car on; the scan's state in S. The logic scans only until
-- the divider (a committed pass), this one at every frame. nil, nil
-- without a result or without an oncoming stretch ahead.
local function sightNow(game, st, S)
  local env = game.venv
  local loaded = env.package.loaded
  local RS, P = loaded["fearless/reserve"], loaded["fearless/path"]
  if not (st and st.win and st.dims and RS and P and env.obj and env.vec3) then return nil, nil end
  local style = st.traffic and st.traffic.style or {}
  local function ray(ax, ay, az, bx, by, bz)
    local dx, dy, dz = bx - ax, by - ay, bz - az
    local len = sqrt(dx * dx + dy * dy + dz * dz)
    if len < 1e-6 then return false end
    local hit = env.obj:castRayStatic(env.vec3(ax, ay, az), env.vec3(dx / len, dy / len, dz / len), len)
    return type(hit) == "number" and hit < len - 0.05
  end
  local s = P.project(st.win, game.car.x, game.car.y).s
  local sight = RS.sightStep(S, st.win, {s = s, front = st.dims.front}, style.trackRange or 400, ray, style, game.t,
    {rhd = st.rhd == true})
  local ego = {s = s, v = FC.speed(game.car), dims = st.dims}
  -- under way bounded as the acceptance's interval (vown passInterval: the
  -- return's end + rear + 10; 0.4.3 Q2: on the long window an open stretch
  -- ran to the window's end, beyond the profile's reach: an infinite need)
  local to = nil
  local pp = st.pass and st.pass.plan
  if pp and pp.path and pp.sRet then
    local q = P.pointAt(pp.path, pp.sRet)
    to = P.project(st.win, q.x, q.y).s + st.dims.rear + 10
  end
  local s0, _, iv = RS.interval(st.win, {halfWidth = st.dims.halfWidth}, {rhd = st.rhd == true, from = s, to = to})
  if not (sight and s0) then return nil, nil end
  return sight, RS.sightNeed(iv, ego, st.prof, style, {commit = true})
end

-- 100 m straight, a right bend R 300 m (60 deg) with a wall 8 m inside the
-- route along it, then a long straight; the lead at 15 m/s 80 m ahead. Round
-- the bend the oncoming lane is not seen -> no pass there ("sight"); passed
-- once enough of it is in sight, back in the lane ahead of the lead.
-- The safety measure: the body never in the oncoming half while the sight
-- is short of the need (the logic's own need, sightNow). The start may be a
-- bold one (0.4.5 PC 3: no oncoming car tracked, the sight past the floor
-- needSpawn - boldSightSlack, the hard minimum and the divider's crossing;
-- 0.4.7 pass-047 1b: with the evader's box on the road it starts at 136 m of
-- the need 307, floor 106, hardMin 107, 69 m before the bend's end - the
-- 0.4.6 code held it only through the evader's "rebuild" reject, its line
-- 6 m short of sEnd round the wrong box); the body reaches the oncoming
-- half 22 m before the bend's end with the sight past the need. Where the pass
-- starts is not asserted: HEAD's along > 0 (in the oncoming half only past
-- the bend's end) held only because of a trailing line capped short of
-- convergence (0.4.1); the polished line goes out just before the bend's end
-- with the sight (~600 m) above the need (~540 m), checked at every
-- observation until the divider (fearless_vown passStep).
T.test("vown pass: a blind bend (a wall on its inside) -> no pass there, passed on the straight after it", function()
  local L0, RB, DEG = 100, 300, 60
  local world = R.newWorld()
  local step = math.deg(4 / (RB - 8))
  for deg = 180 - DEG - 5, 185, step do
    local x, y = RB + (RB - 8) * cos(math.rad(deg)), L0 + (RB - 8) * sin(math.rad(deg))
    R.addBox(world, {min = {x = x - 2, y = y - 2, z = -1}, max = {x = x + 2, y = y + 2, z = 4}})
  end
  -- the bend's end and the heading there
  local h = math.rad(90 - DEG)
  local ex, ey = RB + RB * cos(math.rad(180 - DEG)), L0 + RB * sin(math.rad(180 - DEG))
  local function along(x, y) return (x - ex) * cos(h) + (y - ey) * sin(h) end
  -- the body centre 0.5 m left of the route's centre (the oncoming half; the
  -- car starts on the centre): outside the bend, or left of a straight
  local function oncomingHalf(x, y)
    if along(x, y) < 0 and y > L0 then return sqrt((x - RB) ^ 2 + (y - L0) ^ 2) > RB + 0.5 end
    if along(x, y) < 0 then return x < -0.5 end
    return -(x - ex) * sin(h) + (y - ey) * cos(h) > 0.5
  end
  local r = run({segments = {{len = L0}, {r = RB, deg = DEG, right = true}, {len = 1500}}, speed = 20, maxS = 70,
    world = world, cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      local o = ownBox(game)
      local inHalf = oncomingHalf(o.x, o.y)
      if not rr.entry and inHalf then rr.entry = {t = game.t, along = along(o.x, o.y)} end
      rr.sightS = rr.sightS or {}
      local sight, need = sightNow(game, st, rr.sightS)
      if inHalf and sight and need then
        local m = sight - need
        if not rr.worst or m < rr.worst.m then rr.worst = {m = m, sight = sight, need = need, t = game.t} end
        rr.frames = rr.frames or {}
        rr.frames[#rr.frames + 1] = {sight = sight, need = need, t = game.t}
      end
      -- the blind stretch: the sight short of the need with the car still in its lane
      if not inHalf and sight and need and sight < need and along(o.x, o.y) < 0 then rr.blind = (rr.blind or 0) + 1 end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  -- the blind part of the bend: seen short, the pass waited ("sight")
  T.ok((r.blind or 0) > 0, "the sight short of the need somewhere in the bend")
  local s0 = passes(r.game, r.ev0, "start")[1]
  local bold = s0 and s0.sight_by == "bold"
  -- (0.4.8 N1: the bold sight's hard minimum is the view time at the current speed and its floor 0.1 x needSpawn,
  -- the customer's clean passes; a bold start may come before any "sight" skip, judged below by its bold need)
  local nSkip = #passes(r.game, r.ev0, "skip", "sight")
  io.write(string.format("vown pass: blind bend: %d sight skips, start by %s sight %s floor %s hardMin %s boldDiv %s "
    .. "need %s\n", nSkip, tostring(s0 and s0.sight_by), tostring(s0 and s0.sight), tostring(s0 and s0.floor),
    tostring(s0 and s0.hardMin), tostring(s0 and s0.boldDiv), tostring(s0 and s0.need)))
  T.ok(nSkip >= 1 or bold, "skipped for the sight or started bold: " .. trail(r.game))
  if bold then
    T.ok(s0.bold == true and s0.sight >= s0.floor and s0.sight >= s0.hardMin and s0.sight > s0.boldDiv,
      string.format("started on the bold sight %s m: floor %s, hardMin %s, boldDiv %s (need %s, needSpawn %s)",
        tostring(s0.sight), tostring(s0.floor), tostring(s0.hardMin), tostring(s0.boldDiv), tostring(s0.need),
        tostring(s0.needSpawn)))
  else
    T.ok(s0 and s0.sight and s0.need and s0.sight >= s0.need - 10, string.format("started with the sight %s m "
      .. "for the need %s m (%s)", tostring(s0 and s0.sight), tostring(s0 and s0.need), tostring(s0 and s0.sight_by)))
  end
  -- (0.4.7 pass-047 2: the need's parts logged, reserve needLog: need = s1 + vAssume (tOut - tC) + passMargin)
  local np = s0 and s0.np
  T.ok(np and np.tC <= np.tIn and np.tIn <= np.tOut and np.vMin <= np.vE + 1e-9
    and abs(s0.need - (np.s1 + 25 * (np.tOut - np.tC) + 30)) < 0.5, string.format("the need's parts: tIn %s tOut %s "
    .. "tC %s s1 %s vE %s vMin %s", tostring(np and np.tIn), tostring(np and np.tOut), tostring(np and np.tC),
    tostring(np and np.s1), tostring(np and np.vE), tostring(np and np.vMin)))
  T.ok(r.entry ~= nil, "in the oncoming half")
  -- reserve SIGHT_MOVE's tolerance (a result stays valid that far, passSightOk). (0.4.8 fix I: at fearless
  -- boldSightSlack 160 the bold start comes round the bend, its body in the oncoming half on a sight short of the
  -- classic need by design: the customer's bold passing trusts the unseen stretch down to needSpawn - 160; there the
  -- measure is the start's bold need, max(floor, hardMin, boldDiv), less the same tolerance)
  local bNeed = bold and math.max(s0.floor, s0.hardMin, s0.boldDiv) or nil
  -- (0.4.8 Codex fix 4) the applicable margin per frame (the classic or the bold one, each with its tolerance), the
  -- least over the frames: not the bold threshold on the least classic-margin frame alone
  local lm = leastSightMargin(r.frames, bNeed)
  T.ok(r.worst and lm and lm.m >= 0, string.format("in the oncoming half only with the sight %.0f m >= the need "
    .. "%.0f m or the bold start's need %s, less 10 m (the least margin %.1f m at t %.2f)", lm and lm.sight or -1,
    lm and lm.need or -1, tostring(bNeed), lm and lm.m or -999, lm and lm.t or -1))
  T.ok(r.p1 ~= nil, "passed")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(r.retGap and r.retGap >= 2.5, string.format("back ahead of the lead: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: blind bend: started %.1f m from the bend's end, in the oncoming half %.1f m "
    .. "after it, the least sight - need there %.0f m, %d blind frames, %s\n", r.p0 and along(r.p0.x, r.p0.y) or -999,
    r.entry and r.entry.along or -999, r.worst and r.worst.m or -999, r.blind or 0, passLine(r, 601)))
end)

-- A 2000 m straight with a hump z = 6 (1 - u^2), u = (y - 250) / 150 (the
-- crest at y 250, the hump from y 100); the lead at 15 m/s 80 m ahead.
-- Before the crest the oncoming lane beyond it is not seen in full ->
-- the pass waits for the sight ("sight"); passed, back in the lane ahead of
-- the lead. The safety measure as the blind bend's: the body in the
-- oncoming half before the crest only with the sight (sightNow) past the
-- need, or past the bold start's need (max(floor, hardMin, boldDiv)), less
-- reserve SIGHT_MOVE's 10 m tolerance. (0.4.8 fix I / fix M: "only after
-- the crest" held only on the evader's false chord rejects on the hump,
-- fix M; without them the start is the customer's bold one, fix I: from y
-- ~30, on the flat before the hump, the sight 245 m - the geometric one
-- over the hump, eye 1.2 m and target 1.3 m, is 246 m - against the bold
-- need 138 m (floor), the classic need 410 m; out in the oncoming half at
-- y ~133, where the sight over the crest is ~137 m.)
T.test("vown pass: a hill crest -> no pass before it, passed after it", function()
  local CREST = 250
  local function ground(_, y)
    local u = (y - CREST) / 150
    return abs(u) < 1 and 6 * (1 - u * u) or 0
  end
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 60, world = R.newWorld({ground = ground}),
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      local o = ownBox(game)
      if not rr.entry and o.x < -0.5 then rr.entry = {t = game.t, y = o.y} end
      rr.sightS = rr.sightS or {}
      local sight, need = sightNow(game, st, rr.sightS)
      if o.x < -0.5 and o.y < CREST and sight and need then
        local m = sight - need
        if not rr.worst or m < rr.worst.m then rr.worst = {m = m, sight = sight, need = need, y = o.y} end
        rr.frames = rr.frames or {}
        rr.frames[#rr.frames + 1] = {sight = sight, need = need, t = game.t, y = o.y}
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  local sk = passes(r.game, r.ev0, "skip", "sight")
  T.ok(#sk >= 1, "skipped for the sight: " .. trail(r.game))
  local s0 = passes(r.game, r.ev0, "start")[1]
  local bold = s0 and s0.sight_by == "bold"
  if bold then
    T.ok(s0.bold == true and s0.sight >= s0.floor and s0.sight >= s0.hardMin and s0.sight > s0.boldDiv,
      string.format("started on the bold sight %s m: floor %s, hardMin %s, boldDiv %s (need %s)", tostring(s0.sight),
        tostring(s0.floor), tostring(s0.hardMin), tostring(s0.boldDiv), tostring(s0.need)))
  else
    T.ok(s0 and s0.sight and s0.need and s0.sight >= s0.need - 10, string.format("started with the sight %s m "
      .. "for the need %s m (%s)", tostring(s0 and s0.sight), tostring(s0 and s0.need), tostring(s0 and s0.sight_by)))
  end
  local bNeed = bold and max(s0.floor, s0.hardMin, s0.boldDiv) or nil
  T.ok(r.entry ~= nil, "in the oncoming half")
  -- (0.4.8 Codex fix 4) per frame, as the blind bend's
  local lm = leastSightMargin(r.frames, bNeed)
  T.ok(r.entry.y > CREST or lm and lm.m >= 0,
    string.format("in the oncoming half before the crest (from y %.1f) only with the sight %.0f m >= the need %.0f m "
    .. "or the bold start's need %s, less 10 m (the least margin %.1f m at y %.1f)", r.entry.y, lm and lm.sight or -1,
    lm and lm.need or -1, tostring(bNeed), lm and lm.m or -999, lm and lm.y or -1))
  T.ok(r.p1 ~= nil, "passed")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(r.retGap and r.retGap >= 2.5, string.format("back ahead of the lead: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: hill crest: %d sight skips, the pass started at y %.1f (sight %s by %s), in the "
    .. "oncoming half at y %.1f, the least sight there %.0f m (need %.0f), %s\n", #sk, r.p0 and r.p0.y or -1,
    tostring(s0 and s0.sight), tostring(s0 and s0.sight_by), r.entry and r.entry.y or -1,
    r.worst and r.worst.sight or -1, r.worst and r.worst.need or -1, passLine(r, 601)))
end)

-- 3b. A junction in the pass stretch ---------------------------------------------------------------

-- A 2000 m straight with a side road off the route's node at y JY (3 links:
-- a junction); the lead at 15 m/s 80 m ahead. While the junction lies
-- between the own car and the pass's end -> no pass ("junction"); passed
-- once it is behind.
T.test("vown pass: a junction in the pass stretch -> no pass over it, passed after it", function()
  local JY = 150
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 60,
    setup = function(g)
      local n = g.names[JY / 5 + 1]
      local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = n, outNode = "side"}
      local q = g.mapNodes[n].pos
      g.mapNodes.side = {pos = W.vec3(q.x + 60, q.y, q.z), radius = 3.5, links = {[n] = edge}}
      g.mapNodes[n].links.side = edge
    end,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, _, rr)
      local o = ownBox(game)
      if not rr.entry and o.x < -0.5 then rr.entry = {t = game.t, y = o.y} end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  local sk = passes(r.game, r.ev0, "skip", "junction")
  T.ok(#sk >= 1, "skipped for the junction: " .. trail(r.game))
  T.ok(r.entry ~= nil and r.entry.y > JY, string.format("in the oncoming half only after the junction: y %.1f",
    r.entry and r.entry.y or -999))
  T.ok(r.p1 ~= nil, "passed")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(r.retGap and r.retGap >= 2.5, string.format("back ahead of the lead: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: junction: %d junction skips, the pass started at y %.1f, in the oncoming half "
    .. "at y %.1f, %s\n", #sk, r.p0 and r.p0.y or -1, r.entry and r.entry.y or -1, passLine(r, 601)))
end)

-- 3c. A pass longer than the seen stretch ----------------------------------------------------------

-- A 3000 m straight, the lead at 24 m/s 60 m ahead, the own car at 27 m/s:
-- the wish speed is only a little above the lead's, so the pass would run
-- beyond what the scan covers -> no pass ("horizon"), the car follows. (The
-- first plan may see "gain" while the wish track still starts low; once
-- "horizon" is seen it stays. 0.4.2 play test: the plan's sight gate is the
-- acceptance's own measure now, so a plan within it may come and the
-- acceptance refuses it - its end on the car's line out of reach, "rebuild".)
-- (0.4.3 Q2: the horizon skip on the short window - the wish track ends
-- before tPass - makes the pass wanted: the long window is asked at once and
-- on it the pass of the lead at 24 m/s, the wish 33, fits (tPass ~5 s, sRet
-- within passReach) and starts; before it, no attempt on the short window.)
T.test("vown pass: a lead slower than the wish, horizon on the short window -> passed on the long one", function()
  local VL = 24
  local r = run({segments = {{len = 3000}}, speed = VL + 3, maxS = 30,
    cars = function(_, line) return {laneCar(601, line, 60, VL)} end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  -- the acceptance's refusals (fearless_vown VEH.passAccept)
  local ACCEPT = {rebuild = true, oncoming = true, sight = true, divider = true, validate = true}
  local whys, hz, gainAfter, other = {}, false, 0, {}
  for _, e in ipairs(passes(r.game, r.ev0)) do
    local w = tostring(e.phase) .. ":" .. tostring(e.why)
    whys[#whys + 1] = w
    if e.why == "horizon" then hz = true elseif hz and e.why == "gain" then gainAfter = gainAfter + 1 end
    if hz and not (e.why == "horizon" or e.phase == "prep" or (e.phase == "skip" and ACCEPT[e.why])) then
      other[#other + 1] = w
    end
  end
  local all = table.concat(whys, " ")
  -- (0.4.8 N5) with the racing share on asphalt the short window's wish track brakes for its end at 0.7 mu g and
  -- reaches tPass: the pass may start on the short window at once (bolder, the checks below still hold)
  T.ok(hz or passes(r.game, r.ev0, "start")[1] ~= nil, "skipped for the horizon or started: " .. all)
  T.eq(gainAfter, 0, "not for the gain once the horizon is seen: " .. all)
  local s0 = passes(r.game, r.ev0, "start")[1]
  T.ok(s0 ~= nil and s0.sight and s0.need and s0.sight >= s0.need - 10, "started with the sight: " .. all)
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane: " .. all)
  T.ok(r.gap[601] and r.gap[601] >= 0.35, string.format("the lead passed clear: %.2f m", r.gap[601] or -1))
  io.write(string.format("vown pass: horizon on the short window: %s; started at %.2f s (tPass %s, sRet %s), side gap "
    .. "%.2f m, veh_ms %.3f\n", all, r.p0 and r.p0.t - r.t0 or -1, tostring(s0 and s0.tPass), tostring(s0 and s0.sRet),
    r.gap[601] or -1, r.vehMs))
end)

-- 3d. A wide 1 + 1 road (0.4.2 play test) ----------------------------------------------------------

-- The play test's road (Earth log 20261125_223149, 276-345 s): a 2500 m
-- straight of half-width 5.7 m with one lane each way (the lane centres at
-- x +-2.85), the own car at 17.5 m/s, the lead at 17 m/s 30 m ahead in the
-- own lane, the sight clear. The plan's sight estimate (the whole time from
-- now against passReach 400 m) refused it as "horizon" for 57 s although the
-- acceptance's own measure (from the commitment, against trackRange) holds.
-- (The fake car's wish speed rises past 22 m/s before the first plan here,
-- where the old estimate fits too: the refusal itself is test_pass's wide
-- 1 + 1 case; these hold the pass and its safety on such a road.)
-- oncoming(back, Lb): more cars. Returns r with r.metT (the first oncoming
-- car 602 behind the own car).
local function wideRoad(oncoming, maxS)
  local r = run({segments = {{len = 2500}}, speed = 17.5, maxS = maxS or 40,
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = 5.7 end
    end,
    cars = function(_, line, back, Lb)
      local lead = laneCar(601, line, 30, 17)
      lead.offset = 2.85
      local out = {lead}
      for _, c in ipairs(oncoming and oncoming(back, Lb) or {}) do out[#out + 1] = c end
      return out
    end,
    onFrame = function(game, _, rr)
      local b = FT.boxes(rr.F)[602]
      if not rr.metT and b and b.y < game.car.y then rr.metT = game.t end
      if not rr.p0 then rr.x0 = ownBox(game).x end
      -- the own body over the divider (x 0; the oncoming half x < 0) after the pass start: the first time,
      -- the least along-road clearance between the bodies (centre distance - both half-lengths) meanwhile and
      -- the least side gap while level with it
      if not rr.p0 then return end
      local own = ownBox(game)
      local xLo = huge
      for _, q in ipairs(corners(own)) do xLo = min(xLo, q[1]) end
      if xLo < 0 then
        rr.crossT = rr.crossT or game.t
        if b then rr.overClear = min(rr.overClear or huge, abs(b.y - own.y) - own.hl - b.hl) end
        local g = b and sideGap(own, b)
        if g then rr.overSide = min(rr.overSide or huge, g) end
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  T.eq(r.hit, nil, "no contact")
  return r
end

local function skipLine(r)
  local out = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do
    out[#out + 1] = tostring(e.phase) .. ":" .. tostring(e.why) .. (e.sub and ("/" .. e.sub) or "")
      .. (e.need and ("(need " .. tostring(e.need) .. ")") or "") .. (e.vWish and ("(vWish " .. tostring(e.vWish)
      .. ")") or "")
  end
  return table.concat(out, " ")
end

T.test("vown pass: a wide 1 + 1 road, the lead at 17 m/s, no oncoming car -> passed within 15 s", function()
  local r = wideRoad()
  local all = skipLine(r)
  local s = passes(r.game, r.ev0, "start")[1]
  io.write(string.format("vown pass: wide 1+1 road: %s; start need %s sight %s; %s\n", all, tostring(s and s.need),
    tostring(s and s.sight), passLine(r, 601)))
  T.ok(r.p0 ~= nil and r.p0.t - r.t0 <= 15, string.format("the pass started within 15 s: %.2f s; %s",
    r.p0 and r.p0.t - r.t0 or -1, all))
  T.eq(s and s.mode, "oncoming", "a full oncoming-lane pass")
  T.ok(r.p1 ~= nil, "the pass done")
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.4, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.ok(r.retGap and r.retGap >= 2, string.format("back ahead of the passed car: %.2f m", r.retGap or -1))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  -- (the own line on this road keeps the car's own half, not the lane centre the lead drives)
  for _, corner in ipairs(corners(ownBox(r.game))) do
    T.ok(corner[1] > 0, "the whole body is back in the own half")
  end
end)

-- 0.4.7 pass-047 (the customer's margins, "Sinun tasollesi": oncomingGap 0.6, reserveTail 0.5): over the divider
-- before the oncoming car is by is intended when the meeting is clear by the style's oncomingGap; no contact.
T.test("vown pass: the wide 1 + 1 road, an oncoming car that would meet the pass -> over the divider before it "
  .. "is by only clear of it by oncomingGap", function()
    local r = wideRoad(function(back, Lb)
      local o = oncomingCar(602, back, Lb, 450, 20)
      o.offset = 2.85
      return {o}
    end, 50)
    local all = skipLine(r)
    -- (the start itself is no measure: the decision may come ~2 s before the meet and the car still waits in its
    -- own half for the oncoming car to go by; the safety is where the body is while that car is near)
    local ab = passes(r.game, r.ev0, "abort")
    io.write(string.format("vown pass: wide 1+1 road, oncoming: start %.2f, over the divider %.2f, met %.2f, the "
      .. "least along-road clearance over the divider %.2f m (the side gap there %.2f m), side gap %.2f m, aborts %d\n",
      r.p0 and r.p0.t or -1, r.crossT or -1, r.metT or -1, r.overClear or -1, r.overSide or -1, r.gap[602] or -1, #ab))
    local gap = vown(r.game).debugVeh().style().oncomingGap
    T.ok(r.metT ~= nil, "the oncoming car went by: " .. all)
    T.ok(r.crossT ~= nil, "over the divider: " .. all)
    -- over the divider before it is by only level with it by oncomingGap at least
    T.ok(r.crossT and r.metT and (r.crossT > r.metT or r.overClear > 0 or (r.overSide or -1) >= gap),
      string.format("over the divider at %.2f, met %.2f: never level with it there closer than oncomingGap %.2f m: "
      .. "along %.2f m, side %.2f m; %s", r.crossT or -1, r.metT or -1, gap, r.overClear or -1, r.overSide or -1, all))
    T.eq(#ab, 0, "no abort")
    T.ok(r.gap[602] == nil or r.gap[602] >= gap, string.format("the oncoming car met clear by oncomingGap %.2f: %.2f m",
      gap, r.gap[602] or -1))
    T.ok(r.gap[601] == nil or r.gap[601] >= 0.4, string.format("the lead clear: %.2f m", r.gap[601] or -1))
    T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
    T.ok(r.p1 ~= nil, "passed after it: " .. all)
    io.write(string.format("vown pass: wide 1+1 road, oncoming: met at %.2f s, the pass started %.2f s; %s; %s\n",
      r.metT or -1, r.p0 and r.p0.t or -1, all, passLine(r, 601)))
  end)

T.test("vown pass: the wide 1 + 1 road with the near-side pass, the same oncoming car -> passed on the near side, "
  .. "never over the divider", function()
    local r = wideRoad(function(back, Lb)
      local o = oncomingCar(602, back, Lb, 450, 20)
      o.offset = 2.85
      return {o}
    end, 50)
    local all = skipLine(r)
    local s = passes(r.game, r.ev0, "start")[1]
    T.eq(s and s.mode, "near", "mode near: " .. all)
    T.ok(r.p1 ~= nil and r.crossT == nil, "passed without crossing the divider: " .. all)
    T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
    T.ok(r.gap[601] and r.gap[601] >= 0.2, string.format("the lead clear: %.2f m", r.gap[601] or -1))
    T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  end)

-- 4. The lead speeds up during the pass ------------------------------------------------------------

-- A 2000 m straight, the lead at VL m/s (default 15) 80 m ahead; once
-- when(ps, game, rr) holds for the committed pass it speeds up at 3 m/s^2
-- to 26 m/s. Returns r with r.acc = {t, crossed} and the pass records after
-- it.
local function speedsUp(when, VL, style, short)
  local tAcc, t0
  VL = VL or 15
  local function lead(t)
    if not tAcc or t <= tAcc then return VL end
    return min(26, VL + 3 * (t - tAcc))
  end
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 60, style = style, short = short,
    cars = function(_, line) return {laneCar(601, line, 80, lead)} end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not tAcc and ps and when(ps, game, rr) then
        tAcc = game.t
        rr.acc = {t = game.t, crossed = ps.crossed, ev = #game.events + 1}
      end
    end,
    ["until"] = function(g, st, rr) return rr.acc ~= nil and g.t > rr.acc.t + 15 and not (st and st.pass) end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.acc ~= nil, "the lead sped up during a pass: " .. trail(r.game))
  return r
end

-- The lead at 12 m/s: the pass starts with the divider 1.8 s ahead, where
-- the speeding up (3 m/s^2 from the start) drifts PASS_DRIFT in 1.15 s. (At
-- 15 m/s it now starts at the first acceptance, the divider 1.1 s ahead -
-- PASS_DIVIDER_T holds - and the drift shows after the crossing: "back",
-- the case below.)
-- (0.4.3 Q2: with passSideGap the footprints' sweep of the speeding lead,
-- "validate", may show it before the drift, "rebuild": either gives the pass
-- up before the divider.)
-- (0.4.3 Q2-c: the fearless start comes with the body already over the
-- divider on the line it drives (VEH.passOut: the car still on its way into
-- the lane, closing at 21 on 12 m/s): no "before the divider" for it - the
-- lead's speeding up is the locked choice's, finished or back with no
-- contact; the abort before the divider is checked without passDividerT.)
T.test("vown pass: the lead speeds up before the divider -> abort rebuild or validate, following", function()
  local rf = speedsUp(function(ps) return not ps.crossed end, 12)
  local s0 = passes(rf.game, rf.ev0, "start")[1]
  T.ok(s0 and s0.div and s0.div <= 0, "fearless: started over the divider: " .. tostring(s0 and s0.div))
  T.ok(rf.gap[601] == nil or rf.gap[601] >= 0.35, string.format("fearless: the lead clear: %.2f m", rf.gap[601] or -1))
  local out = {}
  for _, e in ipairs(passes(rf.game, rf.ev0)) do
    if e.phase ~= "skip" and e.phase ~= "prep" then out[#out + 1] = e.phase .. ":" .. tostring(e.why) end
  end
  io.write("vown pass: speeds up, fearless (over the divider at the start): " .. table.concat(out, " ") .. "\n")
  local r = speedsUp(function(ps) return not ps.crossed end, 12, function(STY) STY.fearless.passDividerT = nil end, true)
  local ab = passes(r.game, r.acc.ev, "abort")
  out = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do
    if e.phase ~= "prep" then out[#out + 1] = e.phase .. ":" .. tostring(e.why) .. "@" .. tostring(e.div or e.t) .. (e.late and "(late)" or "") .. (e.inLane ~= nil and ("(inLane " .. tostring(e.inLane) .. ")") or "") end
  end
  io.write("vown pass: speeds up, no passDividerT: " .. table.concat(out, " ") .. "\n")
  T.ok(#ab >= 1 and ab[1].crossed == false, "aborted before the divider: " .. tostring(ab[1] and ab[1].why))
  T.ok(ab[1] and (ab[1].why == "rebuild" or ab[1].why == "validate"), "the plan's drift or the footprints: "
    .. tostring(ab[1] and ab[1].why))
  T.ok(r.gap[601] == nil or r.gap[601] >= 0.35, string.format("the lead clear: %.2f m", r.gap[601] or -1))
  -- (following again, or - the bold pass's check passing sooner - a later
  -- pass of the faster lead started after the abort and done)
  local own = ownBox(r.game)
  local again = 0
  for _, e in ipairs(passes(r.game, r.acc.ev, "start")) do again = again + 1 end
  T.ok(own.x > 0.8 or (again >= 1 and #passes(r.game, r.acc.ev, "done") >= 1), string.format("back in the own lane: "
    .. "x %.2f, or passed again (%d starts)", own.x, again))
  io.write(string.format("vown pass: speeds up before the divider: abort %s (drift %s m), side gap %.2f m, "
    .. "veh_ms %.3f\n", tostring(ab[1] and ab[1].why), tostring(ab[1] and ab[1].drift), r.gap[601] or -1, r.vehMs))
end)

-- 0.4.1: the pass is accepted while closing on the lead (20 m/s on 15) only
-- with the divider at least VEH.PASS_DIVIDER_T ahead at the car's speed
-- (the soft lane entry had it accepted 18 m before the divider at 23 m/s,
-- out before a lead's speeding up showed as PASS_DRIFT: no abort "rebuild"
-- above); a nearer one waits ("divider") and the pass still starts. (The
-- lead at 12 m/s: at 15 m/s the first acceptance now comes with the
-- divider 1.1 s ahead, no wait needed.)
-- (0.4.3 Q2: with passSideGap the line out is gentler, the first acceptance
-- at 12 m/s comes with the divider 1.28 s ahead: no wait; the wait itself
-- is checked without passSideGap. The fearless style's passDividerT (0.3 s;
-- 0.4.7: 0.15 s, read from the style) stands in for PASS_DIVIDER_T; the
-- wait for 1 s is checked with a style without the key.)
T.test("vown pass: closing on the lead (passSideGap) -> starts with the divider at least passDividerT ahead",
  function()
  local r = straight(nil, 12)
  local T0 = vown(r.game).debugVeh().style().passDividerT -- fearless/style passDividerT (0.4.7: 0.15)
  local st0 = passes(r.game, r.ev0, "start")[1]
  -- (0.4.3 Q2-c: or with the body already over it, VEH.passOut: -3.7 m at 20.9 m/s, the first decision)
  T.ok(st0 and st0.div and st0.vAcc and (st0.div >= st0.vAcc * T0 - 1e-6 or st0.div <= 0), string.format("started %s "
    .. "m before the divider at %s m/s", tostring(st0 and st0.div), tostring(st0 and st0.vAcc)))
  T.eq(#passes(r.game, r.ev0, "skip", "divider"), 0, "no divider wait")
  io.write(string.format("vown pass: divider (passSideGap): %d waits, started %s m before it at %s m/s at %.2f s\n",
    #passes(r.game, r.ev0, "skip", "divider"), tostring(st0 and st0.div), tostring(st0 and st0.vAcc),
    r.p0 and r.p0.t - r.t0 or -1))
end)

T.test("vown pass: no passSideGap nor passDividerT, closing on the lead, the divider too near -> waits (divider), "
  .. "starts with the divider ahead", function()
  local r = straight(nil, 12, function(STY) STY.fearless.passSideGap, STY.fearless.passDividerT = nil, nil end)
  local T0 = 1 -- fearless_vown VEH.PASS_DIVIDER_T
  local st0 = passes(r.game, r.ev0, "start")[1]
  T.ok(#passes(r.game, r.ev0, "skip", "divider") >= 1, "waited for the divider: " .. trail(r.game))
  T.ok(st0 and st0.div and st0.vAcc and st0.div >= st0.vAcc * T0 - 1e-6, string.format("started %s m before the "
    .. "divider at %s m/s", tostring(st0 and st0.div), tostring(st0 and st0.vAcc)))
  io.write(string.format("vown pass: divider: %d waits, started %s m before it at %s m/s\n",
    #passes(r.game, r.ev0, "skip", "divider"), tostring(st0 and st0.div), tostring(st0 and st0.vAcc)))
end)

T.test("vown pass: the lead speeds up after the divider -> finished or back, no contact", function()
  local r = speedsUp(function(ps) return ps.crossed end)
  local done, bk = passes(r.game, r.acc.ev, "done"), passes(r.game, r.acc.ev, "back")
  T.ok(#done + #bk >= 1, "finished or back: " .. lockLine(r))
  local own = ownBox(r.game)
  -- (q106: passed, the free road's own line crosses the lane again long after)
  T.ok(own.x > 0.8 or done[1] and not done[1].late, string.format("in the own lane at the end: x %.2f", own.x))
  T.ok(r.gap[601] == nil or r.gap[601] >= 0.4, string.format("the lead passed clear: %.2f m", r.gap[601] or -1))
  local lk = passes(r.game, r.acc.ev, "lock")[1]
  io.write(string.format("vown pass: speeds up after the divider: %s (drift %s m); done %d back %d (gap %s m), guard "
    .. "brakes %d, side gap %.2f m, veh_ms %.3f\n", lockLine(r), tostring(lk and lk.drift), #done, #bk,
    tostring(bk[1] and bk[1].gap), #guardEvents(r.game, "brake", r.acc.ev), r.gap[601] or -1, r.vehMs))
end)

T.test("vown pass Q68: lead prediction drift alone does not cut short a clear pass", function()
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 25,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, st, rr)
      if rr.drift or not (st and st.pass and st.pass.crossed) then return end
      rr.drift = true
      vown(game).debugVeh().PS.drift = function() return 2.3, 601 end
    end,
    ["until"] = function(_, _, rr) return rr.p1 ~= nil end})
  T.ok(r.drift and r.p1, "completed the pass after the lead drifted: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no return behind the lead")
  T.eq(r.hit, nil, "no contact")
end)

-- (q93) PC logs 6.12.: the lead sped up a little after the divider, the planned end came 4-15 m late on a free road
-- with the own car +11-17 m/s, and the pass turned back. The end holds while the own rear is PASS_END_GAP ahead there.
T.test("vown pass q93: a lead that speeds up a little on a free road is passed, not followed again", function()
  local function go(old)
    local tAcc
    local r = run({segments = {{len = 2000}}, speed = 20, maxS = 40,
      cars = function(_, line)
        return {laneCar(601, line, 80, function(t) return tAcc and min(18, 15 + 3 * max(0, t - tAcc)) or 15 end)}
      end,
      onFrame = function(game, st)
        if not st then return end
        if old then
          local V = vown(game).debugVeh()
          V.PASS_SPARE, V.PASS_END_GAP, V.PASS_LONG_V = 0, 5, 1000
        end
        if st.pass and st.pass.crossed then tAcc = tAcc or game.t end
      end,
      ["until"] = function(_, _, rr) return rr.p1 ~= nil or #passes(rr.game, rr.ev0, "back") > 0 end})
    T.eq(r.hit, nil, "no contact")
    return r
  end
  local r, before = go(false), go(true)
  T.ok(r.p1, "the pass completed: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no return behind the lead")
  T.ok(#passes(before.game, before.ev0, "back") > 0, "(without the spare and the end gap it turned back)")
end)

-- (q106) PC logs 7.12. (101707 ge_t 1278): the lead at 16 m/s sped up to ~22-25 m/s during the pass on a free road,
-- the own car at full throttle turned back behind it. The long line's end is out of its reach, and the car returns
-- as soon as it is clear of the lead.
T.test("vown pass q106: a lead that speeds up a lot on a free road is passed, the return comes early", function()
  local function go(old, vTop)
    local tAcc
    local r = run({segments = {{len = 2500}}, speed = 20, maxS = 45,
      cars = function(_, line)
        return {laneCar(601, line, 80, function(t) return tAcc and min(vTop, 15 + 3 * max(0, t - tAcc)) or 15 end)}
      end,
      onFrame = function(game, st)
        if not st then return end
        if old then vown(game).debugVeh().PASS_LONG_V = 1000 end
        if st.pass and st.pass.crossed then tAcc = tAcc or game.t end
      end,
      ["until"] = function(_, _, rr) return rr.p1 ~= nil or #passes(rr.game, rr.ev0, "back") > 0 end})
    T.eq(r.hit, nil, "no contact")
    return r
  end
  local r, before = go(false, 26), go(true, 26)
  T.ok(r.p1, "the pass completed: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no return behind the lead")
  T.ok(#passes(before.game, before.ev0, "back") > 0, "(without the long line it turned back)")
  -- a steady lead: back in the lane before the long line's end, no braking
  local s = go(false, 15)
  local early = passes(s.game, s.ev0, "early")[1]
  T.ok(s.p1 and early and early.left > 8, "returned early: " .. trail(s.game))
  T.eq(#guardEvents(s.game, "brake", s.ev0), 0, "no guard brake")
end)

T.test("vown pass q93: a return out of reach for a moment does not end the way on, a lasting one does", function()
  for _, span in ipairs({0.3, 30}) do
    local r = run({segments = {{len = 2000}}, speed = 20, maxS = 40,
      cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
      onFrame = function(game, st, rr)
        if rr.t93 or not (st and st.pass and st.pass.crossed) then return end
        rr.t93 = game.t
        local PS = vown(game).debugVeh().PS
        local validate = PS.validate
        PS.validate = function(...)
          if game.t - rr.t93 < span then return false, "validate", nil end
          return validate(...)
        end
      end,
      ["until"] = function(_, _, rr) return rr.p1 ~= nil or #passes(rr.game, rr.ev0, "back") > 0 end})
    T.ok(r.t93, "past the divider")
    T.eq(r.hit, nil, "no contact")
    T.eq(#passes(r.game, r.ev0, "lock") > 0, span > 1, span .. " s: another way chosen: " .. trail(r.game))
  end
end)

T.test("vown pass Q68: lead drift before the divider aborts only when the exit closes", function()
  for _, closes in ipairs({false, true}) do
    local r = run({segments = {{len = 2000}}, speed = 20, maxS = 25,
      cars = function(_, line, back, L) return {laneCar(601, line, 80, 15), oncomingCar(602, back, L, 900, 20)} end,
      onFrame = function(game, st, rr)
        if rr.drift or not (st and st.pass and not st.pass.crossed) then return end
        rr.drift = true
        local vv = vown(game).debugVeh()
        local drift, endOn = vv.PS.drift, vv.PS.endOn
        vv.PS.drift = function() return vv.PASS_DRIFT + 0.3, 601 end
        vv.PS.endOn = function(Traffic, path, prof, ego, view, style, now)
          if st.pass and not st.pass.crossed then
            rr.checked = true
            vv.PS.drift, vv.PS.endOn = drift, endOn
            if closes then return view.sEnd + vv.PASS_SHORT_TOL + 1 end
          end
          return endOn(Traffic, path, prof, ego, view, style, now)
        end
      end,
      ["until"] = function(_, _, rr) return rr.p1 ~= nil or #passes(rr.game, rr.ev0, "abort") > 0 end})
    T.ok(r.checked, "remeasured the exit before crossing the divider: " .. trail(r.game))
    local ab = passes(r.game, r.ev0, "abort")[1]
    if closes then
      T.ok(ab and ab.crossed == false, "aborted before crossing the divider")
      T.eq(ab.why, "rebuild", "the exit no longer fits")
      T.eq(ab.car, 601, "the passed car drifted")
    else
      T.eq(ab, nil, "the exit still fits")
      T.ok(r.p1, "completed the pass")
    end
    T.eq(r.hit, nil, "no contact")
  end
end)

-- (0.4.8 N2b, drive 3, 18:50:01-07) The way back behind a moving lead: after the pass's "back" (22.46 m/s, the lead
-- 25788 at 22.26 m/s, 18 m ahead, no oncoming car within 150 m) lane_slow "late" read the lead as standing and capped
-- 4.9 m/s while the body was over the divider: braked 22 -> 11.9 m/s out in the oncoming lane. The lead here speeds
-- up after the divider to 22 m/s (the locked choice's "back"): while the body is across after it, no slow cap under
-- the lead's speed less VEH.RET_LEAD_DV and no braking to a crawl there; the body back in the own lane, no contact.
T.test("vown pass N2b: back behind a lead sped up to 22 m/s, no oncoming car -> no crawl cap across the divider",
  function()
  local tAcc
  local VL = 22
  local function lead(t)
    if not tAcc or t <= tAcc then return 15 end
    return min(VL, 15 + 3 * (t - tAcc))
  end
  local rec = {capMin = huge, vMin = huge}
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 60, short = true,
    cars = function(_, line) return {laneCar(601, line, 80, lead)} end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not tAcc and ps and ps.crossed then tAcc = game.t end
      if not rec.back and #passes(game, rr.ev0, "back") > 0 then rec.back = game.t end
      local o = ownBox(game)
      if rec.back and not rec.inLane and o.x - o.hw >= 0 then rec.inLane = game.t end
      if rec.back and not rec.inLane and o.x - o.hw < 0 then
        rec.across = (rec.across or 0) + 1
        local sl = st and st.laneSlow
        if sl and sl.vc < rec.capMin then rec.capMin = sl.vc end
        rec.vMin = min(rec.vMin, FC.speed(game.car))
      end
    end,
    ["until"] = function(g, st, rr)
      return rec.back ~= nil and (g.t > rec.back + 10 or (rec.inLane ~= nil and g.t > rec.inLane + 1))
    end})
  T.eq(r.hit, nil, "no contact")
  local bk = passes(r.game, r.ev0, "back")[1]
  local slows = {}
  for _, e in ipairs(events(r.game, "lane_slow", r.ev0)) do
    slows[#slows + 1] = string.format("%s:%s/%s(vRet %s)", tostring(e.rec.why or e.rec.skip), tostring(e.rec.vcap),
      tostring(e.rec.v), tostring(e.rec.vRet))
  end
  local after = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do
    if e.phase ~= "skip" and e.phase ~= "prep" then after[#after + 1] = e.phase .. ":" .. tostring(e.why) end
  end
  local dv = vown(r.game).debugVeh().RET_LEAD_DV or 0
  io.write(string.format("vown pass N2b: back %s (v %s vL %s gap %s), across %d frames, least cap %.2f, least v %.2f, "
    .. "back in the lane %.2f s after; passes %s; lane_slow %s\n", tostring(bk and bk.why), tostring(bk and bk.v),
    tostring(bk and bk.vL), tostring(bk and bk.gap), rec.across or 0, rec.capMin, rec.vMin,
    rec.inLane and rec.back and rec.inLane - rec.back or -1, table.concat(after, " "),
    table.concat(slows, " ")))
  T.ok(bk ~= nil, "back behind the lead: " .. lockLine(r) .. " " .. trail(r.game))
  T.ok(rec.capMin >= VL - dv - 1.5, string.format("no crawl cap across after the back: least %.2f (lead %d)",
    rec.capMin, VL))
  T.ok(rec.vMin >= VL - dv - 3, string.format("no braking to a crawl across: least %.2f m/s", rec.vMin))
  T.ok(rec.inLane ~= nil, "the body back in the own lane after the back")
end)


-- (0.4.8 fix K D2, 15:56:20 / 57:03) A clean pass of two cars: the front one (602) re-accelerating at 2.3 m/s^2 from
-- a crawl (8 m/s) to the lead's 12 m/s when the plan is made. The plan keeps its accel (max(0, tr.accel)) and
-- PS.drift predicts with it, capped at the platoon's vL: no "sped" lock on (b), the pass goes on to "done"
-- (before: drift 2+ m > PASS_DRIFT -> (b) locked -> back).
T.test("vown pass: a passed car re-accelerating from a crawl at plan time -> no drift, the pass is done", function()
  local tAcc, t0
  local function front(t)
    if not tAcc or t <= tAcc then return 8 end
    return min(14, 8 + 2.3 * (t - tAcc))
  end
  local r = run({segments = {{len = 2000}}, speed = 20, maxS = 40,
    cars = function(_, line) return {laneCar(601, line, 60, 14), laneCar(602, line, 85, front)} end,
    onFrame = function(game, st, rr)
      t0 = t0 or game.t
      if not tAcc and game.t - t0 >= 0.5 then tAcc = game.t end
      local pl = st and st.pass and st.pass.plan
      if pl and not rr.pl then rr.pl = pl end
    end})
  T.eq(r.hit, nil, "no contact")
  local pc = r.pl and r.pl.cars[2]
  T.ok(pc and pc.id == 602 and pc.a > 2, "the plan keeps 602's accel: " .. tostring(pc and pc.a))
  T.eq(#passes(r.game, r.ev0, "lock"), 0, "no lock (no drift): " .. lockLine(r))
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no way back")
  local dn = passes(r.game, r.ev0, "done")[1]
  T.ok(dn and dn.inLane == true and not dn.late, "the pass done in the lane: " .. trail(r.game))
  io.write(string.format("vown pass: D2 re-accelerating passed car: 602 a %.2f at the plan, done at %s, gap %s m\n",
    pc and pc.a or -1, tostring(dn and dn.t), tostring(dn and dn.gap)))
end)

-- 5. A queue standing in the own lane --------------------------------------------------------------

-- Three cars standing in the own lane, their centres at s 150, 157 and 164
-- (2.5 m apart); the own car at 20 m/s. o.world / o.segments: the road.
-- Returns r with r.wait (the first TRAFFIC_WAIT time) and r.front (the own
-- rear's gap ahead of the queue's front car when the pass is done).
local QUEUE = {150, 157, 164}
local function queue(o)
  local r = run({segments = o.segments, speed = 20, maxS = o.maxS, world = o.world,
    cars = function(_, line)
      local out = {}
      for i, s in ipairs(QUEUE) do out[i] = laneCar(800 + i, line, s, 0) end
      return out
    end,
    onFrame = function(game, st, rr)
      if st and st.trafficWait and not rr.wait then rr.wait = game.t end
      -- (0.4.7 S) the own body's least margin to the paved edge (hw 3.5) while
      -- a pass is under way on the straight before s 170: < 0 beyond it
      local own = ownBox(game)
      if st and st.pass and not st.pass.done and own.y < 170 then
        local e = 3.5 - (math.abs(own.x) + math.abs(math.sin(own.yaw - math.pi / 2)) * own.hl + own.hw)
        rr.edgeMin = math.min(rr.edgeMin or e, e)
      end
      if st and st.pass and st.pass.done and not rr.front then
        local b = FT.boxes(rr.F)[800 + #QUEUE]
        rr.front = b and aheadGap(ownBox(game), b)
      end
    end,
    ["until"] = o["until"]})
  T.eq(r.hit, nil, "no contact")
  return r
end

-- A right bend (R 300 m, 60 deg) from s 170 with a wall inset m inside it.
-- o.ditch (0.4.7 S): a ditch 0.6 m deep from 0.1 m beyond the passing
-- side's paved edge (hw 3.5, x < 0 here) along the straight before the
-- bend: the outer survey finds no flat shoulder there (fearless/cons
-- shoulderGround "survey"), the pass's lateral room is the paved road's as
-- before 0.4.7 (fearless/pass SHOULDER closed).
local function blindQueue(inset, o)
  local L0, RB, DEG = 170, 300, 60
  local world = R.newWorld(o and o.ditch and {ground = function(x, y)
    return (x < -3.6 and y > 20 and y < L0) and -0.6 or 0
  end} or nil)
  local step = math.deg(4 / (RB - inset))
  for deg = 180 - DEG - 5, 185, step do
    local x, y = RB + (RB - inset) * cos(math.rad(deg)), L0 + (RB - inset) * sin(math.rad(deg))
    R.addBox(world, {min = {x = x - 2, y = y - 2, z = -1}, max = {x = x + 2, y = y + 2, z = 4}})
  end
  return queue({segments = {{len = L0}, {r = RB, deg = DEG, right = true}, {len = 500}}, world = world,
    maxS = o and o.maxS or 40, ["until"] = o and o["until"]})
end
local function untilDone(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end

-- The wall 5.5 m inside: the oncoming lane round the bend is not seen even
-- for the bold sight (below its floor, fearless/reserve sightOk "bold") ->
-- no pass, the car waits behind the queue (TRAFFIC_WAIT, the run does not
-- park). (0.4.5 PC 3: with the wall 8 m inside, as before, the sight 168 m
-- is now enough for the bold rule, the next test.)
-- (0.4.7 S: with a ditch beside the queue, no shoulder; the flat-ground
-- case is the next test)
T.test("vown pass: a queue standing before a blind bend, a ditch beside it -> waits behind it (TRAFFIC_WAIT), no "
  .. "pass", function()
  local r = blindQueue(5.5, {ditch = true})
  local hold = passes(r.game, r.ev0, "skip", "sight")
  local h = hold[#hold]
  io.write(string.format("vown pass: queue, blind (wall 5.5 m in): TRAFFIC_WAIT from %.1f s, %.2f m behind the last "
    .. "car, the last sight hold %s of needSpawn %s, veh_ms %.3f\n", r.wait or -1,
    QUEUE[1] - 2.25 - r.game.car.y - OWN_FRONT, tostring(h and h.sight), tostring(h and h.needSpawn), r.vehMs))
  T.ok(not r.ended, "the run did not park or end: " .. trail(r.game))
  T.ok(r.wait ~= nil, "TRAFFIC_WAIT: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "start"), 0, "no pass started")
  T.ok(#hold >= 1, "skipped for the sight")
  T.ok(r.maxX < 0.5, string.format("never in the oncoming half: %.2f", r.maxX))
  T.ok(r.game.car.y + OWN_FRONT < QUEUE[1] - 2.25, string.format("stopped behind the queue: front at %.2f",
    r.game.car.y + OWN_FRONT))
end)

-- 0.4.7 S: the same blind bend with flat ground beside the queue. Before
-- 0.4.7 the evader refused the pass line on the approach ("edge": its body
-- 3.76 m out of hw 3.5 + 0.1) until the car stood behind the queue, where
-- the sight was below the bold floor (the test above). The shoulder lets the
-- line's corners reach hw + 0.5 on the surveyed flat ground, so the line is
-- accepted while the car still rolls (~8 m/s, ~23 m behind the queue), where
-- the need is shorter and the sight is past the bold floor (the bold rule as
-- in 0.4.6): passed, done, no abort, no contact, not beyond the shoulder.
T.test("vown pass S: a queue standing before a blind bend, flat ground beside it -> passed while rolling on the "
  .. "shoulder (bold), done, no abort", function()
  local r = blindQueue(5.5, {maxS = 40, ["until"] = untilDone})
  local s = passes(r.game, r.ev0, "start")[1]
  io.write(string.format("vown pass S: queue, blind (wall 5.5 m in), flat beside: start by %s sight %s needSpawn %s "
    .. "floor %s need %s vAcc %s, done %s, least edge %s\n", tostring(s and s.sight_by), tostring(s and s.sight),
    tostring(s and s.needSpawn), tostring(s and s.floor), tostring(s and s.need), tostring(s and s.vAcc),
    tostring(r.p1 ~= nil), tostring(r.edgeMin)))
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. trail(r.game))
  T.eq(s and s.sight_by, "bold", "on the bold sight")
  T.ok(s and s.sight < s.needSpawn and s.sight >= s.floor and s.sight >= s.hardMin,
    "the sight between the floor (and the hard minimum) and needSpawn")
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.p1 ~= nil, "the pass done")
  T.ok(r.edgeMin ~= nil and r.edgeMin >= -0.5, "at most 0.5 m beyond the edge: " .. tostring(r.edgeMin))
end)

-- 0.4.5 PC 3 (the customer's "yes, bolder"): the wall 8 m inside (the test
-- above before 0.4.5: waited, sight 168 m of needSpawn 193 m). No oncoming
-- car tracked, a good picture, the sight past the divider's crossing and its
-- hard minimum, above the floor needSpawn - boldSightSlack: the queue is
-- passed on the bold sight, no abort, no contact.
-- (0.4.7 S: a ditch beside the queue keeps the pass from the standstill
-- this test is about; with flat ground it starts earlier, the test above)
T.test("vown pass PC: a queue standing before a bend, a ditch beside it, the sight between the bold floor and "
  .. "needSpawn -> passed (bold), no abort", function()
  local r = blindQueue(8, {maxS = 40, ditch = true, ["until"] = untilDone})
  local s = passes(r.game, r.ev0, "start")[1]
  io.write(string.format("vown pass PC: queue, bend (wall 8 m in): start by %s sight %s needSpawn %s floor %s "
    .. "hardMin %s boldDiv %s need %s, done %s\n", tostring(s and s.sight_by), tostring(s and s.sight),
    tostring(s and s.needSpawn), tostring(s and s.floor), tostring(s and s.hardMin), tostring(s and s.boldDiv),
    tostring(s and s.need), tostring(r.p1 ~= nil)))
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. trail(r.game))
  T.eq(s and s.sight_by, "bold", "on the bold sight")
  T.eq(s and s.bold, true, "logged bold")
  T.ok(s and s.sight < s.needSpawn and s.sight >= s.floor and s.sight >= s.hardMin and s.sight > s.boldDiv,
    "the sight between the floor (and the hard minimum, past the divider) and needSpawn")
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.p1 ~= nil, "the pass done")
end)

-- The same queue on a 1500 m straight: the whole queue is passed in one go,
-- back in the lane ahead of its front car.
T.test("vown pass: a queue standing on a clear straight -> the whole queue passed", function()
  local r = queue({segments = {{len = 1500}}, maxS = 40,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  local s = passes(r.game, r.ev0, "start")[1]
  T.ok(s ~= nil and s.ids == #QUEUE, string.format("one pass of all %d cars: %s", #QUEUE, tostring(s and s.ids)))
  T.ok(r.p1 ~= nil, "passed: " .. trail(r.game))
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(r.front and r.front >= 2.5, string.format("back ahead of the front car: %.2f m", r.front or -1))
  for i = 1, #QUEUE do
    local g = r.gap[800 + i]
    T.ok(g == nil or g >= 0.4, string.format("car %d passed clear: %.2f m", i, g or -1))
  end
  io.write(string.format("vown pass: queue, clear: the least speed %.1f m/s, gap ahead of the front car %.2f m, %s\n",
    r.vMin, r.front or -1, passLine(r, 801)))
end)

-- 0.4.3 C (Earth log 20261126_154044, ge 572-629): the own car standing behind a queue of three stopped cars
-- and a fourth one 0.7 m off its lane's centre (class "parked"), the oncoming lane empty and in sight. Before,
-- the parked probe made the fourth an evader obstacle the reservation refused (the queue's first car on its
-- line), the pass skipped "busy" for good. Now the queue is one pass of 4 and the own car ends ahead of it.
T.test("vown pass: standing behind a queue whose last car looks parked -> no parked probe, one pass of all 4",
  function()
    local QS = {20, 32.5, 45, 57}
    local pkSeen, cls = nil, nil
    local r = run({segments = {{len = 1500}}, speed = 0, maxS = 40,
      cars = function(_, line)
        local out = {}
        for i, s in ipairs(QS) do out[i] = laneCar(820 + i, line, s, 0) end
        out[4].offset, out[4].parked = 2.45, true
        return out
      end,
      onFrame = function(game, st, rr)
        if st and st.pkObs and not pkSeen then pkSeen = {t = game.t, id = st.pkObs.id} end
        local tr = st and st.traffic and st.traffic.tracks and st.traffic.tracks[824]
        if tr and tr.class and not cls then cls = tr.class end
        if st and st.pass and st.pass.done and not rr.front then
          local b = FT.boxes(rr.F)[824]
          rr.front = b and aheadGap(ownBox(game), b)
        end
      end,
      ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
    T.eq(r.hit, nil, "no contact")
    T.eq(cls, "parked", "the 4th car classed parked")
    T.eq(pkSeen, nil, "no parked probe: " .. (pkSeen and (pkSeen.id .. " at " .. pkSeen.t) or ""))
    T.eq(#passes(r.game, r.ev0, "skip", "busy"), 0, "no busy skip")
    local s = passes(r.game, r.ev0, "start")[1]
    T.ok(s ~= nil and s.ids == 4, "one pass of all 4 cars: " .. tostring(s and s.ids) .. " " .. trail(r.game))
    T.ok(r.p1 ~= nil, "passed: " .. trail(r.game))
    local d = passes(r.game, r.ev0, "done")[1]
    T.ok(d and d.inLane == true, "done in the lane")
    T.ok(r.front and r.front >= 2.5, string.format("ahead of the queue's last car: %.2f m", r.front or -1))
    T.ok(abs(r.game.car.x - 1.75) < 0.6, string.format("in the own lane: x %.2f", r.game.car.x))
    io.write(string.format("vown pass: standing queue, parked last: start %.1f s, done %.1f s, gap ahead %.2f m, %s\n",
      r.p0 and r.p0.t - r.t0 or -1, r.p1 and r.p1.t - r.t0 or -1, r.front or -1, passLine(r, 821)))
  end)

-- 6. Two lanes in the own direction ----------------------------------------------------------------

-- A 2000 m straight, two lanes each way ("--++", half-width 7 m: the own
-- lanes' centres at x 1.75 and 5.25; the own line keeps the own half, its
-- centre near x 3.3) and the hump of the hill test (its crest at y 250);
-- the lead at 15 m/s 80 m ahead in the inner lane (x 1.75). more(line):
-- more cars. Returns r with r.out (the first time the own centre is out on
-- the outer lane's side, x > 4: the pass line).
local function twoLanes(more, untilFn)
  local function ground(_, y)
    local u = (y - 250) / 150
    return abs(u) < 1 and 6 * (1 - u * u) or 0
  end
  local r = run({segments = {{len = 2000}}, lanes = "--++", speed = 20, maxS = 60, world = R.newWorld({ground = ground}),
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = 7 end
    end,
    cars = function(_, line)
      local out = {laneCar(601, line, 80, 15)}
      for _, c in ipairs(more and more(line) or {}) do out[#out + 1] = c end
      return out
    end,
    onFrame = function(game, _, rr)
      local o = ownBox(game)
      if not rr.out and o.x > 4 then rr.out = {t = game.t, y = o.y} end
    end,
    ["until"] = untilFn or function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 2 end})
  T.eq(r.hit, nil, "no contact")
  return r
end

T.test("vown pass: two lanes in the own direction -> passed in the other own lane, no sight condition", function()
  local r = twoLanes()
  local s = passes(r.game, r.ev0, "start")[1]
  T.ok(s ~= nil and s.mode == "lanes", "a lane pass: " .. tostring(s and s.mode) .. " " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "skip", "sight"), 0, "no sight skip")
  T.ok(r.out ~= nil and r.out.y < 250, string.format("out on the pass line before the crest: y %.1f",
    r.out and r.out.y or -1))
  T.ok(r.p1 ~= nil, "passed")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(r.gap[601] and r.gap[601] >= 0.4, string.format("the lead passed clear: %.2f m", r.gap[601] or -1))
  T.ok(r.retGap and r.retGap >= 2.5, string.format("back ahead of the lead: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: two lanes: out on the pass line at y %.1f (the crest at 250), %s\n",
    r.out and r.out.y or -1, passLine(r, 601)))
end)

-- A car at 32 m/s in the outer lane (x 5.9) 40 m behind the own car: the
-- own car does not move out onto the pass line while it comes. (0.4.8 fix
-- M2: 60 m before; it held only on the evader's false chord rejects on the
-- hump, fix M. Without them the start came at 1.5 s, 602 ~47 m behind at
-- +9 m/s, and the own car pulled away, 602 never nearer than ~31 m: the
-- bold start, below. From 40 m the start cut in ~11 m (0.34 s) in front of
-- it, its box never touched: validate's REAR_T headway holds it now.)
T.test("vown pass: two lanes, a faster car behind in the target lane -> no pass while it comes", function()
  local byT
  local r = twoLanes(function(line)
    return {{id = 602, path = line, s0 = -40, speed = 32, offset = 5.9, len = 4.5, wid = 1.9}}
  end, function(g, _, rr)
    local b = FT.boxes(rr.F)[602]
    if not byT and b and b.y - b.hl > g.car.y + OWN_FRONT then byT = g.t end
    return byT ~= nil and g.t > byT + 3
  end)
  local whys = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do whys[#whys + 1] = tostring(e.phase) .. ":" .. tostring(e.why) end
  T.ok(byT ~= nil, "the faster car went by")
  T.ok(r.out == nil or (byT and r.out.t >= byT), string.format("not out on the pass line before it: %.2f, by %.2f",
    r.out and r.out.t or -1, byT or -1))
  T.eq(#passes(r.game, r.ev0, "done"), 0, "no pass done while it came: " .. table.concat(whys, " "))
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.4, string.format("the faster car clear: %.2f m", r.gap[602] or -1))
  local bk = passes(r.game, r.ev0, "back")[1]
  io.write(string.format("vown pass: two lanes, faster behind: %s; it went by at %.2f s, back gap %s m, side gap to "
    .. "it %.2f m, veh_ms %.3f\n", table.concat(whys, " "), byT or -1, tostring(bk and bk.gap), r.gap[602] or -1,
    r.vehMs))
end)

-- The same car 60 m behind (0.4.8 fix M2): the own car moves out with it
-- still behind and pulls away; while the own body reaches into the outer
-- lane the faster car stays at least pass REAR_T (0.5 s at its speed)
-- behind the own rear, never closer than 20 m; passed, done in the lane.
T.test("vown pass: two lanes, a faster car far behind in the target lane -> passed ahead of it with headway", function()
  local least
  local r = twoLanes(function(line)
    return {{id = 602, path = line, s0 = -60, speed = 32, offset = 5.9, len = 4.5, wid = 1.9}}
  end, function(g, _, rr)
    local o, b = ownBox(g), FT.boxes(rr.F)[602]
    if b and o.x + o.hw > b.x - b.hw then
      local gap = (o.y - o.hl) - (b.y + b.hl)
      if not least or gap < least.gap then least = {gap = gap, t = g.t} end
    end
    return rr.p1 ~= nil and g.t > rr.p1.t + 2
  end)
  local s = passes(r.game, r.ev0, "start")[1]
  T.ok(s ~= nil and s.mode == "lanes", "a lane pass: " .. tostring(s and s.mode) .. " " .. trail(r.game))
  T.ok(r.p1 ~= nil, "passed")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.inLane == true and not d.late, "done in the lane")
  T.ok(least ~= nil and least.gap >= max(20, 32 * 0.5), string.format("the faster car behind the own rear in its "
    .. "lane: %.1f m at %.2f s", least and least.gap or -1, least and least.t or -1))
  T.ok(r.retGap and r.retGap >= 2.5, string.format("back ahead of the lead: %.2f m", r.retGap or -1))
  io.write(string.format("vown pass: two lanes, faster far behind: start %.2f s, its least gap behind %.1f m at %.2f s, "
    .. "%s\n", r.p0 and r.p0.t or -1, least and least.gap or -1, least and least.t or -1, passLine(r, 601)))
end)

-- 7. A follower takes the way back ------------------------------------------------------------------

-- A 2000 m straight, the lead at 15 m/s 80 m ahead. Once the own body is
-- over the divider, its centre at x < OUT_X (default -0.5: out in the
-- oncoming lane) and its front FOLLOW_AT behind the lead's rear, a
-- car comes into the start lane BACK m behind the own one at VF (it came up
-- from behind unseen; then it slows at 6 m/s^2 to the lead's speed 8 m
-- behind it: it takes the way back behind the lead) and an oncoming car D
-- ahead, near enough that (a)'s margin is under passMargin: (b) refused
-- ("follower"), (a) locked and finished; no contact.
local function follower(D, FOLLOW_AT, BACK, VF, OUT_X)
  OUT_X = OUT_X or -0.5
  local Lb, L0, ctl = nil, nil, {v = VF}
  return run({segments = {{len = 2000}}, speed = 20, maxS = 60,
    cars = function(_, line, back, L)
      Lb, L0 = L, 0
      local f = laneCar(603, line, 0, function() return ctl.v end)
      f.gone = true
      return {laneCar(601, line, 80, 15), f, oncomingCar(602, back, L, 0, 20, true)}
    end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      local o = ownBox(game)
      local bs = FT.boxes(rr.F)
      local l, f = bs[601], bs[603]
      if rr.spawned and f and l then
        ctl.v = min(VF, 15 + sqrt(12 * max(0, l.y - l.hl - 8 - (f.y + f.hl))))
      end
      if ps and ps.crossed and not rr.spawned and l and o.x < OUT_X
        and l.y - l.hl - (game.car.y + OWN_FRONT) <= FOLLOW_AT then
        rr.spawned = {t = game.t, gap = l.y - l.hl - (game.car.y + OWN_FRONT)}
        FT.respawn(rr.F, 603, o.y - BACK - L0)
        FT.respawn(rr.F, 602, Lb - (game.car.y + D))
      end
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 12 end})
end

-- (0.4.3 Q2: the passSideGap line leaves the start lane only ~20 m behind
-- the lead, where the way back is refused "brake" before the follower
-- counts; the follower comes in 6 m behind once the body is over the divider
-- with its centre under x 0.5, its front then 30 m behind the lead.)
T.test("vown pass: a follower takes the gap behind the lead -> no way back there, finished", function()
  local r = follower(310, 30, 6, 24, 0.5) -- (0.4.7: 0.4.6's 330, 20 m nearer for the shorter tail and gap)
  local lk = passes(r.game, r.ev0, "lock")
  local lines, refused = {}, false
  for _, l in ipairs(lk) do
    lines[#lines + 1] = string.format("%s (a %s, b %s, whyB %s car %s)", tostring(l.choice), tostring(l.marginA),
      tostring(l.marginB), tostring(l.whyB), tostring(l.carB))
    if l.whyB == "follower" then refused = true end
  end
  local ph = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do ph[#ph + 1] = tostring(e.phase) .. ":" .. tostring(e.why or e.way) end
  local facts = table.concat(lines, ", ") .. " | " .. table.concat(ph, " ")
    .. string.format(" | in at %.2f s, own front %.1f m behind the lead", r.spawned and r.spawned.t or -1,
      r.spawned and r.spawned.gap or -1)
  T.eq(r.hit, nil, "no contact: " .. facts)
  T.ok(r.spawned ~= nil, "the follower came in: " .. trail(r.game))
  T.ok(refused, "(b) refused for the follower: " .. facts)
  T.eq(#passes(r.game, r.ev0, "back"), 0, "no way back: " .. facts)
  T.eq(#passes(r.game, r.ev0, "done"), 1, "finished")
  local own = ownBox(r.game)
  T.ok(own.x > 0.8, string.format("in the own lane at the end: x %.2f", own.x))
  io.write(string.format("vown pass: follower: %s; guard brakes %d holds %d, gaps: lead %.2f oncoming %.2f "
    .. "follower %.2f m, veh_ms %.3f\n", facts, #guardEvents(r.game, "brake", r.ev0), #guardEvents(r.game, "hold", r.ev0),
    r.gap[601] or -1, r.gap[602] or -1, r.gap[603] or -1, r.vehMs))
end)

-- The same with the oncoming car nearer (D 245): neither (a) nor (b)
-- ("none"); the emergency stop would stand out in the oncoming lane until
-- the car met there arrives, (a) clears it on the nominal prediction ->
-- (a) on, never the guard's braking (a guard brake for the car met is held,
-- fearless/pass noneWay); no contact, the car met passed clear.
-- A hold is not required: at HEAD (0.4.0) the guard fired, and was held,
-- only because a trailing line capped short of convergence brought the body
-- 0.31 m from the car met; the polished line (0.4.1) is back in the lane
-- earlier (~1 m from it) and the guard has nothing to hold.
T.test("vown pass: neither (a) nor the way back, the stop out in the oncoming lane -> (a) on, the guard held", function()
  local r = follower(245, 30, 3, 24)
  local ph = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do ph[#ph + 1] = tostring(e.phase) .. ":" .. tostring(e.why or e.way) end
  local facts = table.concat(ph, " ")
  T.eq(r.hit, nil, "no contact: " .. facts)
  T.ok(#passes(r.game, r.ev0, "lock") >= 1 and passes(r.game, r.ev0, "lock")[1].choice == "none", "none: " .. facts)
  local holds = guardEvents(r.game, "hold", r.ev0)
  for _, h in ipairs(holds) do T.eq(h.id, 602, "held only for the car met") end
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  T.ok(r.gap[602] and r.gap[602] >= 0.4, string.format("the car met passed clear: %.2f m", r.gap[602] or -1))
  T.eq(#passes(r.game, r.ev0, "done"), 1, "finished")
  local own = ownBox(r.game)
  T.ok(own.x > 0.8, string.format("in the own lane at the end: x %.2f", own.x))
  io.write(string.format("vown pass: none, (a) on: %s; %d holds, the first at tc %s v %s, gaps: lead %.2f "
    .. "oncoming %.2f follower %.2f m, veh_ms %.3f\n", facts, #holds, tostring(holds[1] and holds[1].tc), tostring(holds[1] and holds[1].v),
    r.gap[601] or -1, r.gap[602] or -1, r.gap[603] or -1, r.vehMs))
end)

-- 0.4.3 L3. A slow truck ahead on an ordinary two-way country road ----------------------------------

-- The play test of 26.11. (scintilla, ge 349-386): the own car following
-- truck 32440 (wid 2.41, len 5.83, d 1.46) at 11 m/s on hw 2.9 (5.8 m, one
-- lane each way); every pass was skipped "gain" with vWish 12.0: the lane
-- mode's meeting with the LEAD on a road marked narrow put narrowMeet
-- around it and the wish profile kept the lane caps (st.laneCaps). o = {hw,
-- ownW, wid (the lead's), maxS}; an oncoming car 602 (1.9 m, its lane at
-- 1.46) starts 600 m ahead at 20 m/s. Returns r with metT (602 behind the
-- own car), leadCap (the least lane cap seen while the lead was the lane's
-- meeting), leadMeet (frames with the lead as the lane's meeting).
local function slowTruck(o)
  local r = run({segments = {{len = 3000}}, speed = 11, maxS = o.maxS or 60, ownW = o.ownW,
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = o.hw end
    end,
    cars = function(_, line, back, Lb)
      local lead = laneCar(601, line, 45, 11)
      lead.offset, lead.wid, lead.len = 1.46, o.wid or 2.41, 5.83
      local on = oncomingCar(602, back, Lb, 600, 20)
      on.offset = 1.46
      return {lead, on}
    end,
    onFrame = function(game, st, rr)
      local b = FT.boxes(rr.F)[602]
      if not rr.metT and b and b.y < game.car.y then rr.metT = game.t end
      if st and st.laneMeet and st.laneMeet.id == 601 then
        rr.leadMeet = (rr.leadMeet or 0) + 1
        for _, cp in ipairs(st.laneCaps and st.laneCaps.list or {}) do rr.leadCap = min(rr.leadCap or huge, cp[3]) end
      end
    end,
    ["until"] = function(g, _, rr)
      if o.untilMet then return rr.p1 ~= nil and rr.metT ~= nil and g.t > max(rr.p1.t, rr.metT) + 2 end
      return rr.p0 ~= nil and g.t > rr.p0.t + 3
    end})
  T.eq(r.hit, nil, "no contact")
  r.gainSkips = #passes(r.game, r.ev0, "skip", "gain")
  r.leadCaps = 0
  for _, e in ipairs(events(r.game, "meet_cap", r.ev0)) do if e.rec.id == 601 then r.leadCaps = r.leadCaps + 1 end end
  local rej = {}
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "reject" and e.rec.src == "pass" then rej[tostring(e.rec.reason)] = true end
  end
  local rl = {}
  for k in pairs(rej) do rl[#rl + 1] = k end
  table.sort(rl)
  r.rejects = table.concat(rl, ",")
  return r
end

local function truckReport(r, label)
  io.write(string.format("vown pass L3 %s: the oncoming car met at %.2f s, the pass started %.2f s (%.2f s after it), "
    .. "gain skips %d, the lead as the lane's meeting %d frames, the least lane cap then %s, meet_cap for the lead %d, "
    .. "the evader's pass rejects %s; %s\n", label, r.metT or -1, r.p0 and r.p0.t or -1,
    r.p0 and r.metT and r.p0.t - r.metT or -1, r.gainSkips, r.leadMeet or 0, tostring(r.leadCap), r.leadCaps,
    r.rejects ~= "" and r.rejects or "none", skipLine(r)))
end

T.test("vown pass L3: hw 2.9, a 2.1 m own car behind a 2.41 m truck at 11 m/s (the play test) -> no meeting cap "
  .. "about the lead, the pass prepared, never skipped for gain", function()
  local r = slowTruck({hw = 2.9, ownW = 2.1})
  truckReport(r, "play test hw 2.9")
  T.ok((r.leadMeet or 0) > 0, "the lead was the lane's meeting")
  -- (the late way in's slow cap, lanemode slowCap, may stay: above the lead's speed, it is no meeting cap)
  local nm = vown(r.game).debugVeh().STYLE.fearless.narrowMeet
  T.ok(r.leadCap == nil or r.leadCap > nm + 1, string.format("no narrowMeet range about the lead: the least lane cap "
    .. "%s", tostring(r.leadCap)))
  T.eq(r.leadCaps, 0, "no meet_cap for the lead")
  T.eq(r.gainSkips, 0, "no gain skip: " .. skipLine(r))
  T.ok(#passes(r.game, r.ev0, "prep") >= 1, "the pass prepared: " .. skipLine(r))
end)

-- (0.4.3 Q2: with passSideGap the line out is gentler and the pass's need
-- (~313 m) fits before the oncoming car 600 m ahead: the bolder pass starts
-- at once and is back in the own lane before the meeting; a start after it
-- has gone by is the other legal outcome.)
T.test("vown pass L3: hw 3.3, a truck at 11 m/s ahead, an oncoming car comes -> the pass fits before it (back in the "
  .. "own lane before the meeting) or starts within a few seconds after it, never skipped for gain", function()
  local r = slowTruck({hw = 3.3, wid = 1.9, untilMet = true})
  truckReport(r, "hw 3.3")
  local all = skipLine(r)
  T.ok(r.metT ~= nil, "the oncoming car went by: " .. all)
  T.eq(r.gainSkips, 0, "no gain skip: " .. all)
  T.ok(r.p0 ~= nil and r.p1 ~= nil, "the pass started and done: " .. all)
  if r.p0 and r.metT and r.p0.t < r.metT then
    T.ok(r.p1 and r.p1.t <= r.metT, string.format("started before the meeting (%.2f s): back in the own lane before "
      .. "it (%.2f s, met %.2f s); %s", r.p0.t, r.p1 and r.p1.t or -1, r.metT, all))
    T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  else
    T.ok(#passes(r.game, r.ev0, "skip", "oncoming") >= 1, "skipped for the oncoming car while it comes: " .. all)
    T.ok(r.p0 ~= nil and r.metT and r.p0.t - r.metT <= 6, string.format("the pass started within 6 s after it: %s",
      all))
  end
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[602] or -1))
  T.ok(r.gap[601] == nil or r.gap[601] >= 0.4, string.format("the lead clear: %.2f m", r.gap[601] or -1))
  io.write(string.format("vown pass L3 hw 3.3: start %.2f s, done %.2f s, met %.2f s, gaps lead %.2f oncoming %.2f m\n",
    r.p0 and r.p0.t or -1, r.p1 and r.p1.t or -1, r.metT or -1, r.gap[601] or -1, r.gap[602] or -1))
end)

-- 0.4.3 Q. Overtaking a slow car on a 6.6 m two-way road when the way is clear ------------------------

-- The play test of 26.11. (scintilla, 2.1 m wide): behind a lead at 11 m/s
-- on hw 3.3 the pass was prepared but the evader rejected every attempt
-- "no_gap" (its side margin evade MARGIN 0.6 on both sides of the gap: the
-- lead's side and the road's edge). o = {hw, ownW (default 2.1), wid (the
-- lead's), oncoming (s of car 602 ahead at 20 m/s, nil: none), maxS}; the
-- lead centred in its lane (d hw / 2), 45 m ahead. The checked body is the
-- own car's real width. Returns r with metT, edge (the least distance of
-- the body's corners inside the left road edge), rejects (the evader's pass
-- reasons), probe (the first pass probe sent to the evader).
local function slowLead(o)
  local ownW = o.ownW or 2.1
  local vh = nil
  local vL = o.vL or 11
  local r = run({segments = {{len = 3000}}, speed = vL, maxS = o.maxS or 40, ownW = ownW, ownHW = ownW / 2, style = o.style, short = o.short,
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = o.hw end
    end,
    cars = function(game, line, back, Lb)
      vh = vown(game).debugVeh()
      local lead = laneCar(601, line, 45, o.leadV or vL)
      lead.offset, lead.wid, lead.len = o.hw / 2, o.wid, 5.83
      local out = {lead}
      if o.oncoming then
        local on = oncomingCar(602, back, Lb, o.oncoming, 20)
        on.offset = o.hw / 2
        out[2] = on
      end
      return out
    end,
    onFrame = function(game, st, rr)
      if o.onFrame then o.onFrame(game, st, rr) end
      if not rr.hooked and vh then
        rr.hooked = true
        local probe = vh.PS.probe
        vh.PS.probe = function(...)
          local obs = probe(...)
          rr.probe = rr.probe or obs
          return obs
        end
      end
      local b = FT.boxes(rr.F)[602]
      if not rr.metT and b and b.y < game.car.y then rr.metT = game.t end
      local own = ownBox(game)
      own.hw = ownW / 2
      for _, q in ipairs(corners(own)) do rr.edge = min(rr.edge or huge, o.hw + q[1]) end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 4 end})
  local rej = {}
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "reject" and e.rec.src == "pass" then
      rej[tostring(e.rec.reason) .. "[" .. tostring(e.rec.reasons) .. "]"] = true
    end
  end
  local rl = {}
  for k in pairs(rej) do rl[#rl + 1] = k end
  table.sort(rl)
  r.rejects = table.concat(rl, ",")
  return r
end

local function leadReport(r, label)
  local s = passes(r.game, r.ev0, "start")[1]
  io.write(string.format("vown pass Q %s: start %.2f s (need %s), done %s, the least body gap to the lead %.2f m, "
    .. "to the oncoming car %.2f m, the body's least distance inside the road edge %.2f m, the evader's pass rejects "
    .. "%s; %s\n", label, r.p0 and r.p0.t - r.t0 or -1, tostring(s and s.need), tostring(r.p1 ~= nil),
    r.gap[601] or -1, r.gap[602] or -1, r.edge or -1, r.rejects ~= "" and r.rejects or "none", skipLine(r)))
end

-- The pass started within a few seconds, finished, back in the own lane, clear of the lead and the road edge.
local function passedClear(r, label, within)
  local all = skipLine(r)
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.p0 ~= nil and r.p0.t - r.t0 <= within, string.format("%s: the pass started within %d s: %.2f; %s %s", label,
    within, r.p0 and r.p0.t - r.t0 or -1, r.rejects, all))
  T.ok(r.p1 ~= nil, label .. ": the pass done: " .. all)
  T.eq(#passes(r.game, r.ev0, "abort"), 0, label .. ": no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.25, string.format("%s: the body gap to the lead %.2f m", label, r.gap[601] or -1))
  -- (q93: a start on the second decision may use the surveyed shoulder, at most PS.SHOULDER 0.5 m beyond the edge)
  T.ok(r.edge and r.edge >= -0.2, string.format("%s: the body at the road edge: %.2f m", label, r.edge or -1))
  T.ok(ownBox(r.game).x > 0.8, string.format("%s: back in the own lane: x %.2f", label, ownBox(r.game).x))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, label .. ": no guard braking")
end

for _, cs in ipairs({{3.3, 2.41}, {3.3, 2.21}, {3.3, 1.9}, {2.9, 1.9}}) do
  local hw, wid = cs[1], cs[2]
  T.test(string.format("vown pass Q: hw %.1f, a 2.1 m own car behind a %.2f m lead at 11 m/s, the way clear -> "
    .. "passed, back in the own lane", hw, wid), function()
    local r = slowLead({hw = hw, wid = wid})
    local label = string.format("hw %.1f lead %.2f", hw, wid)
    leadReport(r, label)
    passedClear(r, label, 6)
  end)
end

-- (0.4.7 S, changed expectation: was "no room beside it -> no pass". The
-- shoulder, the body up to 0.5 m beyond the paved edge on flat surveyed
-- ground, gives the room beside the 2.41 m lead on hw 2.4: passed, within
-- the shoulder, the pass's side gap kept)
T.test("vown pass Q: hw 2.4, a 2.41 m lead, room beside it only with the shoulder -> passed within it, no contact",
  function()
  local r = slowLead({hw = 2.4, wid = 2.41, maxS = 30})
  leadReport(r, "hw 2.4 lead 2.41")
  local gap = require("env").newEnv({}).require("fearless/style").fearless.passSideGap -- (the default style's)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p0 ~= nil, "a pass started: " .. skipLine(r))
  T.ok(r.p1 ~= nil, "the pass done: " .. skipLine(r))
  T.ok(r.edge and r.edge >= -0.5, string.format("the body at most 0.5 m beyond the edge: %.2f m", r.edge or -1))
  T.ok(r.gap[601] and r.gap[601] >= gap - 0.1, string.format("the side gap to the lead %.2f m", r.gap[601] or -1))
end)

-- hw 2.2: the room beside the 2.41 m lead is short of the need even with the
-- shoulder -> no pass, no contact (the old case's expectation, 0.4.7 S).
T.test("vown pass Q: hw 2.2, a 2.41 m lead (no room beside it even with the shoulder) -> no pass, no contact",
  function()
  local r = slowLead({hw = 2.2, wid = 2.41, maxS = 30})
  leadReport(r, "hw 2.2 lead 2.41")
  T.eq(r.hit, nil, "no contact")
  T.eq(r.p0, nil, "no pass: " .. skipLine(r))
end)

-- hw 3.3, the 2.41 m lead, an oncoming car (20 m/s, its lane centre) D m
-- ahead at the start: one far enough (600 m) lets the pass fit before it -
-- it starts and is back in the own lane before they meet; a near one (250
-- m) does not - no start until it has gone by, the pass after it.
T.test("vown pass Q: hw 3.3, the 2.41 m lead, an oncoming car 600 m ahead -> the pass fits before it: started, "
  .. "back before the meeting", function()
  local r = slowLead({hw = 3.3, wid = 2.41, oncoming = 600})
  leadReport(r, "hw 3.3 lead 2.41 oncoming 600 m")
  passedClear(r, "oncoming 600 m", 6)
  T.ok(r.metT == nil or r.p1.t < r.metT, string.format("back in the own lane before the meeting: done %.2f, met %.2f",
    r.p1 and r.p1.t or -1, r.metT or -1))
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[602] or -1))
end)

-- (0.4.7 pass-047, the customer's margins oncomingGap 0.6 / reserveTail 0.5: a start before it is by is intended
-- when the meeting is clear by the style's oncomingGap; r.gap[602], the least over the whole run, bounds the gap
-- while the pass is under way from below)
T.test("vown pass Q: hw 3.3, the 2.41 m lead, an oncoming car 250 m ahead -> a start before it only clear of it by "
  .. "oncomingGap, passed", function()
  local r = slowLead({hw = 3.3, wid = 2.41, oncoming = 250})
  leadReport(r, "hw 3.3 lead 2.41 oncoming 250 m")
  local all = skipLine(r)
  local gap = vown(r.game).debugVeh().style().oncomingGap
  T.eq(r.hit, nil, "no contact")
  T.ok(r.metT ~= nil, "the oncoming car went by: " .. all)
  T.ok(r.p0 == nil or r.p0.t > r.metT or (r.gap[602] or huge) >= gap, string.format("a start before it only clear "
    .. "by oncomingGap %.2f: start %.2f, met %.2f, the least body gap %.2f m; %s", gap, r.p0 and r.p0.t or -1,
    r.metT or -1, r.gap[602] or -1, all))
  T.ok(r.p1 ~= nil, "passed after it: " .. all)
  T.ok(r.gap[602] == nil or r.gap[602] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[602] or -1))
end)

-- 0.4.3 Q2-c. The first decision on a clear road starts -----------------------------------------------

-- The own car at the lead's speed 45 m behind it, starting on the full
-- road's line (the lane mode takes it into its lane as it closes): the start
-- clearance to the lead is passSideGap (fearless/pass validate), the
-- acceptance checks on the profile driven once committed (VEH.wishProf
-- driven: a late way in's slow cap for the passed lead off, the other caps
-- on), and a start with the body already over the divider on the line it
-- drives is not refused "divider" (VEH.passOut). Before: hw 3.8 at 16 m/s
-- refused "validate" at 1.18 s (sideGap 0.5 + guardLat0 0.2 > the line's
-- 0.64 m), started 2.37 s; with passSideGap alone it started at 1.18 s and
-- aborted "validate" 0.02 s later (the slow cap 17.5 m/s in the driven
-- profile); hw 3.3 at 11 m/s refused "divider" (div -3.7 m), started 2.07 s.
T.test("vown pass Q2-c: hw 3.8, closing on a lead at 16 m/s -> starts at the first decision (passSideGap at the "
  .. "start), no abort", function()
  local r = slowLead({hw = 3.8, wid = 1.9, vL = 16})
  leadReport(r, "hw 3.8 lead 1.90 at 16")
  passedClear(r, "hw 3.8 at 16", 2)
  T.ok(r.p0.t - r.t0 <= 1.5, string.format("the first decision: %.2f s", r.p0.t - r.t0))
  T.eq(#passes(r.game, r.ev0, "skip", "validate"), 0, "no validate refusal: " .. skipLine(r))
end)

-- 0.4.6 T (reserveTail 2 -> 1 s): with the oncoming car 450 m ahead the pass starts at the first decision too, is
-- done ~2.1 s before the meeting and meets it back in the own lane (~1 m beside on this 5.8 m road, as any
-- meeting there: 0.81 m before, met after a later pass); 0.4.5's 2 s tail swept that in-lane meeting at
-- oncomingGap 1.0 and refused. The pass line itself never runs beside it.
T.test("vown pass Q2-c: hw 2.9, a 2.1 m own car behind a 1.9 m lead at 11 m/s -> the way clear: starts at the first "
  .. "decision; an oncoming car 450 m ahead: never alongside it under way, done reserveTail before it, never started "
  .. "and aborted", function()
  local r = slowLead({hw = 2.9, wid = 1.9})
  leadReport(r, "hw 2.9 lead 1.90")
  passedClear(r, "hw 2.9", 2)
  T.ok(r.p0.t - r.t0 <= 1.5, string.format("the first decision: %.2f s", r.p0.t - r.t0))
  local ro = slowLead({hw = 2.9, wid = 1.9, oncoming = 450, maxS = 40, onFrame = function(game, st, rr)
    local b = st and st.pass and not st.pass.done and FT.boxes(rr.F)[602]
    local g = b and sideGap(ownBox(game), b)
    if g then rr.gapLive = min(rr.gapLive or huge, g) end
  end})
  leadReport(ro, "hw 2.9 lead 1.90 oncoming 450 m")
  local all = skipLine(ro)
  local tail = vown(ro.game).debugVeh().STYLE.fearless.reserveTail
  T.eq(ro.hit, nil, "oncoming: no contact")
  T.eq(#passes(ro.game, ro.ev0, "abort"), 0, "oncoming: no start then abort: " .. all)
  T.eq(ro.gapLive, nil, string.format("oncoming: never beside it with the pass under way: %.2f m", ro.gapLive or -1))
  T.ok(ro.metT ~= nil and (ro.p0 == nil or ro.p0.t > ro.metT - 1 or ro.p1 ~= nil and ro.p1.t <= ro.metT - tail),
    string.format("oncoming: no start before it unless done reserveTail before it: start %.2f, done %.2f, met %.2f; "
    .. "%s", ro.p0 and ro.p0.t or -1, ro.p1 and ro.p1.t or -1, ro.metT or -1, all))
  T.ok(ro.gap[602] == nil or ro.gap[602] >= 0.4, string.format("the oncoming car met clear: %.2f m", ro.gap[602] or -1))
  T.ok(ro.gap[601] == nil or ro.gap[601] >= 0.25, string.format("the lead clear: %.2f m", ro.gap[601] or -1))
end)

T.test("vown pass Q2-c: hw 3.3, closing on a lead at 11 m/s with the body over the divider -> the first decision "
  .. "starts, no sideways jump at the start", function()
  local env = require("env").newEnv({})
  local P = env.require("fearless/path")
  local LAT = env.require("fearless/evader").COMMIT_LAT
  local r = slowLead({hw = 3.3, wid = 1.9, short = true, onFrame = function(game, st, rr)
    if st and st.pass and not rr.lat0 then rr.lat0 = P.project(st.path, game.car.x, game.car.y).lat end
  end})
  leadReport(r, "hw 3.3 lead 1.90, the first decision")
  passedClear(r, "hw 3.3 at 11", 2)
  local s0 = passes(r.game, r.ev0, "start")[1]
  T.ok(r.p0.t - r.t0 <= 1.5, string.format("the first decision: %.2f s", r.p0.t - r.t0))
  T.eq(#passes(r.game, r.ev0, "skip", "divider"), 0, "no divider wait: " .. skipLine(r))
  T.ok(r.lat0 and abs(r.lat0) <= LAT, string.format("the car on the started line: %.2f m", r.lat0 or -1))
  io.write(string.format("vown pass Q2-c: hw 3.3 at 11: start %.2f s div %s, the car %.2f m off the line\n",
    r.p0.t - r.t0, tostring(s0 and s0.div), r.lat0 or -1))
end)



-- 0.4.3 Q2 review: a lead that brakes to a stop mid-pass is swept with the standing margin (fearless/pass
-- validate: sideGap 0.5 + guardLat0 0.2, no hysteresis), decided each frame. hw 3.3, the lead at 11 m/s braking at
-- 5 m/s^2 0.6 s after the start (1 s before pass-047 5), standing at ~3.8 s beside the own body 0.57 m away: before, the check under way
-- swept it without guardLat0 (0.5 m) and (a) went on unlocked; now (a) is refused there - no way back beside a
-- standing car, the locked choice "none" with the guard holding its braking on the pass - and the pass is done.
-- (0.4.7 pass-047 5, 1: the full pedal out puts the car past the lead before it stands when it brakes 1 s after the
-- start; it brakes 0.6 s after the start, so it still stands beside the own body)
T.test("vown pass Q2: the lead brakes to a stop mid-pass -> the standing margin: (a) refused under way, the locked "
  .. "choice, done, no contact", function()
  local tB = nil
  local function leadV(t) if not tB or t <= tB then return 11 end return max(0, 11 - 5 * (t - tB)) end
  local r = slowLead({hw = 3.3, wid = 1.9, maxS = 30, leadV = leadV, short = true, onFrame = function(game, _, rr)
    if not tB and rr.p0 and game.t >= rr.p0.t + 0.6 then tB = game.t end
    if tB and leadV(game.t) < 0.3 then
      rr.evS = rr.evS or #game.events + 1
      local b = FT.boxes(rr.F)[601]
      local own = ownBox(game)
      own.hw = 1.05
      local g = b and sideGap(own, b)
      if g then rr.gapStill = min(rr.gapStill or huge, g) end
    end
  end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.evS ~= nil and r.gapStill ~= nil and r.gapStill < 0.7, string.format("the lead stood beside the own body: "
    .. "%.2f m", r.gapStill or -1))
  T.eq(#passes(r.game, r.ev0, "lock"), #passes(r.game, r.evS or 1, "lock"), "no lock while the lead moved")
  local held = #passes(r.game, r.evS or 1, "lock") + #passes(r.game, r.evS or 1, "abort")
  T.ok(held >= 1, "the standing margin refused (a): " .. skipLine(r))
  T.ok(r.p1 ~= nil, "the pass done: " .. skipLine(r))
  T.ok(ownBox(r.game).x > 0.8, string.format("back in the own lane: x %.2f", ownBox(r.game).x))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  io.write(string.format("vown pass Q2: the lead stops mid-pass: the least body gap to it standing %.2f m, over the "
    .. "pass %.2f m; %s\n", r.gapStill or -1, r.gap[601] or -1, skipLine(r)))
end)

-- 0.4.3 Q2 review: a candidate whose path ends before the pass's return (a short window's) is refused without a
-- kept shortfall. passView clamps the return's s to the candidate's end (sRet 209.29 -> 68.05), so the rule's
-- path.length < sRet never held and the refusal stored passShort PASS_SHORT_MAX 100; sRetPast keeps the overshoot.
T.test("vown pass Q2: a candidate path ending before the pass's return -> refused rebuild, no shortfall kept",
  function()
  local res = nil
  local r = run({segments = {{len = 1500}}, speed = 20, maxS = 20,
    cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
    onFrame = function(game, _, rr)
      if rr.hooked then return end
      rr.hooked = true
      local vh = vown(game).debugVeh()
      local accept = vh.passAccept
      vh.passAccept = function(c, cons, sol, pw, v)
        local st = vown(game).debugState()
        if not res and st.passPlan and sol and sol.path and sol.path.length > sol.s + 120 then
          local sp = {}
          for key, x in pairs(sol.path) do sp[key] = x end
          sp.pts = {}
          for _, q in ipairs(sol.path.pts) do
            if q.s > sol.s + 60 then break end
            sp.pts[#sp.pts + 1] = q
          end
          sp.n, sp.length = #sp.pts, sp.pts[#sp.pts].s
          local short = {}
          for key, x in pairs(sol) do short[key] = x end
          short.path = sp
          local prev = st.passShort
          local view = vh.passView(st.passPlan, sp)
          local ok, why = accept(c, cons, short, pw, v)
          res = {ok = ok, why = why, len = sp.length, sRet = view.sRet, past = view.sRetPast,
            short = st.passShort, prev = prev}
          st.passShort = prev
        end
        return accept(c, cons, sol, pw, v)
      end
    end,
    ["until"] = function() return res ~= nil end})
  T.ok(res ~= nil, "a pass accepted on a candidate: " .. skipLine(r))
  T.eq(res.ok, false, "refused") T.eq(res.why, "pass_long")
  T.ok(res.short == res.prev, "no shortfall kept: " .. tostring(res.short and res.short.d))
  T.ok(res.past and res.past > 0, string.format("the return %.2f m beyond the path's end %.2f (sRet %.2f)",
    res.past or -1, res.len, res.sRet))
  io.write(string.format("vown pass Q2: a short candidate (%.2f m): sRet %.2f, %.2f m beyond its end, refused %s, "
    .. "passShort %s\n", res.len, res.sRet, res.past or -1, tostring(res.why), tostring(res.short and res.short.d)))
end)

-- 0.4.5 PA (Earth log 20261128_210105, ge 251-312): a platoon ahead in the own lane on a straight with no
-- oncoming car: 701 about 25 m ahead (15.7 m/s), 702 about 80 m (16.7 m/s, then 15.2 behind 703), 703 about
-- 108 m (15.2 m/s). Before, the plan passed 701 alone (its return beyond 702 and 703 at the return time), the
-- start's next round followed 703 (the passed car skipped) short of the oncoming interval's end and gave the
-- pass up "oncoming" 0.1-0.2 s after each start: a start / abort loop. Now the start agrees with the
-- committed rounds (fearless/pass plan's group takes the cars the return would reach or stop behind): no abort,
-- the platoon passed as one group.
local function platoon(o)
  o = o or {}
  local r = run({segments = {{len = 2500}}, speed = 16, maxS = o.maxS or 45,
    cars = function(game, line, back, Lb)
      local out = {laneCar(701, line, 25, 15.7),
        laneCar(702, line, 80, function(t) return t < 12 and 16.7 or 15.2 end), laneCar(703, line, 108, 15.2)}
      for _, c in ipairs(o.more and o.more(game, line, back, Lb) or {}) do out[#out + 1] = c end
      return out
    end,
    onFrame = function(game, st, rr)
      local b = o.more and FT.boxes(rr.F)[901]
      if b and not rr.metT and b.y < game.car.y then rr.metT = game.t end
      if st and st.pass and not rr.metT then rr.early = true end
    end,
    -- With an oncoming car the run also lasts until it has gone by: a gap return (0.4.7: braking into the slot at
    -- the customer's level) can be done before it.
    ["until"] = function(g, st, rr)
      return rr.p1 ~= nil and g.t > rr.p1.t + 3 and (not o.more or (rr.metT ~= nil and g.t > rr.metT + 3))
    end})
  local starts, aborts = passes(r.game, r.ev0, "start"), passes(r.game, r.ev0, "abort")
  local whys = {}
  for _, a in ipairs(aborts) do whys[#whys + 1] = tostring(a.why) .. "/" .. tostring(a.car or a.lead) end
  local s = starts[1]
  io.write(string.format("vown pass PA: platoon%s: %d starts, %d aborts (%s), first start ids %s dPass %s tPass %s "
    .. "need %s sight %s, done %s, met %s, started before %s\n", o.label or "", #starts, #aborts, table.concat(whys, " "),
    tostring(s and s.ids), tostring(s and s.dPass), tostring(s and s.tPass), tostring(s and s.need),
    tostring(s and s.sight), tostring(r.p1 ~= nil), tostring(r.metT), tostring(r.early)))
  T.eq(r.hit, nil, "no contact")
  return r, starts, aborts
end

T.test("vown pass PA: a platoon of three ahead, no oncoming car -> passed, no start / abort loop", function()
  local r, starts, aborts = platoon()
  T.eq(#aborts, 0, "no abort")
  T.ok(#starts >= 1 and r.p1 ~= nil, "the pass done")
  for _, id in ipairs({701, 702, 703}) do
    local g = r.gap[id]
    T.ok(g == nil or g >= 0.4, string.format("car %d passed clear: %.2f m", id, g or -1))
  end
end)

-- The platoon with an oncoming car (20 m/s, ONC_AT m ahead at the start) that leaves the room for a pass of
-- 701 alone but not for the group: no start until it has gone by (no start / abort loop), then the platoon passed.
-- (0.4.5 PD) Or, before it, the return into the gap behind 702 (701 alone): met clear.
T.test("vown pass PA: the platoon, an oncoming car with room for one car's pass only -> a gap return or none before it",
  function()
    local ONC_AT = 550
    local r, starts, aborts = platoon({label = ", oncoming at " .. ONC_AT, maxS = 70, more = function(_, _, back, Lb)
      return {oncomingCar(901, back, Lb, ONC_AT, 20)}
    end})
    T.eq(#aborts, 0, "no abort")
    T.ok(r.metT ~= nil, "the oncoming car went by")
    local s1 = starts[1]
    T.ok(not r.early or (s1 and s1.ids == 1 and type(s1.gap) == "table" and s1.gap.front == 702),
      "no start before it went by but a gap return behind 702: ids " .. tostring(s1 and s1.ids))
    T.ok(r.gap[901] == nil or r.gap[901] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[901] or -1))
    T.ok(#starts >= 1 and r.p1 ~= nil, "the platoon passed after it")
  end)

-- 0.4.5 PC 5 (PA's first try of the test above at 70 m): the start accepted at the need 599.94 for the sight
-- 597.32 ("trust") and the next committed round gave the pass up "sight" 0.65 s later at the need 600.1, past
-- trackRange 600: a start / abort at the sight's limit. The start now tests what the committed rounds test (the
-- same need, with a margin for the rounds' drift): no abort; the pass of both or no start at all.
T.test("vown pass PC: two cars 70 m apart at the same speed -> no start / abort at the sight's limit", function()
  local r = run({segments = {{len = 2500}}, speed = 16, maxS = 45,
    cars = function(_, line) return {laneCar(701, line, 25, 15.7), laneCar(702, line, 95, 15.7)} end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  local starts, aborts = passes(r.game, r.ev0, "start"), passes(r.game, r.ev0, "abort")
  local s1, a1 = starts[1], aborts[1]
  io.write(string.format("vown pass PC: two cars 70 m apart: %d starts (ids %s, need %s needSpawn %s sight %s by %s), "
    .. "%d aborts (%s, need %s sight %s t %s), done %s\n", #starts, tostring(s1 and s1.ids), tostring(s1 and s1.need),
    tostring(s1 and s1.needSpawn), tostring(s1 and s1.sight), tostring(s1 and s1.sight_by), #aborts,
    tostring(a1 and a1.why), tostring(a1 and a1.need), tostring(a1 and a1.sight), tostring(a1 and a1.t),
    tostring(r.p1 ~= nil)))
  T.eq(r.hit, nil, "no contact")
  T.eq(#aborts, 0, "no abort")
  -- (0.4.5 PD: or the return into the gap behind 702, 701 alone)
  local g1 = starts[1] and starts[1].gap
  T.ok(#starts == 0 or r.p1 ~= nil and (starts[1].ids == 2 or starts[1].ids == 1 and type(g1) == "table"
    and g1.front == 702), "one pass of both, a gap return, or none")
  -- (none: held for the sight, its need of both cars within SIGHT_HYST of trackRange)
  T.ok(#starts > 0 or #passes(r.game, r.ev0, "skip", "sight") >= 1, "no start: held \"sight\" " .. trail(r.game))
end)

-- 701 and a second car 60 m ahead of it at the same speed (out of the return's reach at the return time, but its
-- stopping point now short of the return's end: the committed rounds would stop behind it in the oncoming lane):
-- both passed as one group, no abort. (0.4.5 PD) Or 701 alone, back into the gap behind 702 (the committed rounds
-- follow 702 by its motion, not its stopping point as a wall).
T.test("vown pass PA: two cars 60 m apart at the same speed -> a gap return or one pass of both, no abort", function()
  local r = run({segments = {{len = 2500}}, speed = 16, maxS = 45,
    cars = function(_, line) return {laneCar(701, line, 25, 15.7), laneCar(702, line, 85, 15.7)} end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  local starts, aborts = passes(r.game, r.ev0, "start"), passes(r.game, r.ev0, "abort")
  local s1, a1 = starts[1], aborts[1]
  io.write(string.format("vown pass PA: two cars 60 m apart: %d starts (ids %s, need %s sight %s), %d aborts (%s, need %s "
    .. "sight %s t %s), done %s\n", #starts, tostring(s1 and s1.ids), tostring(s1 and s1.need), tostring(s1 and s1.sight),
    #aborts, tostring(a1 and a1.why), tostring(a1 and a1.need), tostring(a1 and a1.sight), tostring(a1 and a1.t),
    tostring(r.p1 ~= nil)))
  T.eq(r.hit, nil, "no contact")
  T.eq(#aborts, 0, "no abort")
  local g1 = starts[1] and starts[1].gap
  T.ok(r.p1 ~= nil and starts[1] and (starts[1].ids == 2 or starts[1].ids == 1 and type(g1) == "table"
    and g1.front == 702), "one pass of both or a gap return behind 702")
end)

-- 0.4.5 PD (Codex review of PA, Major): a long platoon on a straight with no oncoming car, 801-804 at 25 / 85 /
-- 145 / 205 m ahead at 15.7 m/s. Before, the group grew car by car (the next car's emergency stopping point now,
-- fearless/guard leadStop, short of the return's end) until the plan's horizon refused it: no start at all. Now
-- the return comes into the gap behind the next car when it fits there (the own front the follow gap behind its
-- rear at the return time, its motion predicted): 801 passed, back in front of it, then following 802.
-- o = {speeds (per car, default 15.7, a number or function(t)), at (the cars' s), more (extra cars),
-- maxS, label, stay (s after the pass done), speed (the own car's at the start, default 16)}.
local function gapPlatoon(o)
  o = o or {}
  local at = o.at or {25, 85, 145, 205}
  local r = run({segments = {{len = 3000}}, speed = o.speed or 16, maxS = o.maxS or 45,
    cars = function(game, line, back, Lb)
      local out = {}
      for k, s in ipairs(at) do
        out[#out + 1] = laneCar(800 + k, line, s, o.speeds and o.speeds[k] or 15.7)
      end
      for _, c in ipairs(o.more and o.more(game, line, back, Lb) or {}) do out[#out + 1] = c end
      return out
    end,
    onFrame = function(game, st, rr)
      local b = o.more and FT.boxes(rr.F)[901]
      if b and not rr.metT and b.y < game.car.y then rr.metT = game.t end
      if st and st.pass and not rr.metT then rr.early = true end
      if rr.p1 and not rr.p1Frame then rr.p1Frame = game.frame end
      if rr.p1 and st then
        rr.leads = rr.leads or {}
        local lid = st.lead and st.lead.id
        if lid ~= nil then rr.leads[lid] = true end
        local own, b2 = ownBox(game), FT.boxes(rr.F)[802]
        if b2 then
          local g = (b2.x - own.x) * cos(b2.yaw) + (b2.y - own.y) * sin(b2.yaw) - own.hl - b2.hl
          if g > -2 then rr.ahead802 = min(rr.ahead802 or huge, g) end
        end
      end
      if o.onFrame then o.onFrame(game, st, rr) end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + (o.stay or 4) end})
  local starts, aborts = passes(r.game, r.ev0, "start"), passes(r.game, r.ev0, "abort")
  local whys = {}
  for _, a in ipairs(aborts) do whys[#whys + 1] = tostring(a.why) .. "/" .. tostring(a.car or a.lead) end
  local s = starts[1]
  local gp = s and s.gap
  local sk, skipWhys = {}, {}
  for _, e in ipairs(passes(r.game, r.ev0, "skip")) do
    local key = tostring(e.why) .. (e.sub and ("/" .. tostring(e.sub)) or "")
    sk[key] = (sk[key] or 0) + 1
  end
  for key, n in pairs(sk) do skipWhys[#skipWhys + 1] = key .. " x" .. n end
  table.sort(skipWhys)
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" then
      skipWhys[#skipWhys + 1] = string.format("[%s %s t%s ids %s %s %s mA %s mB %s whyB %s carB %s v %s]",
        tostring(x.phase), tostring(x.why), tostring(e.t or x.t), tostring(x.ids), tostring(x.car or x.lead or ""),
        tostring(x.choice), tostring(x.marginA) .. "/" .. tostring(x.carA), tostring(x.marginB), tostring(x.whyB), tostring(x.carB),
        tostring(x.v))
    end
  end
  local leads = {}
  for id in pairs(r.leads or {}) do leads[#leads + 1] = tostring(id) end
  table.sort(leads)
  -- the guard's brakes before the first pass's done (after it: the next pass's or the follow's)
  r.brakeTs = {}
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    if e.rec.action == "brake" then
      r.brakeTs[#r.brakeTs + 1] = string.format("frame %d/%s v %s", e.frame, tostring(e.rec.id), tostring(e.rec.v))
      if r.p1Frame and e.frame <= r.p1Frame then r.brakesIn = (r.brakesIn or 0) + 1 end
    end
  end
  io.write(string.format("vown pass PD: %s: done frame %s t %s, back ahead of 801 %s m, guard brakes at %s, veh_ms %.3f\n",
    o.label or "platoon", tostring(r.p1Frame), tostring(r.p1 and r.p1.t), tostring(r.retGap), table.concat(r.brakeTs, " "), r.vehMs))
  io.write(string.format("vown pass PD: %s: %d starts, %d aborts (%s), first start ids %s (gap front %s dFront %s "
    .. "dRear %s, platoon %s) dPass %s tPass %s need %s sight %s, done %s, leads after %s, least gap to 802 after %s, "
    .. "guard brakes %d, met %s, early %s, skips %s\n", o.label or "platoon", #starts, #aborts, table.concat(whys, " "),
    tostring(s and s.ids), tostring(gp and gp.front), tostring(gp and gp.dFront), tostring(gp and gp.dRear),
    tostring(gp and gp.cars), tostring(s and s.dPass), tostring(s and s.tPass), tostring(s and s.need),
    tostring(s and s.sight), tostring(r.p1 ~= nil), table.concat(leads, ","), tostring(r.ahead802),
    #guardEvents(r.game, "brake", r.ev0), tostring(r.metT), tostring(r.early), table.concat(skipWhys, " ")))
  -- the first pass's own records up to its end: the starts before it, its locks and its end
  r.first = {starts = 0, locks = {}}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local ph = e.rec.phase
    if r.first.ended then break end
    if ph == "start" then r.first.starts = r.first.starts + 1 end
    if ph == "lock" then r.first.locks[#r.first.locks + 1] = tostring(e.rec.choice) end
    if r.first.starts > 0 and (ph == "done" or ph == "back" or ph == "abort" or ph == "none") then r.first.ended = ph end
  end
  T.eq(r.hit, nil, "no contact")
  return r, starts, aborts
end

for _, case in ipairs({
  {name = "a respawn beyond the gap front does not interrupt the return", why = "gap_front_skip"},
  {name = "a persistent young return conflict aborts before the divider", why = "young_skip"}
}) do
  T.test("vown pass q77: " .. case.name, function()
    local beyond = case.why == "gap_front_skip"
    local r, starts, aborts = gapPlatoon({label = case.name, maxS = 35, stay = 0.1,
      more = function(_, line, back, Lb)
        return {oncomingCar(901, back, Lb, 500, 20), laneCar(899, line, -150, 0)}
      end,
      onFrame = function(game, st, rr)
        local ps = st and st.pass
        if rr.spawned and not rr.firstSeen then
          local tr = st.traffic and st.traffic.tracks[899]
          if tr and tr.gen ~= rr.oldGen then rr.firstSeen = tr.first end
        end
        if rr.spawned or not (ps and ps.plan.gap and not ps.crossed) then return end
        local V = vown(game).debugVeh()
        local P = game.venv.require("fearless/path")
        local pr = P.project(st.path, game.car.x, game.car.y)
        local _, s1 = V.passInterval(st.path, pr.s, V.passView(ps.plan, st.path))
        if not s1 then return end
        local q = P.pointAt(st.path, s1 - st.dims.front)
        local front = FT.boxes(rr.F)[ps.plan.gap.front]
        local spawnAt = beyond and q.y or front.y - 16
        T.eq(spawnAt > front.y, beyond, "the spawn is on the intended side of the gap front")
        local tr = st.traffic.tracks[899]
        rr.oldGen, rr.passT0 = tr and tr.gen, ps.t0
        FT.respawn(rr.F, 899, spawnAt)
        rr.spawned = game.t
        rr.F.byId(899).speed = beyond and function(t) return t < rr.spawned + 0.18 and 0 or 18 end or 13
      end})
    T.ok(r.spawned and starts[1] and starts[1].gap, "the car respawned during a gap pass")
    -- (q126: a far respawn counts as driving from its first sample, so it may be no conflict at all)
    local skips = passes(r.game, r.ev0, "return_check", case.why)
    if not beyond or skips[1] then T.eq(skips[1] and skips[1].car, 899, "the respawned car was initially excluded") end
    if beyond then
      T.eq(#aborts, 0, "no abort")
      T.eq(r.first.ended, "done", "the gap pass completed")
    else
      local ab = aborts[1]
      T.ok(r.firstSeen, "the respawned generation's first observation was captured")
      T.ok(ab and ab.crossed == false, "the persistent conflict aborted before the divider")
      local age = r.passT0 + ab.t - r.firstSeen
      local grace = vown(r.game).debugVeh().PASS_RETURN_GRACE
      -- (q86) The abort log rounds time to hundredths of a second.
      T.ok(age + 0.005 + 1e-9 >= grace, string.format("abort %.3f s after the track was first seen", age))
      T.eq(ab and ab.car, 899, "the same return car")
      T.eq(ab and ab.why, "return_car", "the reservation's abort reason")
    end
  end)
end

T.test("vown pass q86: a car beyond the gap front is skipped only in the return lane", function()
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P = game.venv.require("fearless/path")
  st.path = P.build({{x = 0, y = 0, z = 0, hw = 3.5}, {x = 0, y = 150, z = 0, hw = 3.5}})
  for _, p in ipairs(st.path.pts) do p.lf, p.lb = 1, 1 end
  local front = {id = 801, x = -1.65, y = 40, speed = 15, t = st.t}
  local car = {id = 802, x = -1.65, y = 55, speed = 10, t = st.t, cosPsi = 1, class = "lead"}
  st.traffic = {tracks = {[front.id] = front, [car.id] = car}}
  local plan = {gap = {front = front.id}, cars = {{d = -1.65}}, laneHalf = 1.75, rhd = true}
  T.eq(V.passReturnSkip(plan, car, 0.5, 2, 3), "gap_front_skip", "car ahead in the return lane")
  car.x = 1.65
  T.eq(V.passReturnSkip(plan, car, 0.5, 2, 3), nil, "car ahead in the passing lane")
end)

T.test("vown pass q117: a far conflict with a passed car is no abort while the divider is far, an oncoming car or "
  .. "a near conflict is", function()
  local game = newGame({})
  startOwn(game)
  local V = vown(game).debugVeh()
  local plan = {ids = {801, 802}}
  T.ok(V.passFarSkip(plan, 801, 5.3, 2.5), "a passed car 5.3 s ahead, the line 2.5 s away: goes on")
  T.ok(V.passFarSkip(plan, 802, 9.5, 4.8), "the second passed car")
  T.ok(not V.passFarSkip(plan, 801, 2.9, 2.5), "a conflict within 3 s: abort")
  T.ok(not V.passFarSkip(plan, 801, 5.3, 0.6), "the line 0.6 s away: the last check stays strict")
  T.ok(not V.passFarSkip(plan, 900, 5.3, 2.5), "a car that is not being passed (oncoming): abort")
  T.ok(not V.passFarSkip(plan, nil, 5.3, 2.5), "no car: abort")
end)

T.test("vown pass q77: bold sight with no oncoming car gives the group priority over a seen gap", function()
  local r, starts, aborts = gapPlatoon({label = "q77 bold group", at = {25, 60, 95}, maxS = 35, stay = 0.1})
  local s = starts[1]
  T.ok(s and s.ids == 3 and s.gap == nil, "all three cars passed in one group")
  T.eq(s.sight_by, "bold", "the group used the bold sight")
  T.ok(#passes(r.game, r.ev0, "prep", "bold_group") > 0, "the group won the planning choice")
  T.eq(#aborts, 0, "no abort")
  T.eq(r.first.ended, "done", "the group pass completed")
end)

-- (q92) PC log 6.12.: a bold pass with sight 290 m (hard minimum 69 m) was given up 0.48 s in, when a car that had
-- just appeared had no velocity yet (oncFree false for a sample). A committed bold pass now gives such a track
-- PASS_RETURN_GRACE, on our side of the divider only.
local function voidedGroup(span)
  local r, starts, aborts = gapPlatoon({label = "q92 unclear " .. span, at = {25, 60, 95}, maxS = 35, stay = 0.1,
    onFrame = function(game, st, rr)
      if rr.voidT or not (st and st.pass and not st.pass.crossed) then return end
      rr.voidT = game.t
      local RS = vown(game).debugVeh().RS
      local real = RS.oncFree
      RS.oncFree = function(...) return game.t - rr.voidT > span and real(...) end
      -- the pass rests on the bold sight (the platoon's committed needs alone would be "seen" or "trust")
      RS.sightNeed, RS.sightNeedSpawn = function() return 2000 end, function() return 1000 end
    end})
  T.eq(starts[1] and starts[1].sight_by, "bold", "a bold start")
  T.ok(r.voidT, "the unclear track came in after the start")
  return r, aborts
end

T.test("vown pass q92: a track unclear for 0.2 s does not end a committed bold pass", function()
  local r, aborts = voidedGroup(0.2)
  T.ok(#passes(r.game, r.ev0, "return_check", "free_grace") > 0, "the grace was used")
  T.eq(#aborts, 0, "no abort")
  T.eq(r.first.ended, "done", "the pass completed")
end)

T.test("vown pass q92: a track that stays unclear ends the bold pass before the divider", function()
  local _, aborts = voidedGroup(30)
  local ab = aborts[1]
  T.eq(ab and ab.why, "sight", "given up")
  T.eq(ab and ab.boldWhy, "free", "the log names the condition")
  T.eq(ab and ab.crossed, false, "before the divider")
end)

T.test("vown pass PD: a platoon of four 60 m apart, no oncoming car -> returns into the gap behind 802, follows it",
  function()
    local r, starts, aborts = gapPlatoon()
    local VV = vown(r.game).debugVeh()
    io.write(string.format("vown pass PD: platoon: passTrackProf builds %s reuses %s, veh_ms peak %.3f\n",
      tostring(VV.ptpBuilds), tostring(VV.ptpReuses), r.vehMs))
    T.eq(#aborts, 0, "no abort")
    T.ok(#starts >= 1 and r.p1 ~= nil, "a pass started and done")
    local s = starts[1]
    T.ok(s and s.ids == 1 and type(s.gap) == "table" and s.gap.front == 802,
      "the first start passes 801 alone into the gap before 802: ids " .. tostring(s and s.ids))
    T.ok(s and s.gap and s.gap.dFront and s.gap.dFront >= 4 and s.gap.dRear and s.gap.dRear >= 5,
      "the gap's margins logged: " .. tostring(s and s.gap and s.gap.dFront) .. " / "
      .. tostring(s and s.gap and s.gap.dRear))
    T.ok(r.gap[801] and r.gap[801] >= 0.4, string.format("801 passed clear: %.2f m", r.gap[801] or -1))
    T.eq(r.first.starts, 1, "one start for the first pass")
    T.eq(r.first.ended, "done", "the first pass done")
    T.eq(#r.first.locks, 0, "no lock of (b) or none: " .. table.concat(r.first.locks, ","))
    T.eq(r.brakesIn or 0, 0, "no guard brake during the pass")
    T.ok(r.retGap and r.retGap >= 5, string.format("back ahead of 801 by at least passGap: %.2f m", r.retGap or -1))
    T.ok(r.leads and r.leads[802], "then following 802")
    T.ok(r.ahead802 and r.ahead802 >= 4, string.format("behind 802 by at least minGap: %.2f m", r.ahead802 or -1))
  end)

-- Gaps too short for the own body and both margins (four cars 25 m apart): the PA group pass or no start, never
-- a start / abort loop.
-- 0.4.10 game test 4.12. 20:02:51 (Finding A): a gap return into the slot behind 51703 (gap {cars 1, platoon
-- 2}); the gap's front car braked from 24 to 11 m/s at ~2.6 m/s^2 while the own car, out at 43 m/s, closed in on
-- it. The slot's target (fearless/guard slotV) closed at GAP_BRAKE relative to the front car's speed now, so the
-- own car needed GAP_BRAKE plus the front car's braking: it closed to 1.9 m at 14 m/s, the pass done late. Now the
-- slot's braking curve counts the front car's observed braking. 801 and 802 at 23 m/s 74 m apart, the own car
-- at 23 m/s, a slow car (11 m/s) far ahead; 802 (the gap's front car) brakes at 2.6 m/s^2 to 11 m/s DB s after
-- the start, 801 1 s later: no contact and never within 3 m of 802 (until a pass of 802 itself).
for _, DB in ipairs({2, 3, 4, 5}) do
  T.test("vown pass 0.4.10 A: the gap's front car brakes " .. DB .. " s after the start -> never within 3 m of it",
    function()
      local W = {}
      local function v802(t)
        if not W.tB or t < W.tB then return 23 end
        return max(11, 23 - 2.6 * (t - W.tB))
      end
      -- (the passed car follows it down 1 s later: the scripted cars do not brake for the own car)
      local function v801(t)
        if not W.tB or t < W.tB + 1 then return 23 end
        return max(11, 23 - 2.6 * (t - W.tB - 1))
      end
      local r, starts = gapPlatoon({label = "front brakes " .. DB, at = {25, 99, 400}, speeds = {v801, v802, 11},
        speed = 23, stay = 6,
        onFrame = function(game, st, rr)
          if st and st.pass and not W.tS then W.tS, W.tB = game.t, game.t + DB end
          if not W.tS or W.stop then return end
          -- (until a pass of 802 itself: alongside it then is that pass's)
          for _, id in ipairs(st and st.pass and st.pass.plan and st.pass.plan.ids or {}) do
            if tostring(id):find("802") then W.stop = game.t end
          end
          if W.stop then return end
          local own, b2 = ownBox(game), FT.boxes(rr.F)[802]
          if b2 then
            local g = (b2.x - own.x) * cos(b2.yaw) + (b2.y - own.y) * sin(b2.yaw) - own.hl - b2.hl
            if g > -2 and g < (W.least or huge) then
              W.least, W.at = g, string.format("t %.2f v %.1f x %.2f", game.t, FC.speed(game.car), own.x)
            end
          end
        end})
      local s = starts[1]
      io.write(string.format("vown pass 0.4.10 A %s: first start ids %s gap front %s, ended %s, least gap to 802 "
        .. "%s at %s (until %s)\n", tostring(DB), tostring(s and s.ids), tostring(s and s.gap and s.gap.front),
        tostring(r.first.ended), tostring(W.least), tostring(W.at), tostring(W.stop)))
      T.ok(#starts >= 1, "a pass started")
      T.ok(W.least and W.least >= 3, "never within 3 m of 802: " .. tostring(W.least) .. " " .. tostring(W.at))
    end)
end

T.test("vown pass PD: a platoon of four 25 m apart -> the group pass or no start, no abort", function()
  local r, starts, aborts = gapPlatoon({at = {25, 50, 75, 100}, label = "four 25 m apart", maxS = 40})
  T.eq(#aborts, 0, "no abort")
  local s = starts[1]
  T.ok(s == nil or (s.gap == nil and s.ids == 4 and r.p1 ~= nil),
    "the whole group passed or no start: ids " .. tostring(s and s.ids) .. " gap " .. tostring(s and s.gap))
end)

-- 0.4.7 pass-047 3 (d2 (a), 16:24-16:25: "AI ei uskalla leveammalla asfalttitiellakaan lahtea ohittamaan letkaa"):
-- a platoon of four at 16 m/s, bumper gaps 11 / 14 / 17 m, a clear straight (sight at the 600 m cap), no
-- oncoming car. Before: no gap fits a return and MAX_CARS 3 refused the 4th, horizon "queue" (a 4-car plan's
-- classic need ~700 m was beyond trackRange too). Now MAX_CARS_MOVING 5 and the bold need: the whole platoon.
local D2A = {25, 25 + 4.5 + 11, 25 + 9 + 25, 25 + 13.5 + 42}
T.test("vown pass 0.4.7: the d2 platoon of four at 16 m/s, bumper gaps 11-17 m, no oncoming car -> the whole "
  .. "platoon passed, no contact", function()
  local r, starts = gapPlatoon({at = D2A, speeds = {16, 16, 16, 16}, label = "d2 four", maxS = 60})
  local s = starts[1]
  T.ok(s and s.ids == 4 and s.gap == nil, "one pass of all four: ids " .. tostring(s and s.ids))
  T.ok(r.p1 ~= nil, "done")
  for id = 801, 804 do
    T.ok(r.gap[id] == nil or r.gap[id] >= vown(r.game).debugVeh().style().passSideGap - 0.05,
      string.format("%d passed clear: %.2f m", id, r.gap[id] or -1))
  end
  T.ok(r.retGap and r.retGap >= 5, string.format("back ahead of the platoon by at least passGap: %.2f m",
    r.retGap or -1))
end)

-- The same platoon with an oncoming car at 20 m/s due inside the pass's window: no start, or one whose
-- meeting RS.check / validate accepted, the body gap to it at least the style's oncomingGap.
T.test("vown pass 0.4.7: the d2 platoon of four, an oncoming car due inside the window -> no start or the "
  .. "meeting clear by oncomingGap", function()
  local r, starts = gapPlatoon({at = D2A, speeds = {16, 16, 16, 16}, label = "d2 four, oncoming at 700", maxS = 50,
    more = function(_, _, back, Lb) return {oncomingCar(901, back, Lb, 700, 20)} end})
  local s = starts[1]
  io.write(string.format("vown pass 0.4.7: d2 four, oncoming: start ids %s, early %s, least gap to 901 %s\n",
    tostring(s and s.ids), tostring(r.early), tostring(r.gap[901])))
  T.ok(s == nil or not r.early or (r.gap[901] or huge) >= vown(r.game).debugVeh().style().oncomingGap,
    string.format("no start before the meeting or met clear by oncomingGap: %s", tostring(r.gap[901])))
end)

-- An oncoming car (20 m/s, 500 m ahead) that leaves room for the gap return behind 802 but not for a pass of
-- the whole platoon: the gap return before it, no abort, met clear.
T.test("vown pass PD: the four-car platoon, an oncoming car with room for the gap return only -> the gap return",
  function()
    local r, starts, aborts = gapPlatoon({label = "oncoming at 500", maxS = 45, more = function(_, _, back, Lb)
      return {oncomingCar(901, back, Lb, 500, 20)}
    end})
    T.eq(#aborts, 0, "no abort")
    local s = starts[1]
    T.ok(s and s.ids == 1 and s.gap and s.gap.front == 802, "the gap return: ids " .. tostring(s and s.ids))
    T.ok(r.early, "started before the oncoming car went by")
    T.ok(r.gap[901] == nil or r.gap[901] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[901] or -1))
  end)

-- 802 brakes hard (6 m/s^2 to 5 m/s) while the own car returns into the gap in front of 801: no contact (the
-- normal follow and the guard).
T.test("vown pass PD: 802 brakes hard during the gap return -> no contact", function()
  local tB = nil
  local function v802(t)
    if not tB then return 15.7 end
    return max(5, 15.7 - 6 * (t - tB))
  end
  local r, _, aborts = gapPlatoon({label = "802 brakes", speeds = {15.7, v802, 15.7, 15.7}, stay = 6,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if ps and ps.crossed and not tB and game.t > (rr.p0 and rr.p0.t or huge) + 1.5 then tB = game.t end
    end})
  T.ok(tB ~= nil, "802 braked during the pass: t " .. tostring(tB))
  -- (0.4.8 N2b) no abort of the gap return's cars (801, 802). With the N2b floor the car no longer crawls out in
  -- the oncoming lane after the way back behind 801, so the run continues into a later pass of 803; that pass's
  -- 0.02 s "no_exit" start-abort, with no contact, is not this test's subject (queued separately).
  local own = {}
  for _, a in ipairs(aborts) do
    if a.id == 801 or a.id == 802 then own[#own + 1] = tostring(a.why) .. "/" .. tostring(a.id) end
  end
  T.eq(#own, 0, "no abort of the gap return's cars: " .. table.concat(own, " "))
  T.ok(r.first.ended == "done" or r.first.ended == "back", "the gap return done or the way back behind 801: "
    .. tostring(r.first.ended))
  T.ok(r.gap[802] == nil or r.gap[802] >= 0.2, string.format("802 kept clear: %.2f m", r.gap[802] or -1))
end)

-- 0.4.5 PD review (Codex, Critical): the passed car's rear gap at the gap return. The four-car platoon; 802
-- brakes at 10 m/s^2 to a stop 9.5 s into the run, 801 brakes at 8 m/s^2 0.4 s after the own car starts
-- braking. Before, the plan checked only the front gap and the return ended ~2 m ahead of 801: 801 hit the own
-- rear. Now the return needs the rear gap too (max(passGap, vR REAR_T)): no contact.
T.test("vown pass PD: 802 brakes to a stop after the gap return, 801 follows -> no contact", function()
  local tB, tOwn, vB = nil, nil, nil
  local function v802(t)
    if not tB or t < tB then return 15.7 end
    return max(0, 15.7 - 10 * (t - tB))
  end
  local function v801(t)
    if not tOwn or t < tOwn + 0.4 then return 15.7 end
    return max(0, 15.7 - 8 * (t - tOwn - 0.4))
  end
  local r, starts, aborts = gapPlatoon({label = "802 stops, 801 follows", speeds = {v801, v802, 15.7, 15.7}, stay = 8,
    onFrame = function(game, _, rr)
      if not tB then tB = rr.t0 + 9.5 end
      local v = FC.speed(game.car)
      if tB and game.t >= tB and not vB then vB = v end
      if vB and not tOwn and v < vB - 1 then tOwn = game.t end
    end})
  local s = starts[1]
  io.write(string.format("vown pass PD: 802 stops: start ids %s gap %s dRear %s, 802 brakes at %s, own at %s, "
    .. "aborts %d\n", tostring(s and s.ids), tostring(s and s.gap and s.gap.front), tostring(s and s.gap
    and s.gap.dRear), tostring(tB), tostring(tOwn), #aborts))
  T.ok(s == nil or s.gap == nil or (s.gap.dRear and s.gap.dRear >= 5), "a gap return keeps the rear gap")
end)

-- 0.4.5 PD review (Codex, Major): a car moving ahead of the gap's front car beside the pass line (803 at 14 m/s
-- near the centre line, 10 m ahead of 802) is no car of the platoon the acceptance may skip: no start, or a start
-- that is not aborted.
T.test("vown pass PD: a car near the centre line ahead of the gap's front car -> no start or no abort", function()
  local r, starts, aborts = gapPlatoon({label = "803 near the centre line", at = {25, 85}, maxS = 30,
    more = function(_, line)
      local c = laneCar(803, line, 85 + 4.5 + 10, 14)
      c.offset = 0.9
      return {c}
    end})
  T.eq(#aborts, 0, "no abort")
  T.ok(r.first.starts <= 1 and r.first.ended ~= "abort", "the first pass: one start, not aborted: "
    .. tostring(r.first.ended))
end)

-- 0.4.5 PD review (Codex, Major): two cars 25 / 53 m ahead at 11 m/s (a 23.5 m bumper gap): the gap return
-- behind the second one was refused (the plan's horizon), so the second one joined the group: one pass of both as
-- on ea147eb. 0.4.7 pass-047 5, 2: the gap return's slot model (the gap's follow distance, braking into it at
-- GAP_BRAKE) fits it: a single-car gap return into the 23.5 m gap, done, no abort, no contact. 0.4.7 pass-047 6d
-- (the senior's decision): the group pass comes first when it is feasible, the gap return is its fallback (a
-- 1-car return into a gap this short vanished when its front car braked, the C1 sweep): one pass of both again.
T.test("vown pass PD: two cars 28 m apart at 11 m/s -> one pass of both (the group first), the gap return its "
  .. "fallback", function()
  local r, starts, aborts = gapPlatoon({label = "two at 11 m/s", at = {25, 53}, speeds = {11, 11}, maxS = 32})
  T.eq(#aborts, 0, "no abort")
  local s = starts[1]
  T.ok(s and s.ids == 2 and s.gap == nil, "one pass of both: ids " .. tostring(s and s.ids))
  T.ok(r.p1 ~= nil, "done")
end)

-- 0.4.7 pass-047 5, 2 (gap return at the customer's level): two cars 31 / 34 m apart at 11 m/s, own 16 m/s. The
-- gap return's track held the follow bound to 802 at the comfort target's boundGap (leadDecelMax 10, ~47 m at
-- 25 m/s): the plan slowed to 802's speed while still out, need 742 / 598 m (sight ~598), tOut 20.4 / 15.9 s. Now
-- it holds the slot at the gap's follow distance braking into it at GAP_BRAKE (fearless/guard slotV): a single-car
-- gap return with a need under the sight, no contact, no guard brake from the start until after the done (the
-- following eases back to its normal gap, VEH.gapEase). 0.4.7 pass-047 6d (the senior's decision): the group pass
-- comes first when it is feasible (here: no oncoming car, within the sight), the gap return its fallback: one
-- pass of both, the same bounds.
for _, D in ipairs({31, 34}) do
  T.test("vown pass PD: two cars " .. D .. " m apart at 11 m/s -> one pass of both (the group first) within the "
    .. "sight, no guard brake", function()
    local W = {}
    local r, starts = gapPlatoon({label = "two " .. D .. " at 11", at = {25, 25 + D}, speeds = {11, 11}, maxS = 32,
      stay = 6, onFrame = function(game, st)
        local v = sqrt(game.car.vx ^ 2 + game.car.vy ^ 2)
        if st and st.pass and st.pass.done and not W.done then W.done = game.frame end
        if W.done and not W.next and st and st.pass and not st.pass.done then W.next = game.frame end
        if W.done and not W.next and W.v and game.t > W.t then W.aMin = min(W.aMin or 0, (v - W.v) / (game.t - W.t)) end
        W.v, W.t = v, game.t
      end})
    local s = starts[1]
    local np = s and s.np
    local brakes = 0
    for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
      if e.rec.action == "brake" and (not W.next or e.frame < W.next) then brakes = brakes + 1 end
    end
    io.write(string.format("vown pass PD: two %d at 11: need %s sight %s tOut %s, done %s, least accel after %s, "
      .. "guard brakes %d\n", D, tostring(s and s.need), tostring(s and s.sight), tostring(np and np.tOut),
      tostring(r.p1 and r.p1.t), tostring(W.aMin), brakes))
    T.ok(s and s.ids == 2 and s.gap == nil, "one pass of both: ids " .. tostring(s and s.ids))
    T.ok(s and type(s.need) == "number" and type(s.sight) == "number" and s.need < s.sight - 50, "the need well under the sight: "
      .. tostring(s and s.need) .. " / " .. tostring(s and s.sight))
    T.ok(np and type(np.tOut) == "number" and np.tOut < 12, "out under 12 s: " .. tostring(np and np.tOut))
    T.ok(r.p1 ~= nil, "done")
    T.eq(brakes, 0, "no guard brake from the start until the next pass")
  end)
end

-- 0.4.7 pass-047 6b C1 (Codex, Critical): two cars 31 m apart at 11 m/s (the gap return into the gap before 802),
-- an oncoming car 700 m ahead at 20 m/s; the front one (802) brakes at 4 m/s^2 to a stop DT s after the start, the
-- rear one (801) 0.5 s later. Before, the way back behind 801 ("b") was locked and kept with its speed cap after it
-- no longer passed its check (the own car already ahead of 801): the own car slowed to a stop in the oncoming lane
-- and the oncoming car hit it (t ~29 s). Now the lock drops and the choice is made anew: the return into the
-- current gap before 801. Never below 1 m/s in the oncoming lane, back in the own lane, no contact.
-- (0.4.7 pass-047 6d) the sweep DT 1.5..3.5 s: the 1-car gap return into the 7.5 m gap before 802 stood in the
-- oncoming lane or was hit at 6 of 9 values (the gap vanishes when 802 brakes); 0.4.6 passed both cars as a group
-- at every value. Now the group pass comes first when it is feasible, the gap return is the fallback.
for DT = 1.5, 3.5, 0.25 do
  T.test("vown pass 0.4.7 C1: the gap front brakes " .. DT .. " s after the start, the passed car 0.5 s later, an "
    .. "oncoming car -> no stop in the oncoming lane, back in the own lane, no contact", function()
    local tB = nil
    local function v802(t)
      if not tB or t < tB then return 11 end
      return max(0, 11 - 4 * (t - tB))
    end
    local function v801(t)
      if not tB or t < tB + 0.5 then return 11 end
      return max(0, 11 - 4 * (t - tB - 0.5))
    end
    local W = {}
    local r, starts = gapPlatoon({label = "C1 brake " .. DT, at = {25, 56}, speeds = {v801, v802}, maxS = 40,
      stay = 4, more = function(_, _, back, Lb) return {oncomingCar(901, back, Lb, 700, 20)} end,
      onFrame = function(game, st, rr)
        local ps = st and st.pass
        if ps and not tB then tB = game.t + DT end
        local own = ownBox(game)
        -- the body over the centre line (x < 0), or partly out while the pass is live (x < 0.6)
        if tB and own.x < (ps and 0.6 or 0) and FC.speed(game.car) < 1 and not W.stood then
          local b1 = FT.boxes(rr.F)[801]
          W.stood = string.format("t %.2f x %.2f pass %s choice %s ahead of 801 %.1f", game.t, own.x,
            tostring(ps and not ps.done), tostring(ps and ps.choice), b1 and game.car.y - b1.y or -99)
        end
        W.x = own.x
      end})
    local ends = {}
    for _, e in ipairs(events(r.game, "pass", r.ev0)) do
      local ph = e.rec.phase
      if ph == "unlock" or ph == "back" or ph == "done" or ph == "abort" then
        ends[#ends + 1] = tostring(ph) .. "/" .. tostring(e.rec.why or e.rec.choice)
      end
    end
    io.write(string.format("vown pass 0.4.7 C1 %s: starts %d, first ended %s, locks %s, ends %s, stood %s, "
      .. "end x %.2f\n", tostring(DT), #starts, tostring(r.first.ended), table.concat(r.first.locks, ","),
      table.concat(ends, " "), tostring(W.stood), W.x or -9))
    T.ok(#starts >= 1, "a pass started")
    T.eq(r.hit, nil, "no contact")
    T.eq(W.stood, nil, "never below 1 m/s in the oncoming lane")
    T.ok(W.x and W.x > 1.0, "ends in its own lane: x " .. tostring(W.x))
  end)
end

-- 0.4.7 pass-047 6e X-C1 (Codex, Critical): the C1 pair (11 m/s, 31 m apart), 802 brakes at 4 m/s^2 to a stop
-- 2.5 s after the first pass record (as the C1 sweep; 4.70 s into the run on f77959e), 801 0.5 s later; a tracked
-- oncoming car from 500 / 510 m at 20 m/s. Before, the group plan did not count the oncoming car (its model let
-- the group by) while the line's validate refused the group for it: the gap return started only after that
-- refusal (3.23 s), aborted "no_exit" and was hit (18.23 / 18.73 s); f77959e took the gap return at 2.18 s, no
-- contact. Now a group pass with a tracked oncoming car is not clean: the gap return no oncoming car meets first.
for _, ONC in ipairs({480, 500, 510}) do
  T.test("vown pass 0.4.7 X-C1: the C1 pair brakes 2.5 s after the start, a tracked oncoming car from " .. ONC
    .. " m -> no contact, back in the own lane", function()
    local tB = nil
    local function v802(t)
      if not tB or t < tB then return 11 end
      return max(0, 11 - 4 * (t - tB))
    end
    local function v801(t)
      if not tB or t < tB + 0.5 then return 11 end
      return max(0, 11 - 4 * (t - tB - 0.5))
    end
    local W = {}
    local r, starts = gapPlatoon({label = "X-C1 onc " .. ONC, at = {25, 56}, speeds = {v801, v802}, maxS = 40,
      stay = 4, more = function(_, _, back, Lb) return {oncomingCar(901, back, Lb, ONC, 20)} end,
      onFrame = function(game, st, rr)
        local ps = st and st.pass
        if ps and not tB then tB = game.t + 2.5 end
        local own = ownBox(game)
        if own.x < (ps and 0.6 or 0) and FC.speed(game.car) < 1 and not W.stood then
          W.stood = string.format("t %.2f x %.2f", game.t, own.x)
        end
        W.x = own.x
      end})
    local s = starts[1]
    local ends = {}
    for _, e in ipairs(events(r.game, "pass", r.ev0)) do
      local ph = e.rec.phase
      if ph == "start" or ph == "unlock" or ph == "back" or ph == "done" or ph == "abort" then
        ends[#ends + 1] = string.format("%s/%s@%.2f", tostring(ph), tostring(e.rec.why or e.rec.choice or e.rec.ids),
          (e.t or e.rec.t or 0) - r.t0)
      end
    end
    io.write(string.format("vown pass 0.4.7 X-C1 %d: first start ids %s gap %s, events %s, hit %s, stood %s, end x %.2f\n",
      ONC, tostring(s and s.ids), tostring(s and s.gap and s.gap.front), table.concat(ends, " "), tostring(r.hit),
      tostring(W.stood), W.x or -9))
    T.ok(#starts >= 1, "a pass started")
    T.eq(r.hit, nil, "no contact")
    T.eq(W.stood, nil, "never below 1 m/s in the oncoming lane")
    T.ok(W.x and W.x > 1.0, "ends in its own lane: x " .. tostring(W.x))
  end)
end

-- X-M1: the oncoming car starts outside tracking range. The bold group can
-- start, but the newly tracked oncoming conflict ends it before the divider.
for _, ONC in ipairs({725, 750, 775}) do
  T.test("vown pass q77 X-M1: an oncoming car from " .. ONC
    .. " m enters tracking range -> abort the bold group before the divider, then pass into the gap", function()
    local r, starts, aborts = gapPlatoon({label = "X-M1 onc " .. ONC, at = {25, 85}, maxS = 45,
      more = function(_, _, back, Lb) return {oncomingCar(901, back, Lb, ONC, 25)} end})
    local group, gap, ab = starts[1], starts[2], aborts[1]
    T.ok(group and group.ids == 2 and group.gap == nil and group.sight_by == "bold", "the bold group started first")
    T.eq(#aborts, 1, "one abort for the newly tracked conflict")
    T.ok(ab and ab.crossed == false and ab.car == 901, "the oncoming car aborted the group before the divider")
    T.ok(gap and gap.gap and gap.gap.front == 802, "the next start returned into the gap")
    T.ok(r.p1 ~= nil, "done")
    T.ok(r.gap[901] == nil or r.gap[901] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[901] or -1))
  end)
end

-- 0.4.7 int M4 (Codex, Major): the return into the gap braked hard in a same-speed queue (60 m apart at
-- 15.7 m/s). Start the oncoming car within tracking range so the first pass uses the gap: the lane mode's "late" slow cap (VEH.laneCapsStep) at the gap's
-- front car 802 (7-10 m/s, below 802's own speed) braked the car at -9.3 m/s^2 for 1.4 s; without it the slot's
-- braking (GAP_BRAKE 5) ended at the done 8 m/s over 802's speed and the ease's target stepped from the slot's 21.1
-- to 15.7 m/s (-8.9 m/s^2). Now, once the pass is done, no late cap for its front car while that car brakes less
-- than GAP_BACK_LEAD_A (VEH.gapBackId) and the ease's target drops no faster than the slot's braking: from the
-- done to 4 s after it the real deceleration at least -5.5 m/s^2 (GAP_BRAKE plus 10 % for the frame-to-frame
-- speed) and no late cap at 802, no guard brake, no contact, a gap to 802 of at least the slot's minGap. The cap
-- stays while the pass is live (the senior's fallback: the PD "802 brakes to a stop" platoon needs its earlier
-- braking; the return's own hard braking there is left, the least accel of the whole run is only printed).
for _, ONC in ipairs({550, 575}) do
  T.test("vown pass 0.4.7 int M4: the gap return (oncoming from " .. ONC .. " m): after the done no late cap "
    .. "at its front car and braking at most ~GAP_BRAKE", function()
    local W = {}
    local r, starts, aborts = gapPlatoon({label = "M4 onc " .. ONC, at = {25, 85}, maxS = 45,
      more = function(_, _, back, Lb) return {oncomingCar(901, back, Lb, ONC, 25)} end,
      onFrame = function(game, st)
        local v = sqrt(game.car.vx ^ 2 + game.car.vy ^ 2)
        if st and st.pass and not st.pass.done and not W.done then W.on = true end
        if st and st.pass and st.pass.done and not W.done then W.done, W.doneF = game.t, game.frame end
        if W.on and W.v and game.t > W.t and not (W.done and game.t > W.done + 4) then
          local a = (v - W.v) / (game.t - W.t)
          W.aMin = min(W.aMin or 0, a)
          if W.done and game.t > W.done then W.aDone = min(W.aDone or 0, a) end
          if W.done and st and st.lead and st.lead.id == 802 then W.gMin = min(W.gMin or 1e9, st.lead.gap or 1e9) end
        end
        W.v, W.t = v, game.t
      end})
    local s = starts[1]
    local brakes, caps, capsAll = 0, 0, 0
    for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
      if e.rec.action == "brake" then brakes = brakes + 1 end
    end
    for _, e in ipairs(events(r.game, "lane_slow", r.ev0)) do
      if e.rec.id == 802 and e.rec.why == "late" then
        capsAll = capsAll + 1
        if W.doneF and e.frame >= W.doneF then caps = caps + 1 end
      end
    end
    io.write(string.format("vown pass 0.4.7 int M4 %d: first gap %s, aborts %d, done %s, least accel %s (after the "
      .. "done %s), least gap to 802 after %s, late caps at 802 %d (after the done %d), guard brakes %d\n", ONC,
      tostring(s and s.gap and s.gap.front), #aborts, tostring(W.done), tostring(W.aMin), tostring(W.aDone),
      tostring(W.gMin), capsAll, caps, brakes))
    T.ok(s and s.gap and s.gap.front == 802, "the gap return behind 802")
    T.eq(#aborts, 0, "no abort")
    T.ok(W.done ~= nil, "done")
    T.ok(W.aDone and W.aDone >= -5.5, "the least deceleration after the done at least -5.5 m/s^2: " .. tostring(W.aDone))
    T.eq(caps, 0, "no late slow cap at 802 after the done")
    T.eq(brakes, 0, "no guard brake")
    T.eq(r.hit, nil, "no contact")
    T.ok(W.gMin and W.gMin >= 4, "the gap to 802 at least the slot's minGap: " .. tostring(W.gMin))
  end)
end

-- 0.4.7 pass-047 6e X-m1 (Codex, Minor): the gap returns first (st.passGapFirst, a refused group pass) only while
-- the refusal's cause holds: dropped with another lead, once the car the refusal named left the tracking, and
-- PASS_GAP_FIRST_T s after a refusal without a car. Before, it stayed on for the same lead after the oncoming car left.
T.test("vown pass 0.4.7 X-m1: the gap returns first only while the group's refusal's cause holds", function()
  local r = run({segments = {{len = 600}}, speed = 10, maxS = 0.5, cars = function() return {} end})
  local VV, st = vown(r.game).debugVeh(), vown(r.game).debugState()
  local grp = {id = 801, ids = {801, 802}, alts = {{id = 801, ids = {801}, gap = {front = 802}}}}
  local tracks = {[901] = {class = "oncoming"}}
  st.traffic = st.traffic or {}
  st.traffic.tracks = tracks
  VV.passGroupRefused(grp, "validate", 901)
  T.ok(VV.passGapFirstOn(801), "on while 901 is tracked")
  T.ok(not VV.passGapFirstOn(802), "dropped with another lead")
  VV.passGroupRefused(grp, "oncoming", 901)
  tracks[901] = nil
  T.ok(not VV.passGapFirstOn(801), "dropped once 901 left the tracking")
  VV.passGroupRefused(grp, "no_exit")
  T.ok(VV.passGapFirstOn(801), "a refusal without a car: on")
  st.t = st.t + VV.PASS_GAP_FIRST_T + 0.1
  T.ok(not VV.passGapFirstOn(801), "dropped PASS_GAP_FIRST_T s after it")
  VV.passGroupRefused(grp, "sight")
  T.ok(not VV.passGapFirstOn(801), "the sight retries the group")
end)

-- 0.4.5 PD review 2 (Codex, Critical 2 re-check): own 16 m/s, 801-804 at 25 / 85 / 145 / 205 m at 15.7 m/s.
-- 802 (the gap front) brakes at 10 m/s^2 to a stop 9.5 s after the pass start; 801 reacts only once the own
-- car is back in its lane ahead of it (x > 0.8 m) and brakes 0.4 s later at 8 m/s^2. Before, the own car
-- stopped for 802 with the comfort target's hard braking (~7 m/s^2) and 801 hit its rear at the return
-- (rear gap 2.20 m, t 14.70). Now the gap front's stop uses the room the own car has (VEH.gapRoom): no contact.
T.test("vown pass PD: the gap front stops during the return, the passed car reacts late -> no contact", function()
  local brake, seen = nil, nil
  local r = run({
    -- (0.4.7 pass-047 6d: maxS 16 -> 24: the group pass of all four is tried first and refused "no_exit" once,
    -- the gap return behind 802 starts ~4 s later)
    segments = {{len = 3000}}, speed = 16, maxS = 24,
    cars = function(_, line)
      return {
        laneCar(801, line, 25, function(t)
          return seen and max(0, 15.7 - 8 * max(0, t - seen - 0.4)) or 15.7
        end),
        laneCar(802, line, 85, function(t)
          return brake and max(0, 15.7 - 10 * (t - brake)) or 15.7
        end),
        laneCar(803, line, 145, 15.7), laneCar(804, line, 205, 15.7)
      }
    end,
    onFrame = function(g, st, rr)
      -- (6d: the first pass's crossing remembered: its record may give way to the next plan's before 9.5 s)
      if st and st.pass and st.pass.crossed then rr.crossed = true end
      if not brake and rr.crossed and rr.p0 and g.t > rr.p0.t + 9.5 then brake = g.t end
      local b = FT.boxes(rr.F)[801]
      if not seen and brake and g.car.x > 0.8 and b and aheadGap(ownBox(g), b) > 0 then seen = g.t end
    end
  })
  local first = passes(r.game, r.ev0, "start")[1]
  io.write(string.format("vown pass PD: gap front stops: start ids %s t %s done %s dRear %s, 802 brakes at %s, "
    .. "801 at %s, rear gap at the return %.2f m, %s\n", tostring(first and first.ids), tostring(r.p0 and r.p0.t),
    tostring(r.p1 and r.p1.t),
    tostring(first and first.gap
    and first.gap.dRear), tostring(brake), tostring(seen), r.retGap or -1, tostring(r.hit)))
  T.ok(brake ~= nil, "802 braked during the pass")
  T.ok(r.hit == nil, "no contact: " .. tostring(r.hit))
end)

-- 0.4.6 L (the decision latency, measured): a pass held by a far oncoming
-- car. Every acceptance (VEH.passAccept) and every evader decision taking
-- the pass's probe (ev.cur) is timed: the last refusal is the last round the
-- hold was closed ("oncoming", or "validate" for the same oncoming car still
-- meeting the line as it goes by), the start the round the pass began.
-- Between them: the retry's wait (fearless/evader: REPLAN_HZ while a pass
-- is held by a refusal that clears by itself, QUICK_REFUSE; RETRY_HZ 2
-- before, ~0.5 s) and the decision's ground probe (~0.62 s) unless it takes
-- an accepted probe of the same corridor moved along the road (M.shifted),
-- then the acceptance confirmed one round later (evader CONFIRM_T 0.1 s).
-- Before 0.4.6 L: 1.12 s (both scenarios: 0.50 s wait + 0.62 s probe).
local function latency(o)
  local acc, cur = {}, {}
  local r = run({segments = {{len = 2000}}, speed = o.speed, maxS = 45,
    cars = function(_, line, back, Lb)
      return {laneCar(601, line, o.gap, o.vL), oncomingCar(602, back, Lb, o.oncD, o.oncV)}
    end,
    onFrame = function(game, st, rr)
      if st and not rr.wrapped then
        rr.wrapped = true
        local V = vown(game).debugVeh()
        local a0 = V.passAccept
        V.passAccept = function(...)
          local ok, why = a0(...)
          acc[#acc + 1] = {t = game.t, ok = ok, why = ok and "" or tostring(why)}
          return ok, why
        end
      end
      if o.frame then o.frame(game, st) end
      -- (the refusals before the start: a run kept on past it logs more)
      if st and st.pass and not rr.val then rr.val = passes(game, nil, "skip", "validate") end
      local c = st and st.ev and st.ev.cur
      local id = c and tostring(c.id) or nil
      if id and id:find("^pass:") and (#cur == 0 or cur[#cur].id ~= c) then cur[#cur + 1] = {t = game.t, id = c} end
    end,
    ["until"] = function(g, _, rr) return rr.p0 ~= nil and g.t > rr.p0.t + (o.keep or 0.5) end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p0 ~= nil, "a pass started: " .. trail(r.game))
  local last, first = nil, nil
  for _, a in ipairs(acc) do
    if a.ok then first = first or a.t elseif not first then last = a end
  end
  local val = r.val or passes(r.game, nil, "skip", "validate")
  T.ok(last ~= nil and (last.why == "oncoming" or last.why == "validate" and #val > 0 and val[#val].car == 602),
    "held for the oncoming car first: " .. tostring(last and last.why))
  local dec = nil
  for _, c in ipairs(cur) do
    if last and c.t > last.t and not dec then dec = c.t end
  end
  local lat = (r.p0 and last) and r.p0.t - last.t or -1
  io.write(string.format("vown pass: latency (%s): last refusal %.2f (%s), next decision %.2f (wait %.2f s), "
    .. "start %.2f (%.2f s): %.2f s, %d rounds, %d acceptances (before 0.4.6 L: 1.12 s)\n", o.name,
    last and last.t or -1, last and last.why or "-", dec or -1, (dec and last) and dec - last.t or -1,
    r.p0 and r.p0.t or -1, (dec and r.p0) and r.p0.t - dec or -1, lat, math.floor(lat / 0.1 + 0.5), #acc))
  return lat, r
end

-- The closing case (0.4.6 L part 3): the own car at 20 m/s 90 m behind the
-- lead at 15 m/s, an oncoming car at 20 m/s 450 m off. (At 80 m behind,
-- since the bolder constants (0.4.6 T/B/G) the opening's new solve lies
-- 0.3-0.4 m beyond the moved probed line (consecutive solves swing ~0.4 m,
-- the following case's finding): the between-reuse rightly refuses ground
-- the probe never saw, the closing corridor is no pure move for lineShift,
-- and the line is probed again, 0.80 s; 85-110 m behind it lies between.)
local CLOSING = {speed = 20, gap = 90, vL = 15, oncD = 450, oncV = 20}
local function closing(name, more)
  local o = {name = name}
  for k, v in pairs(CLOSING) do o[k] = v end
  for k, v in pairs(more or {}) do o[k] = v end
  return o
end

-- 0.4.6 L (part 3): the evade "start" record of the pass (nil when none).
local function evStart(game)
  for _, e in ipairs(events(game, "evade")) do
    local f = e.rec
    if f.phase == "start" and tostring(f.id):find("^pass:") then return f end
  end
  return nil
end

T.test("vown pass: the decision latency, closing on the lead (measured, 0.4.6 L)", function()
  -- (the car closing on the lead: the way out's shape changes beyond
  -- PROBE_REUSE between rounds, but it lies between the own bound and the
  -- moved probed line and the divider comes after the background verdict
  -- (fearless/evader shifted between, BG_MARGIN): the probe is reused,
  -- 0.23 s measured = 0.10 s wait + 0.13 s decision and confirmation; part 2,
  -- the probe taken again: 0.82 s)
  local lat, r = latency(closing("closing"))
  T.ok(lat > 0 and lat <= 0.35, string.format("the start within the wait and the confirmation: %.2f s", lat))
  local s = evStart(r.game)
  T.ok(s and (s.shift_between or 0) > 0, "a between-reuse: " .. tostring(s and s.shift_between))
  io.write(string.format("vown pass: latency (closing): shift_d %s, shift_between %s, div_t %s, bg_t %s\n",
    tostring(s and s.shift_d), tostring(s and s.shift_between), tostring(s and s.div_t), tostring(s and s.bg_t)))
end)

T.test("vown pass: the decision latency, following the lead (measured, 0.4.6 L)", function()
  -- (following at the lead's speed: the same corridor moved along the road.
  -- Consecutive solves of one candidate swing their outward extent ~0.4 m
  -- (the line solve, not the sample grid's phase), so the opening's new
  -- solve lay 0.32-0.46 m beyond the moved probed line and probed again
  -- (part 3: 0.77 s = 0.10 s wait + 0.57 s probe + 0.10 s confirmation);
  -- part 4 drives the moved probed line itself (fearless/evader lineShift,
  -- shift_line): 0.23 s measured = 0.10 s wait + 0.13 s decision and
  -- confirmation)
  local lat, r = latency({name = "following", speed = 15, gap = 30, vL = 15, oncD = 400, oncV = 20})
  T.ok(lat > 0 and lat <= 0.3, string.format("the start within the wait and the confirmation: %.2f s", lat))
  local s = evStart(r.game)
  T.ok(s and s.shift_d ~= nil, "a moved probe's reuse: " .. tostring(s and s.shift_d))
  io.write(string.format("vown pass: latency (following): shift_d %s, shift_line %s, shift_between %s\n",
    tostring(s and s.shift_d), tostring(s and s.shift_line), tostring(s and s.shift_between)))
end)

T.test("vown pass: the car off a moved probed line's start -> not driven, the line probed again (0.4.6 L)", function()
  -- (the following case with every cached probe line's first 20 m moved
  -- 0.3 m sideways, beyond evader SHIFT_LINE_LAT: the car is not on the
  -- moved line where it starts, so it is not taken (lineShift) where the
  -- new solve lies beyond the moved line: the opening's decision probes
  -- again, part 3's path. The strict and the between reuse are off here
  -- (since 0.4.6 T/B/G the opening's solve may match the moved line within
  -- PROBE_REUSE, its first 20 m inside the own bounds: no probe needed
  -- there); with the lines not moved the same run takes lineShift 5 of 6
  -- times its solve lies beyond, measured)
  local seen = setmetatable({}, {__mode = "k"})
  local stat = {beyond = 0, taken = 0}
  local lat, r = latency({name = "following, off the start", speed = 15, gap = 30, vL = 15, oncD = 400, oncV = 20,
    frame = function(game, st)
      local E = game.venv.require("fearless/evader")
      if not stat.wrapped then
        stat.wrapped = true
        local sh0, ls0 = E.shifted, E.lineShift
        E.shifted = function(e, path, s0, cons, win, tol, sNear, between)
          if between == nil or between == true then return false end
          local ok, d, nB, nO, nF = sh0(e, path, s0, cons, win, tol, sNear, between)
          if between == "beyond" and ok and nO > 0 then stat.beyond = stat.beyond + 1 end
          return ok, d, nB, nO, nF
        end
        E.lineShift = function(...)
          local path, d = ls0(...)
          if path then stat.taken = stat.taken + 1 end
          return path, d
        end
      end
      local ev = st and st.ev
      if not ev then return end
      -- (the obstacle's probe cache: the decision's, its retry's, the background probe's)
      local caches = {ev.cur and ev.cur.cache, ev.retry and ev.retry.cache, ev.bg and ev.bg.cache}
      for _, rt in pairs(ev.retries or {}) do caches[#caches + 1] = rt.cache end
      for _, cache in pairs(caches) do for _, e in ipairs(cache) do
        if not seen[e] and e.kind == "road" and type(e.line) == "table" and #e.line >= 2 then
          seen[e] = true
          local line, acc = {}, 0
          for i, q in ipairs(e.line) do
            if i > 1 then acc = acc + math.sqrt((q.x - e.line[i - 1].x) ^ 2 + (q.y - e.line[i - 1].y) ^ 2) end
            local j = math.min(i, #e.line - 1)
            local a, b = e.line[j], e.line[j + 1]
            local l = math.sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
            local o = (acc <= 20 and l > 1e-9) and 0.3 or 0
            line[i] = {x = q.x + o * (b.y - a.y) / l, y = q.y - o * (b.x - a.x) / l, z = q.z}
          end
          e.line = line
        end
      end end
    end})
  local s = evStart(r.game)
  T.ok(s ~= nil, "an evade start")
  io.write(string.format("vown pass: latency (following, off the start): the solve beyond a moved line %d times, "
    .. "taken %d\n", stat.beyond, stat.taken))
  T.ok(stat.beyond > 0, "a moved line with the solve beyond it: " .. stat.beyond)
  T.eq(stat.taken, 0, "never taken")
  T.ok(s and s.shift_line == nil, "the moved line not driven: " .. tostring(s and s.shift_line))
  T.ok(lat > 0.5, string.format("the line probed again: %.2f s", lat))
end)

T.test("vown pass: a between-reuse waits for the background verdict; a divider nearer probes again (0.4.6 L)", function()
  -- (the closing case with the background verdict expected after the
  -- divider, evader BG_MARGIN: the way out moved between the own bound and
  -- the probed line counts only with the divider after the verdict; here
  -- never, so the opening's decision probes the line again: part 2's path.
  -- The strict reuse is off here: an older probe of the closing case may
  -- match the new solve within PROBE_REUSE once the newest one's between
  -- reuse is refused, 0.23 s measured)
  local nB, wrapped = 0, false
  local lat, r = latency(closing("closing, verdict late", {frame = function(game)
    local E = game.venv.require("fearless/evader")
    E.BG_MARGIN = 30
    if wrapped then return end
    wrapped = true
    local sh0 = E.shifted
    E.shifted = function(e, path, s0, cons, win, tol, sNear, between)
      if between == nil then return false end
      local ok, d, n, nO, nF = sh0(e, path, s0, cons, win, tol, sNear, between)
      if between == true and ok and n > 0 then nB = nB + 1 end
      return ok, d, n, nO, nF
    end
  end}))
  local s = evStart(r.game)
  io.write(string.format("vown pass: latency (closing, verdict late): a way out between %d times\n", nB))
  T.ok(s ~= nil, "an evade start")
  T.ok(nB > 0, "a way out between the bound and a moved probed line: " .. nB)
  T.ok(s and s.shift_between == nil, "no between-reuse: " .. tostring(s and s.shift_between))
  T.ok(lat > 0.5, string.format("the line probed again: %.2f s", lat))
end)

T.test("vown pass: the background probe refuses a between-reused way out -> given up before the divider (0.4.6 L)",
  function()
  local bad = nil
  local lat, r = latency(closing("closing, ground bad", {keep = 6, frame = function(game, st)
      if bad or not st then return end
      local ob = rawget(game.venv, "fearless_vobstacle")
      if not ob then return end
      local g0 = ob.groundResult
      bad = {}
      -- the committed line's own background probe (fearless/evader ev.bg.rec) finds the ground bad
      ob.groundResult = function(id, key)
        local res = g0(id, key)
        local bg = st.ev and st.ev.bg
        if res and res.state == "done" and bg and bg.rec and bg.key == key then
          bad.key = key
          return {state = "done", ok = false, reason = "ground"}
        end
        return res
      end
    end}))
  local s = evStart(r.game)
  T.ok(s ~= nil and (s.shift_between or 0) > 0, "the start took a between-reuse: " .. tostring(s and s.shift_between))
  T.ok(bad and bad.key ~= nil, "its background probe answered bad")
  local ab = passes(r.game, nil, "abort", "ground")
  T.ok(#ab > 0, "the pass given up for its ground: " .. trail(r.game))
  T.ok(ab[1] and not ab[1].crossed, "before the divider")
  T.eq(r.hit, nil, "no contact")
  T.ok(lat > 0, "started")
end)

-- 0.4.6 L review (Codex L1 / L2): a pass started on a moved probe (any
-- reuse: strict, between, lineShift) crosses the divider only once its own
-- background probe accepted the line (fearless/evader rec.bgWait,
-- fearless_vown VEH.passGround). o.hold: the committed line's own verdict is
-- held back (always "probing") for the first such record; o.strict: the
-- between and lineShift reuse off (M.shifted between / beyond), so the
-- start takes a strict reuse. Returns the run, its committed records ({t,
-- wait (a reuse's verdict outstanding), shift}) and its crossings ({t, wait:
-- the record's verdict still out then}).
local function heldVerdict(o)
  local recs, cross, held = {}, {}, {}
  local lat, r = latency(closing(o.name, {speed = o.speed, gap = o.gap, vL = o.vL, oncD = o.oncD, oncV = o.oncV,
    keep = o.keep or 8, frame = function(game, st)
      local E = game.venv.require("fearless/evader")
      if o.strict and not held.wrapped then
        held.wrapped = true
        local sh0 = E.shifted
        E.shifted = function(e, path, s0, cons, win, tol, sNear, between)
          if between ~= nil and between ~= "line" then return false end
          return sh0(e, path, s0, cons, win, tol, sNear, between)
        end
      end
      if o.hold and st and not held.ob then
        local ob = rawget(game.venv, "fearless_vobstacle")
        if ob then
          held.ob = true
          local g0 = ob.groundResult
          ob.groundResult = function(id, key)
            local bg = st.ev and st.ev.bg
            if bg and bg.rec and bg.key == key and (held.key == nil or held.key == key) then
              held.key = key
              return {state = "probing"}
            end
            return g0(id, key)
          end
        end
      end
      local ev = st and st.ev
      local rec = ev and ev.rec
      if rec ~= held.rec then
        held.rec = rec
        if rec and tostring(rec.id):find("^pass:") then
          recs[#recs + 1] = {t = game.t, wait = rec.bgWait == true, rec = rec}
        end
      end
      if st and st.pass and st.pass.crossed and not held.crossed then
        held.crossed = true
        cross[#cross + 1] = {t = game.t, wait = rec ~= nil and rec.bgWait == true}
      end
      if not (st and st.pass) then held.crossed = nil end
    end}))
  return r, recs, cross, lat, held
end

T.test("vown pass: a between-reuse's verdict held past the divider -> given up \"ground_late\" before it, "
  .. "the next decision probes again (0.4.6 L review)", function()
  local r, recs, cross, _, held = heldVerdict({name = "closing, verdict held", hold = true})
  local s = evStart(r.game)
  T.ok(s ~= nil and (s.shift_between or 0) > 0, "the start took a between-reuse: " .. tostring(s and s.shift_between))
  T.ok(held.key ~= nil, "its verdict held back")
  local ab = passes(r.game, nil, "abort", "ground_late")
  io.write(string.format("vown pass: verdict held (between): %d ground_late (tDiv %s, t %s), %d records %s, "
    .. "%d crossings, the first with the verdict out: %s\n", #ab, tostring(ab[1] and ab[1].tDiv),
    tostring(ab[1] and ab[1].t), #recs, (function()
      local o = {}
      for _, x in ipairs(recs) do o[#o + 1] = string.format("%.2f%s", x.t, x.wait and "w" or "") end
      return table.concat(o, " ")
    end)(), #cross, tostring(cross[1] and cross[1].wait)))
  T.eq(#ab, 1, "given up once, no start / abort loop: " .. trail(r.game))
  T.ok(ab[1] and not ab[1].crossed, "before the divider")
  for _, c in ipairs(cross) do T.ok(not c.wait, string.format("no crossing with the verdict out (%.2f)", c.t)) end
  T.ok(recs[2] ~= nil and not recs[2].wait, "the next start on a fresh probe (no reuse)")
  T.ok(#cross > 0, "the pass then crossed")
  T.eq(r.hit, nil, "no contact")
end)

T.test("vown pass: a strict reuse's verdict held past the divider -> no crossing without it (0.4.6 L review, L1)",
  function()
  -- (the following case, the between and lineShift reuse off: the strict
  -- reuse of a probe moved ~15 m, whose near samples need not lie on the
  -- probed wheel track at the same road point)
  local r, recs, cross, _, held = heldVerdict({name = "following, strict, verdict held", hold = true, strict = true,
    speed = 15, gap = 30, vL = 15, oncD = 400, oncV = 20})
  local s = evStart(r.game)
  T.ok(s ~= nil and s.shift_d ~= nil and s.shift_between == nil and s.shift_line == nil,
    "the start took a strict reuse: " .. tostring(s and s.shift_d))
  T.ok(held.key ~= nil, "its verdict held back")
  local ab = passes(r.game, nil, "abort", "ground_late")
  io.write(string.format("vown pass: verdict held (strict): %d ground_late (tDiv %s), shift_d %s, div_t %s, "
    .. "%d records, %d crossings\n", #ab, tostring(ab[1] and ab[1].tDiv), tostring(s and s.shift_d),
    tostring(s and s.div_t), #recs, #cross))
  T.eq(#ab, 1, "given up once: " .. trail(r.game))
  T.ok(ab[1] and not ab[1].crossed, "before the divider")
  for _, c in ipairs(cross) do T.ok(not c.wait, string.format("no crossing with the verdict out (%.2f)", c.t)) end
  T.eq(r.hit, nil, "no contact")
end)

T.test("vown pass: a between-reuse's verdict in time -> the pass crosses, not given up (0.4.6 L review)", function()
  local r, recs, cross = heldVerdict({name = "closing, verdict in time", keep = 6})
  local s = evStart(r.game)
  T.ok(s ~= nil and (s.shift_between or 0) > 0, "the start took a between-reuse: " .. tostring(s and s.shift_between))
  T.eq(#passes(r.game, nil, "abort"), 0, "not given up: " .. trail(r.game))
  T.ok(#cross > 0 and not cross[1].wait, "crossed with its verdict in")
  io.write(string.format("vown pass: verdict in time: start %.2f, crossed %.2f, div_t %s, bg_t %s\n",
    recs[1] and recs[1].t or -1, cross[1] and cross[1].t or -1, tostring(s and s.div_t), tostring(s and s.bg_t)))
  T.eq(r.hit, nil, "no contact")
end)

-- 0.4.8 fix A (the customer's 23:15, d4 A): the own car out past the divider at ~29.5 m/s, the passed car at
-- 19.8 m/s ~25 m ahead (centre to centre); an oncoming car respawned ~190 m ahead with v 0 on its first samples,
-- then 15 m/s. Before, the way back (b) was locked on the serial model (brake out on the pass line to the lead's
-- speed, then the ramp), unlocked when that met the oncoming car, (a) was refused and "none" stopped the car in
-- the oncoming lane with the guard (fearless/pass backTrack: the return now only for a need <= BACK_NOW_A 2.5).
-- Now the return now behind the passed car (a need up to stopA): back in the own lane before the meeting, never
-- below 15 m/s out there, no guard brake, no contact.
for _, D in ipairs({190, 150, 130, 110}) do
T.test("vown pass 0.4.8 A1: an oncoming car respawned " .. D .. " m ahead (v 0, then 15 m/s) after the divider, the "
  .. "passed car 25 m ahead -> back behind it before the meeting, no stop out there, no contact", function()
  local Lb, tR = nil, nil
  local function v901(t)
    if not tR or t < tR + 0.5 then return 0 end
    return 15
  end
  local W = {vOut = huge}
  local r = run({segments = {{len = 3000}}, speed = 29.5, maxS = 40,
    cars = function(_, line, back, L)
      Lb = L
      return {laneCar(801, line, 60, 19.8), oncomingCar(901, back, L, 0, v901, true)}
    end,
    onFrame = function(game, st, rr)
      rr.ft = rr.ft or {}
      rr.ft[game.frame] = game.t
      local ps = st and st.pass
      local b1 = FT.boxes(rr.F)[801]
      if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= (D == 110 and 28 or 25) then
        rr.spawned = {t = game.t, y = game.car.y, x = ownBox(game).x, v = FC.speed(game.car), lead = b1.y - game.car.y}
        tR = game.t
        FT.respawn(rr.F, 901, Lb - (game.car.y + D))
      end
      local own = ownBox(game)
      local b9 = rr.spawned and FT.boxes(rr.F)[901]
      if b9 and not rr.met and b9.y < game.car.y + 5 then
        rr.met = {t = game.t, x = own.x}
      end
      if rr.spawned and not rr.met and own.x < 0 then W.vOut = min(W.vOut, FC.speed(game.car)) end
      W.x = own.x
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 10 end})
  local sp = r.spawned
  local evs = {}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" then
      evs[#evs + 1] = string.format("%s/%s@%.2f", tostring(x.phase), tostring(x.why or x.choice or x.way),
        (r.ft[e.frame] or 0) - r.t0)
    end
  end
  local nb = #guardEvents(r.game, "brake", r.ev0)
  io.write(string.format("vown pass 0.4.8 A1 " .. D .. ": spawned %s (x %.2f v %.1f lead %.1f), met %s x %.2f, v out %.1f, "
    .. "guard brakes %d, end x %.2f, events %s, hit %s\n", tostring(sp and sp.t), sp and sp.x or -9, sp and sp.v or -1,
    sp and sp.lead or -1, tostring(r.met and r.met.t), r.met and r.met.x or -9, W.vOut, nb, W.x or -9,
    table.concat(evs, " "), tostring(r.hit)))
  T.ok(sp ~= nil and sp.x < 0.5, "spawned with the own car out past the divider: " .. tostring(sp and sp.x))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met and r.met.x > 1.0, "in the own lane at the meeting: x " .. tostring(r.met and r.met.x))
  T.ok(W.vOut >= 15, "never below 15 m/s out past the divider: " .. W.vOut)
  -- (q93: the longer planned end turns back ~0.1 s later, the guard may brake once on the way)
  T.ok(#guardEvents(r.game, "brake", r.ev0) <= 1, "at most one guard brake")
end)
end

-- 0.4.8 fix K G1 (the customer's 15:56:48): mid-pass, own ~36 m/s out past the divider, the passed car alongside
-- (+5 m centre to centre, 19.1 m/s) then behind, the next car (the pass's gap front) ~49 m ahead at 19.5 m/s, an
-- oncoming car respawned 152 m ahead at 0.1 m/s accelerating 2.3 m/s^2 (its first samples ~0). (a) refused (the
-- respawn in its out-stretch), (b) alongside; VEH.passGapNow refused the slot between the two only on the rear:
-- rearNeed max(passGap, vRear REAR_T) 9.5 m from t = 0 while the gap was 0-10 m and growing ~16 m/s; the guard
-- braked in the oncoming lane meanwhile (before the fix: back "gap" 0.6 s later, a guard brake, and the normal
-- following's late cap at the gap front braked the car to 12 m/s in the slot: the passed car ran into it). Now the
-- rear need is timed to the merge (PASS_GAPNOW_MERGE_T: before it no overlap and the gap growing, from it passGap)
-- and the slot's front car is eased from (VEH.gapEaseOn): back "gap" into the slot, back in the own lane before
-- the oncoming car arrives, no guard brake, no contact.
T.test("vown pass 0.4.8 G1: mid-pass alongside the passed car, an accelerating oncoming car respawned 152 m ahead "
  .. "-> back into the gap before the next car, in the own lane at the meeting, no contact", function()
  local Lb, tR = nil, nil
  local function v901(t)
    if not tR then return 0 end
    return min(25, 0.1 + 2.3 * max(0, t - tR))
  end
  local W = {vOut = huge}
  local r = run({segments = {{len = 3000}}, speed = 32, maxS = 40,
    cars = function(_, line, back, L)
      Lb = L
      -- A tracked oncoming car gives the gap priority at commitment.
      return {laneCar(801, line, 70, 19.1), laneCar(802, line, 110, 19.5),
        oncomingCar(901, back, L, 0, v901, true), oncomingCar(902, back, L, 595, 20)}
    end,
    onFrame = function(game, st, rr)
      rr.ft = rr.ft or {}
      rr.ft[game.frame] = game.t
      local ps = st and st.pass
      if ps and not rr.removed then
        FT.remove(rr.F, 902)
        rr.removed = true
      end
      local b1, b2 = FT.boxes(rr.F)[801], FT.boxes(rr.F)[802]
      if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= 5 then
        rr.spawned = {t = game.t, x = ownBox(game).x, v = FC.speed(game.car), lead = b1.y - game.car.y,
          next = b2 and b2.y - game.car.y or -1, ids = ps.plan and ps.plan.ids and #ps.plan.ids or 0}
        tR = game.t
        FT.respawn(rr.F, 901, Lb - (game.car.y + 152))
      end
      local own = ownBox(game)
      local b9 = rr.spawned and FT.boxes(rr.F)[901]
      if b9 and not rr.met and b9.y < game.car.y + 5 then rr.met = {t = game.t, x = own.x} end
      if rr.spawned and not rr.met and own.x < 0 then W.vOut = min(W.vOut, FC.speed(game.car)) end
      W.x = own.x
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 10 end})
  local sp = r.spawned
  local evs, gapBack = {}, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" then
      evs[#evs + 1] = string.format("%s/%s@%.2f", tostring(x.phase), tostring(x.why or x.choice or x.way),
        (r.ft[e.frame] or 0) - r.t0)
    end
    if sp and x.phase == "back" and x.why == "gap" then gapBack = gapBack or x end
    if sp and x.phase == "done" and not W.doneT then W.doneT = r.ft[e.frame] end
    if x.phase == "lock" and x.choice == "none" then W.noneLock = W.noneLock or x end
  end
  local nb = #guardEvents(r.game, "brake", r.ev0)
  io.write(string.format("vown pass 0.4.8 G1: spawned %s (x %.2f v %.1f lead %.1f next %.1f ids %d), met %s x %.2f, "
    .. "v out %.1f, guard brakes %d, end x %.2f, gap back %s (dRear %s), events %s, hit %s\n", tostring(sp and sp.t),
    sp and sp.x or -9, sp and sp.v or -1, sp and sp.lead or -1, sp and sp.next or -1, sp and sp.ids or -1,
    tostring(r.met and r.met.t), r.met and r.met.x or -9, W.vOut, nb, W.x or -9, tostring(gapBack ~= nil),
    tostring(gapBack and gapBack.dRear), table.concat(evs, " "), tostring(r.hit)))
  T.ok(sp ~= nil and sp.x < 0.5, "spawned with the own car out past the divider: " .. tostring(sp and sp.x))
  -- (0.4.8 N5) with the racing share on asphalt the pass may advance past the passed car and finish before the
  -- meeting instead of the gap return (bolder; in the own lane at the meeting, no contact, no guard brake below)
  T.ok(gapBack ~= nil or (W.doneT and r.met and W.doneT < r.met.t),
    "back \"gap\" into the slot before the next car, or done before the meeting: " .. tostring(W.doneT))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met and r.met.x > 1.0, "in the own lane at the meeting: x " .. tostring(r.met and r.met.x))
  T.ok(W.vOut >= 15, "never below 15 m/s out past the divider: " .. W.vOut)
  T.eq(nb, 0, "no guard brake")
  -- (0.4.8 fix K log) the "none" lock names the car that refused (a) and why the gap return was refused
  local nl = W.noneLock
  io.write(string.format("vown pass 0.4.8 G1 none lock: carA %s gapWhy %s\n", tostring(nl and nl.carA),
    tostring(nl and nl.gapWhy)))
  -- (N5: only on the gap way; a pass that advanced and finished before the meeting locked "a")
  -- (Q68: the way back is judged only on a trigger, so the gap return may come straight from the first frame the
  -- exit closes, with no "none" frame in between: the none lock's fields are then checked only when it was logged)
  if nl then
    T.eq(nl.carA, 901, "the none lock's carA: the respawned oncoming car")
    T.ok(type(nl.gapWhy) == "string", "the none lock's gapWhy: " .. tostring(nl.gapWhy))
  end
end)

-- 0.4.8 fix K G1b (the implementer's sweeps after G1): the "0.4.8 G1" setup with the slot's front car (802, 19.5
-- m/s) only ~30 / ~36 / ~43 m ahead at the respawn, own ~37 m/s. At ~43 m, before G1b, VEH.passGapNow's front
-- check (the own car braking after the reaction at fearless/pass GAP_BRAKE, minGap) refused the slot every frame
-- (closing ~18 m/s) -> noneWay "stop" (its sweep predicted the respawned oncoming car at its tracked ~0.1 m/s, the
-- stop clear) -> the guard braked to a stop in the oncoming lane -> head-on with 901 (accelerating 2.3 m/s^2) at
-- 12.48 s. Now the own car brakes at its real hard rate (stopCap, no reaction while the guard already brakes it)
-- to a front gap of passGap / 2: back "gap" into the slot, in the own lane at the meeting, no contact. ~30 / ~36 m:
-- noneWay "a" goes on past 802 too, no contact (before and after).
T.test("vown pass 0.4.8 G1b: as G1 with the slot's front car ~30 / ~36 / ~43 m ahead -> no head-on; at ~43 m "
  .. "back into the slot, in the own lane at the meeting", function()
  local res = {}
  for _, s802 in ipairs({92, 98, 105}) do
    local Lb, tR = nil, nil
    local function v901(t)
      if not tR then return 0 end
      return min(25, 0.1 + 2.3 * max(0, t - tR))
    end
    local W = {}
    local r = run({segments = {{len = 3000}}, speed = 37, maxS = 40,
      cars = function(_, line, back, L)
        Lb = L
        return {laneCar(801, line, 70, 19.1), laneCar(802, line, s802, 19.5), oncomingCar(901, back, L, 0, v901, true)}
      end,
      onFrame = function(game, st, rr)
        rr.ft = rr.ft or {}
        rr.ft[game.frame] = game.t
        local ps = st and st.pass
        local b1, b2 = FT.boxes(rr.F)[801], FT.boxes(rr.F)[802]
        if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= 5 then
          rr.spawned = {t = game.t, x = ownBox(game).x, v = FC.speed(game.car), lead = b1.y - game.car.y,
            next = b2 and b2.y - game.car.y or -1}
          tR = game.t
          FT.respawn(rr.F, 901, Lb - (game.car.y + 152))
        end
        local own = ownBox(game)
        local b9 = rr.spawned and FT.boxes(rr.F)[901]
        if b9 and not rr.met and b9.y < game.car.y + 5 then rr.met = {t = game.t, x = own.x} end
        W.x = own.x
      end,
      ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 10 end})
    local sp = r.spawned
    local evs = {}
    for _, e in ipairs(events(r.game, "pass", r.ev0)) do
      local x = e.rec
      if x.phase ~= "skip" then
        evs[#evs + 1] = string.format("%s/%s@%.2f", tostring(x.phase), tostring(x.why or x.choice or x.way),
          (r.ft[e.frame] or 0) - r.t0)
      end
    end
    local nb = #guardEvents(r.game, "brake", r.ev0)
    io.write(string.format("vown pass 0.4.8 G1b s802 %d: spawned %s (x %.2f v %.1f lead %.1f next %.1f), met %s "
      .. "x %.2f, guard brakes %d, end x %.2f, events %s, hit %s\n", s802, tostring(sp and sp.t),
      sp and sp.x or -9, sp and sp.v or -1, sp and sp.lead or -1, sp and sp.next or -1, tostring(r.met and r.met.t),
      r.met and r.met.x or -9, nb, W.x or -9, table.concat(evs, " "), tostring(r.hit)))
    local gapBack, nl = false, nil
    for _, e in ipairs(events(r.game, "pass", r.ev0)) do
      if e.rec.phase == "back" and e.rec.why == "gap" then gapBack = true end
      if e.rec.phase == "lock" and e.rec.choice == "none" then nl = nl or e.rec end
    end
    io.write(string.format("vown pass 0.4.8 G1b s802 %d none lock: carA %s gapWhy %s\n", s802,
      tostring(nl and nl.carA), tostring(nl and nl.gapWhy)))
    res[#res + 1] = {s802 = s802, sp = sp, hit = r.hit, met = r.met, gapBack = gapBack, nl = nl}
  end
  for _, q in ipairs(res) do
    T.ok(q.sp ~= nil and q.sp.x < 0.5, q.s802 .. ": spawned with the own car out past the divider")
    T.eq(q.hit, nil, q.s802 .. ": no contact")
    -- ~30 / ~36 m: noneWay "a" (the guard's sweep rates going on past 802 clear), past both cars before the
    -- meeting, the centre over the line (as before G1b); ~43 m: back "gap" into the slot, in the own lane
    T.ok(q.met and q.met.x > 0, q.s802 .. ": the centre over the line at the meeting: x "
      .. tostring(q.met and q.met.x))
    -- (fix K's none-lock log, moved here from G1 by N5: the refusing oncoming car and why the gap was refused)
    T.ok(q.nl ~= nil, q.s802 .. ": a none lock")
    T.eq(q.nl and q.nl.carA, 901, q.s802 .. ": the none lock's carA: the respawned oncoming car")
    T.ok(q.nl and type(q.nl.gapWhy) == "string", q.s802 .. ": the none lock's gapWhy: "
      .. tostring(q.nl and q.nl.gapWhy))
    if q.s802 >= 105 then
      T.ok(q.gapBack, q.s802 .. ": back \"gap\" into the slot before 802")
      T.ok(q.met and q.met.x > 1.0, q.s802 .. ": in the own lane at the meeting: x " .. tostring(q.met and q.met.x))
    end
  end
end)

-- 0.4.8 Codex fix 1 (review of G1b): VEH.passGapNow's own braking assumed max(GAP_BRAKE, stopCap), 5 m/s^2 even
-- when the car can brake only 3 (low grip): the guard braking, own 30 m/s, the slot's front car steady 20 m/s 14 m
-- (bumpers) ahead, stopCap 3 -> the slot was accepted with ~10 m/s closure the car cannot brake off in 14 m. Now
-- the car's real stopCap is the ceiling: refused on "front". The same case at stopCap 9 is accepted, and its aO
-- goes to the ease (VEH.gapEaseOn) as the slot's braking (VEH.gapLead slot.a).
T.test("vown pass 0.4.8 Codex fix 1: the gap return checked at the car's real braking (stopCap 3 -> refused "
  .. "on the front; stopCap 9 -> fits, the ease brakes at that rate)", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 0.5, cars = function() return {} end})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  local saved = {traffic = st.traffic, vehBrake = st.vehBrake, deficitCap = st.deficitCap, passCar = V.passCar,
    gapEase = st.gapEase, laneGapBack = st.laneGapBack}
  local d, pr = {front = 2.16, rear = 2.44}, {s = 100}
  -- the passed car 6 m (bumpers) behind at 20 m/s, the slot's front car 14 m (bumpers) ahead at 20 m/s
  local cars = {[1] = {s = 100 - 2.44 - 6 - 2.25, v = 20, hl = 2.25, d = 0},
    [2] = {s = 100 + 2.16 + 14 + 2.25, v = 20, hl = 2.25, d = 0}}
  V.passCar = function(id) local c = cars[id]; return c and {s = c.s, v = c.v, hl = c.hl, d = c.d} end
  st.traffic = {tracks = {[1] = {accel = 0}, [2] = {accel = 0}}}
  st.vehBrake = {action = "brake"}
  local res = {}
  for _, cap in ipairs({3, 9}) do
    st.deficitCap = cap
    local okG, gi = V.passGapNow({ids = {1}, gap = {front = 2}}, pr, 30, V.style(), d)
    res[cap] = {ok = okG, why = gi and gi.why, aO = gi and gi.aO, cap = V.stopCap()}
    io.write(string.format("vown pass 0.4.8 Codex fix 1: stopCap %.2f -> ok %s why %s aO %s dFront %s\n",
      V.stopCap(), tostring(okG), tostring(gi and gi.why), tostring(gi and gi.aO), tostring(gi and gi.dFront)))
  end
  local capHi = res[9].cap
  if res[9].ok then
    V.gapEaseOn({gap = {front = 2}}, res[9].aO)
    res.easeA = st.gapEase and st.gapEase.a
  end
  st.traffic, st.vehBrake, st.deficitCap, V.passCar = saved.traffic, saved.vehBrake, saved.deficitCap, saved.passCar
  st.gapEase, st.laneGapBack = saved.gapEase, saved.laneGapBack
  T.ok(math.abs(res[3].cap - 3) < 1e-6, "stopCap lowered to 3: " .. tostring(res[3].cap))
  T.eq(res[3].ok, false, "stopCap 3: the slot refused")
  T.eq(res[3].why, "front", "stopCap 3: refused on the front")
  T.ok(res[3].aO and math.abs(res[3].aO - 3) < 1e-6, "stopCap 3: checked at 3 m/s^2: " .. tostring(res[3].aO))
  T.ok(capHi > 5, "the high case's stopCap over GAP_BRAKE: " .. tostring(capHi))
  T.eq(res[9].ok, true, "stopCap " .. capHi .. ": the slot fits")
  T.ok(res.easeA and math.abs(res.easeA - capHi) < 1e-6, "the ease brakes into the slot at the checked rate: "
    .. tostring(res.easeA))
end)

-- 0.4.8 fix A (d4 A3.3): the own car ~7.5 m (bumpers) behind a slow passed car (10 m/s) out past the divider when
-- three oncoming cars respawn standing 45 / 53 / 65 m ahead: no way on, none back (the need over stopA) -> the
-- guard stops it in the oncoming lane; then the oncoming cars stand 12 / 20 / 32 m before it (the customer's
-- picture), the passed car going on.
-- Before, it stood there for good (backTrack at v 0 never moves, the guard waits for the cars facing it, they
-- wait for it). Now, the passed car gone ahead and the own lane free, it returns: back in the own lane and
-- moving within 3 s of the lane being free, no guard wait over 2 s then, no contact.
-- (0.4.8 fix D, C1, Codex) opts.follower = {gap, v}: a car on the start lane appears gap m (bumpers) behind the
-- own rear at v the first time VEH.passStandFree finds the lane free (that call and the ones until its track is
-- seen read "behind": the check then sees it, deterministically); A2's own run asserts the "back/stand" branch.
-- (0.4.8 fix E, Codex's re-review) opts.leadV: the passed car's speed from the stand on (the lead the own car
-- returns behind); opts.follower.brake / opts.stream.brake (m/s^2): a reacting follower - from 1 s after the
-- escape (st.pass gone after the stand) a start-lane car behind the own rear faster than the own car brakes at
-- that rate down to the own speed (W.react[id] = {v, brake, braked, vMin}); opts.stream = {gap (m, bumpers), v,
-- n, brake}: n such cars, the first 30 m behind the own rear, respawned at the stand.
-- (0.4.8 fix G, G2) opts.late = {gap, v, dt, brake}: the late follower comes in dt s (default 0) after the escape,
-- reacting (brake m/s^2) 1 s (late.react s) after it came in; W.cornerX: the own corners' largest x (the divider at
-- 0) until it is by.
-- (0.4.8 fix H2) opts.flick: the first free observation inside a stand_hold is followed by one that reads
-- "ahead" (W.fkT: its time). opts.stand (s): the stand's first escape check reads "behind" until the own car has stood that long
-- (VEH.passStandFree's stood), so the escape asks the follower's braking of that stand.
local function standA2(opts)
  opts = opts or {}
  local Lb = nil
  local W = {}
  local fo, so, lo = opts.follower, opts.stream, opts.late
  local function reacting(id, v, brake)
    W.react = W.react or {}
    W.react[id] = {v = v, brake = brake}
    return function() return W.react[id].v end
  end
  local r = run({segments = {{len = 3000}}, speed = 16, maxS = 40, short = true,
    cars = function(_, line, back, L)
      Lb = L
      local v801 = opts.leadV and function() return W.stood and opts.leadV or 10 end or 10
      local cs = {laneCar(801, line, 30, v801), oncomingCar(902, back, L, 0, 0, true),
        oncomingCar(903, back, L, 0, 0, true), oncomingCar(904, back, L, 0, 0, true)}
      if fo then
        local f = laneCar(805, line, 0, fo.brake and reacting(805, fo.v, fo.brake) or fo.v)
        f.gone = true
        cs[#cs + 1] = f
      end
      if lo then
        local f = laneCar(806, line, 0, lo.brake and reacting(806, lo.v, lo.brake) or lo.v)
        f.gone = true
        cs[#cs + 1] = f
      end
      for i = 1, so and so.n or 0 do
        local f = laneCar(810 + i, line, 0, reacting(810 + i, so.v, so.brake))
        f.gone = true
        cs[#cs + 1] = f
      end
      return cs
    end,
    onFrame = function(game, st, rr)
      rr.ft = rr.ft or {}
      if not W.btWrapped then
        -- (deterministic: the way back (b) and the hard return refused for the first pass once the oncoming cars
        -- are in, so the standing escape is its only way back; run alone the crawl's (b) at the stand came first)
        local vh = vown(game).debugVeh()
        W.btWrapped, W.PS, W.bt = true, vh.PS, vh.PS.backTrack
        vh.PS.backTrack = function(...)
          local cur = vown(game).debugState()
          if rr.spawned and cur and cur.pass and cur.pass == W.firstPass then return false, nil, nil, {why = "test"} end
          return W.bt(...)
        end
      end
      if rr.spawned and not W.firstPass then W.firstPass = st and st.pass end
      if opts.stand and not W.sWrapped then
        local vh = vown(game).debugVeh()
        local orig = vh.passStandFree
        W.sWrapped = true
        vh.passStandFree = function(plan, pr, style, d, stood, go)
          local free, fi = orig(plan, pr, style, d, stood, go)
          if not go and free and type(stood) == "number" and stood < opts.stand and not W.tEsc then
            return false, {why = "behind", id = 0}
          end
          return free, fi
        end
      end
      if opts.flick and not W.fWrapped then
        -- (0.4.8 fix H2) the first free observation inside a hold is followed by one blocked one ("ahead")
        local vh = vown(game).debugVeh()
        local orig = vh.passStandFree
        W.fWrapped = true
        vh.passStandFree = function(...)
          local free, fi = orig(...)
          local cur = vown(game).debugState()
          if W.fk == 1 then
            W.fk, W.fkT = 2, game.t
            return false, {why = "ahead", id = 0, gap = 5}
          end
          if free and not W.fk and cur and cur.standBack and cur.standBack.held then W.fk = 1 end
          return free, fi
        end
      end
      if fo and not W.wrapped then
        local vh = vown(game).debugVeh()
        local orig = vh.passStandFree
        W.wrapped = true
        vh.passStandFree = function(...)
          local free, fi = orig(...)
          local cur = vown(game).debugState()
          local seen = cur and cur.traffic and cur.traffic.tracks and cur.traffic.tracks[805]
          if free and not W.fSpawn then
            W.fSpawn = game.t
            FT.respawn(rr.F, 805, game.car.y - OWN_HL - fo.gap - 2.25)
          end
          if W.fSpawn and not seen then return false, {why = "behind", id = 805} end
          return free, fi
        end
      end
      if fo and W.fSpawn and not W.fPast then
        local bf = FT.boxes(rr.F)[805]
        if bf and bf.y - 2.25 > game.car.y + OWN_HL then W.fPast = game.t end
      end
      rr.ft[game.frame] = game.t
      local ps = st and st.pass
      local b1 = FT.boxes(rr.F)[801]
      local own = ownBox(game)
      if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= 12 then
        rr.spawned = {t = game.t, x = own.x}
        for i, D in ipairs({45, 53, 65}) do FT.respawn(rr.F, 901 + i, Lb - (game.car.y + D)) end
      end
      if rr.spawned and not W.stood and own.x < 0 and FC.speed(game.car) < 0.3 then
        W.stood = {t = game.t, x = own.x}
        -- the customer's picture: the oncoming cars standing 12 / 20 / 32 m ahead (centre to centre)
        for i, D in ipairs({12, 20, 32}) do FT.respawn(rr.F, 901 + i, Lb - (game.car.y + D)) end
      end
      if so and W.stood and not W.streamIn then
        W.streamIn = game.t
        for i = 1, so.n do FT.respawn(rr.F, 810 + i, own.y - OWN_HL - 30 - 2.25 - (i - 1) * (so.gap + 4.5)) end
      end
      if W.stood and not (st and st.pass) and not W.tEsc then W.tEsc = game.t end
      if lo and W.tEsc and not W.lateIn and game.t >= W.tEsc + (lo.dt or 0) then
        W.lateIn = game.t
        if W.react and W.react[806] then W.react[806].t0, W.react[806].react = game.t, lo.react end
        FT.respawn(rr.F, 806, own.y - OWN_HL - lo.gap - 2.25)
      end
      if lo and W.lateIn and not W.latePast then
        local bl = FT.boxes(rr.F)[806]
        if bl and bl.y - 2.25 > own.y + OWN_HL then W.latePast = {t = game.t, x = own.x} end
      end
      if W.tEsc and not W.latePast then
        for _, q in ipairs(corners(own)) do W.cornerX = max(W.cornerX or -99, q[1]) end
      end
      if W.react then
        local dtF = game.t - (W.lt or game.t)
        W.lt = game.t
        local bx, u = FT.boxes(rr.F), FC.speed(game.car)
        for id, fr in pairs(W.react) do
          local b = bx[id]
          if b and W.tEsc and game.t >= (fr.t0 or W.tEsc) + (fr.react or 1) and fr.v > u
            and (fr.braked or b.y + b.hl < own.y - OWN_HL + 0.5) then
            fr.v, fr.braked = max(u, fr.v - fr.brake * dtF), true
          end
          if b then fr.vMin = min(fr.vMin or fr.v, fr.v) end
        end
      end
      if W.stood and not W.free and b1 and b1.y - game.car.y > 30 then W.free = game.t end
      if W.stood and not W.back and own.x > 1.0 and FC.speed(game.car) > 1 then W.back = game.t end
      W.x = own.x
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 25 end})
  local evs = {}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" then
      evs[#evs + 1] = string.format("%s/%s@%.2f%s", tostring(x.phase), tostring(x.why or x.choice or x.way),
        (r.ft[e.frame] or 0) - r.t0, x.phase == "stand" and x.margin
        and string.format("(gap %s aF %s m %s)", tostring(x.gap), tostring(x.aF), tostring(x.margin)) or "")
    end
  end
  -- the guard's waits after the lane is free: the longest stretch from a "wait" to the next "go"
  local longest, w0 = 0, nil
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    local t = r.ft[e.frame] or 0
    if W.stood and t >= (W.free or W.stood.t) then
      if e.rec.action == "wait" and not w0 then w0 = t end
      if e.rec.action == "go" and w0 then longest, w0 = max(longest, t - w0), nil end
    end
  end
  if w0 then longest = max(longest, r.game.t - w0) end
  io.write(string.format("vown pass 0.4.8 A2: spawned %s, stood %s x %.2f, free %s, escape %s, back %s (escape to"
    .. " back %.2f s), longest wait %.2f, end x %.2f, events %s, hit %s\n", tostring(r.spawned and r.spawned.t),
    tostring(W.stood and W.stood.t), W.stood and W.stood.x or -9, tostring(W.free), tostring(W.tEsc),
    tostring(W.back), W.back and W.tEsc and W.back - W.tEsc or -1, longest, W.x or -9, table.concat(evs, " "),
    tostring(r.hit)))
  if W.PS then W.PS.backTrack = W.bt end
  local tStand = nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "back" and e.rec.why == "stand" and not tStand then
      tStand, W.standRec = r.ft[e.frame] or 0, e.rec
    end
  end
  return r, W, longest, tStand
end

T.test("vown pass 0.4.8 A2: stopped in the oncoming lane before standing oncoming cars, the own lane free -> "
  .. "back in the own lane and moving, no contact", function()
  local r, W, longest, tStand = standA2()
  T.ok(r.spawned ~= nil, "the oncoming cars came in")
  T.eq(r.hit, nil, "no contact")
  T.ok(W.stood ~= nil, "stood in the oncoming lane (the scenario)")
  T.ok(tStand ~= nil, "through the standing escape (back/stand)")
  -- (back behind the passed car at once, or once it has gone ahead: within 3 s of the own lane being free)
  -- (q165: the lead entry at the start is now curvature-limited, which shifts the whole timeline by a fraction of a
  -- second and the next pass attempt by its 1 s retry step: 2.4 s before, 3.2 s now; limit 3 -> 4 s)
  T.ok(W.stood and W.back and W.back - (W.free or W.stood.t) <= 4, "back in the own lane and moving within 4 s")
  T.ok(longest <= 2, "no guard wait over 2 s once the lane is free: " .. longest)
end)

-- (0.4.8 fix D, C1, Codex's A2 replay) a follower 95 m behind at 39 m/s when the start lane is otherwise free: the
-- fixed 80 m let the own car out in front of it (contact from behind, the guard ignores it). Now no back/stand
-- until it is past (it cannot slow to the own merge braking at 3 m/s^2), no contact.
T.test("vown pass 0.4.8 fix D C1: standing escape with a fast follower 95 m behind -> no back/stand before it is "
  .. "past, no contact", function()
  local r, W, _, tStand = standA2({follower = {gap = 95, v = 39}})
  io.write(string.format("vown pass 0.4.8 fix D C1: follower in %s, past %s, back/stand %s, hit %s\n",
    tostring(W.fSpawn), tostring(W.fPast), tostring(tStand), tostring(r.hit)))
  T.ok(W.stood ~= nil, "stood in the oncoming lane (the scenario)")
  T.ok(W.fSpawn ~= nil, "the follower came in")
  T.eq(r.hit, nil, "no contact")
  T.ok(tStand ~= nil and W.fPast ~= nil and tStand >= W.fPast,
    "back/stand only after the follower is past: " .. tostring(tStand) .. " vs " .. tostring(W.fPast))
end)

-- (0.4.8 fix E, Codex's re-review, Critical) a follower 220 m behind at 39 m/s, the own car settling behind the
-- passed car at 14 m/s: fix D's check let the own car accelerate freely (Codex's replay: a follower that never
-- brakes hit it 7.3 s later). Now the escape's prediction follows the follow profile: the record carries the
-- 14 m/s follow speed, the follower's braking (3 m/s^2, the first 3 s standing) and its predicted margin; a
-- follower that does brake at 3 m/s^2 does not touch the own car.
T.test("vown pass 0.4.8 fix E: standing escape, a follower 220 m behind at 39 m/s, a 14 m/s lead -> the "
  .. "prediction follows the 14 m/s lead, a follower braking at 3 m/s^2 untouched", function()
  local r, W, _, tStand = standA2({leadV = 14, follower = {gap = 220, v = 39, brake = 3}})
  local fr, rec = W.react and W.react[805], W.standRec
  io.write(string.format("vown pass 0.4.8 fix E 220: follower in %s, past %s, back/stand %s (aF %s vL %s fid %s "
    .. "fgap %s margin %s vMin %s), follower braked %s vMin %s, hit %s\n", tostring(W.fSpawn), tostring(W.fPast),
    tostring(tStand), tostring(rec and rec.aF), tostring(rec and rec.vL), tostring(rec and rec.fid),
    tostring(rec and rec.fgap), tostring(rec and rec.margin), tostring(rec and rec.vMin),
    tostring(fr and fr.braked), tostring(fr and fr.vMin), tostring(r.hit)))
  T.ok(W.stood ~= nil and W.fSpawn ~= nil, "stood in the oncoming lane, the follower came in")
  T.ok(tStand ~= nil, "through the standing escape (back/stand)")
  T.ok(rec and rec.vL and abs(rec.vL - 14) < 1, "the prediction's follow speed is the lead's 14 m/s: "
    .. tostring(rec and rec.vL))
  if tStand and not (W.fPast and tStand >= W.fPast) then
    T.eq(rec.fid, 805, "the decision judged the follower")
    T.ok(rec.aF and rec.aF <= 3 + 1e-6, "with the first 3 s standing's 3 m/s^2: " .. tostring(rec.aF))
    T.ok(rec.margin and rec.margin >= 4, "its predicted margin at least minGap: " .. tostring(rec.margin))
    T.ok(rec.vMin and rec.fv and rec.vMin < rec.fv - 10, "the follower predicted braking hard: "
      .. tostring(rec.vMin) .. " from " .. tostring(rec.fv))
  end
  T.eq(r.hit, nil, "no contact")
end)

-- (0.4.8 fix E, Codex's re-review: the standing-only A2 variant stayed head-on to the end) a stream of followers
-- 140 m apart (bumpers) at 39 m/s in the start lane, the oncoming cars standing ahead: at 3 m/s^2 no gap is
-- enough, so the follower's braking the escape asks rises to 8 (fix H; was 7) m/s^2 at 8 s standing -> out within ~10 s of
-- standing, its margin at the asked braking at least minGap, no contact with followers braking at 7 m/s^2.
-- (Codex's 120 m: the gap behind the last car gone is ~110 m, a follower reacting 1 s and braking at 7 m/s^2
-- needs ~124 m: the escape still waits there - never out in front of a follower that cannot stop at 7 m/s^2.)
-- (0.4.8 fix H: the model's follower now reacts in 0.5 s and the asked braking rises to 8 m/s^2; the simulated
-- followers still brake at only 7 m/s^2: no contact with them all the same.)
T.test("vown pass 0.4.8 fix E: standing escape before a stream of followers 140 m apart at 39 m/s -> out within "
  .. "10 s of standing, no contact with followers braking at 7 m/s^2", function()
  local r, W, _, tStand = standA2({stream = {gap = 140, v = 39, n = 12, brake = 7}})
  local rec = W.standRec
  local braked, vMin = 0, 99
  for _, fr in pairs(W.react or {}) do
    if fr.braked then braked, vMin = braked + 1, min(vMin, fr.vMin or 99) end
  end
  io.write(string.format("vown pass 0.4.8 fix E stream: stood %s, stream %s, back/stand %s (stood %s aF %s fid %s "
    .. "fgap %s fv %s margin %s), braked %d vMin %.1f, end x %.2f, hit %s\n", tostring(W.stood and W.stood.t),
    tostring(W.streamIn), tostring(tStand), tostring(rec and rec.stood), tostring(rec and rec.aF),
    tostring(rec and rec.fid), tostring(rec and rec.fgap), tostring(rec and rec.fv), tostring(rec and rec.margin),
    braked, vMin, W.x or -9, tostring(r.hit)))
  T.ok(W.stood ~= nil and W.streamIn ~= nil, "stood in the oncoming lane, the stream came in")
  T.ok(tStand ~= nil and tStand - W.stood.t <= 10, "out within 10 s of standing: " .. tostring(tStand))
  T.ok(rec and rec.aF and rec.aF <= 8 + 1e-6, "the asked braking at most 8 m/s^2: " .. tostring(rec and rec.aF))
  T.ok(rec and rec.fid ~= nil and rec.margin and rec.margin >= 4, "a follower judged, its margin at least "
    .. "minGap: " .. tostring(rec and rec.margin))
  T.eq(r.hit, nil, "no contact")
  -- (0.4.8 N5b: the escape's crawl on the arc the car drives returns ~0.3 s later, so the next, separate pass of
  -- the slow lead may still be out at the run's end: the escape's own return is what is checked)
  T.ok(W.back and tStand and W.back >= tStand, "back in the own lane after the escape: " .. tostring(W.back)
    .. ", end x " .. tostring(W.x))
end)

-- (0.4.8 fix E, Codex: recheck until the own car is back in lane) a follower first seen just after the back/stand,
-- 60 m behind at 39 m/s and not braking: while the own body is still wholly past the divider the escape is judged
-- again each round and holds the own car standing ("stand_hold"), the follower goes by, then it goes ("stand_go")
-- and returns; no contact (before, the crawl went on into the follower's lane).
T.test("vown pass 0.4.8 fix E: a follower seen after the back/stand, the body still past the divider -> held "
  .. "standing until it is by, then back, no contact", function()
  local r, W = standA2({late = {gap = 60, v = 39}})
  local hold, go = nil, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "stand_hold" and not hold then hold = r.ft[e.frame] or 0 end
    if e.rec.phase == "stand_go" and not go then go = r.ft[e.frame] or 0 end
  end
  io.write(string.format("vown pass 0.4.8 fix E late: escape %s, follower in %s, past %s (x %s), hold %s, go %s, "
    .. "end x %.2f, hit %s\n", tostring(W.tEsc), tostring(W.lateIn), tostring(W.latePast and W.latePast.t),
    tostring(W.latePast and W.latePast.x), tostring(hold), tostring(go), W.x or -9, tostring(r.hit)))
  T.ok(W.lateIn ~= nil, "the follower came in after the back/stand")
  T.ok(hold ~= nil, "held standing (stand_hold)")
  T.eq(r.hit, nil, "no contact")
  T.ok(go ~= nil and W.latePast and go >= W.latePast.t - 0.5, "let go once the follower is by: "
    .. tostring(go))
  T.ok(W.x and W.x > 1.0, "back in the own lane at the end: x " .. tostring(W.x))
end)

-- (0.4.8 fix G, G2, Codex's 2nd re-review, Critical) the late follower 60 m behind at 39 m/s comes in 0.8 s after
-- the escape's go, reacting 1 s later at 7 m/s^2: the recheck logged stand_hold, but the 0 m/s cap slowed the car
-- too gently, a corner crossed the divider, the hold cleared without stand_go and the follower hit. Now the hold
-- brakes at once at the hard rate: held before a corner reaches the divider, no contact.
T.test("vown pass 0.4.8 fix G2: a follower 60 m behind at 39 m/s seen 0.8 s into the escape -> held before the "
  .. "divider, no contact", function()
  local r, W = standA2({late = {gap = 60, v = 39, dt = 0.8, brake = 7}})
  local hold, go, holdV = nil, nil, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "stand_hold" and not hold then hold = r.ft[e.frame] or 0 end
    if e.rec.phase == "stand_go" and not go then go = r.ft[e.frame] or 0 end
  end
  local fr = W.react and W.react[806]
  io.write(string.format("vown pass 0.4.8 fix G2: escape %s, follower in %s, past %s, hold %s, go %s, corner x"
    .. " until by %.2f, follower braked %s vMin %s, end x %.2f, hit %s\n", tostring(W.tEsc), tostring(W.lateIn),
    tostring(W.latePast and W.latePast.t), tostring(hold), tostring(go), W.cornerX or -99,
    tostring(fr and fr.braked), tostring(fr and fr.vMin), W.x or -9, tostring(r.hit)))
  T.ok(W.lateIn ~= nil, "the follower came in after the escape")
  T.ok(hold ~= nil, "held (stand_hold)")
  T.eq(r.hit, nil, "no contact")
  T.ok(W.cornerX and W.cornerX < 0, "no corner reached the divider until the follower was by: "
    .. tostring(W.cornerX))
end)

-- (0.4.8 fix H, the customer: the game's own AI cars slow down readily) the standing escape's follower model
-- calibrated to the game's traffic: it reacts in 0.5 s and, after STAND_BOLD_T2 s standing, brakes at 8 m/s^2.
-- No lead, the own car from a stand: a 39 m/s follower 110 m back after 8 s standing lets the escape go, 90 m
-- keeps it waiting; in the first 3 s standing (3 m/s^2) 150 m still waits.
T.test("vown pass 0.4.8 fix H: the standing escape's follower at 39 m/s: 110 m after 8 s standing goes, 90 m "
  .. "waits, 150 m in the first 3 s waits", function()
  local r = run({segments = {{len = 600}}, speed = 0, maxS = 0.5, cars = function() return {} end})
  local VEH = vown(r.game).debugVeh()
  local style = VEH.style()
  local function rear(gap, stood)
    local ok, m = VEH.passStandRearOk(gap, 39, style, {aF = VEH.passStandFollowA(stood)})
    return ok, m
  end
  local ok110, m110 = rear(110, 8.5)
  local ok90, m90 = rear(90, 8.5)
  local ok150, m150 = rear(150, 1)
  io.write(string.format("vown pass 0.4.8 fix H: react %s, bold a %s, aF(8.5) %s; 110 m %s (margin %.1f), "
    .. "90 m %s (%.1f), 150 m first 3 s %s (%.1f)\n", tostring(VEH.PASS_STAND_REACT), tostring(VEH.STAND_BOLD_A),
    tostring(VEH.passStandFollowA(8.5)), tostring(ok110), m110, tostring(ok90), m90, tostring(ok150), m150))
  T.ok(abs(VEH.passStandFollowA(8.5) - 8) < 1e-6, "8 m/s^2 after 8 s standing: " .. VEH.passStandFollowA(8.5))
  T.ok(ok110, "110 m back after 8 s standing: free, margin " .. m110)
  T.ok(not ok90, "90 m back after 8 s standing: behind, margin " .. m90)
  T.ok(not ok150, "150 m back in the first 3 s standing: behind, margin " .. m150)
end)

-- (0.4.8 fix H2, Codex's review of fix H, Critical) after an 8 s stand a follower first appears 23 m back at 20 m/s
-- 0.8 s after the escape's go, braking at 8 m/s^2 0.5 s after it came in: the recheck under way counted the
-- reaction from the go, so a follower tracked later inherited it (0 s left with fix H's 0.5 s), the hold came one
-- observation late, a corner crossed the divider and it hit. Now the reaction gone is capped by the follower
-- track's age: held before the divider, no contact.
T.test("vown pass 0.4.8 fix H2: after an 8 s stand a follower 23 m back at 20 m/s seen 0.8 s into the escape -> "
  .. "held before the divider, no contact", function()
  local r, W, _, tStand = standA2({stand = 8, late = {gap = 23, v = 20, dt = 0.8, brake = 8, react = 0.5}})
  local hold, go = nil, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "stand_hold" and not hold then hold = r.ft[e.frame] or 0 end
    if e.rec.phase == "stand_go" and not go then go = r.ft[e.frame] or 0 end
  end
  local fr, rec = W.react and W.react[806], W.standRec
  io.write(string.format("vown pass 0.4.8 fix H2: stood %s, back/stand %s (aF %s), escape %s, follower in %s, "
    .. "past %s, hold %s, go %s, corner x until by %.2f, follower braked %s vMin %s, end x %.2f, hit %s\n",
    tostring(W.stood and W.stood.t), tostring(tStand), tostring(rec and rec.aF), tostring(W.tEsc),
    tostring(W.lateIn), tostring(W.latePast and W.latePast.t), tostring(hold), tostring(go), W.cornerX or -99,
    tostring(fr and fr.braked), tostring(fr and fr.vMin), W.x or -9, tostring(r.hit)))
  T.ok(tStand and W.stood and tStand - W.stood.t >= 8 - 0.2, "the escape after an 8 s stand: " .. tostring(tStand))
  T.ok(rec and rec.aF and abs(rec.aF - 8) < 0.3, "asking ~8 m/s^2 of the follower: " .. tostring(rec and rec.aF))
  T.ok(W.lateIn ~= nil, "the follower came in after the escape")
  T.ok(hold ~= nil, "held (stand_hold)")
  T.eq(r.hit, nil, "no contact")
  T.ok(W.cornerX and W.cornerX < 0, "no corner reached the divider until the follower was by: "
    .. tostring(W.cornerX))
end)

-- (0.4.8 fix H2, Codex's review of fix H, Minor) Codex's stream 111 m apart at 39 m/s: a car gone by slowed below
-- the moving-away threshold one observation after the go ("stand_go", then "stand_hold" at once). Minimal replay:
-- fix E's late follower (60 m back at 39 m/s) holds the escape; the first free observation after the hold is
-- followed by one that reads "ahead" (opts.flick). Now a hold resumes only after two consecutive free observations:
-- no stand_go followed by a stand_hold, back in the own lane at the end, no contact.
T.test("vown pass 0.4.8 fix H2: one free observation inside a hold -> no stand_go then stand_hold flicker, back "
  .. "in the own lane, no contact", function()
  local r, W = standA2({late = {gap = 60, v = 39}, flick = true})
  local seq, flick, last = {}, 0, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local ph, t = e.rec.phase, r.ft[e.frame] or 0
    if ph == "stand_go" or ph == "stand_hold" then
      if ph == "stand_hold" and last == "stand_go" then flick = flick + 1 end
      last = ph
      seq[#seq + 1] = string.format("%s@%.2f", ph, t)
    end
  end
  io.write(string.format("vown pass 0.4.8 fix H2 flicker: escape %s, injected %s, past %s, %s, flicker %d, end x "
    .. "%.2f, hit %s\n", tostring(W.tEsc), tostring(W.fkT), tostring(W.latePast and W.latePast.t),
    table.concat(seq, " "), flick, W.x or -9, tostring(r.hit)))
  T.ok(W.fkT ~= nil, "the one-observation blocker came in inside the hold")
  T.eq(flick, 0, "no stand_go followed by a stand_hold")
  T.eq(r.hit, nil, "no contact")
  T.ok(W.x and W.x > 1.0, "back in the own lane at the end: x " .. tostring(W.x))
end)

-- 0.4.8 fix C, F6 (d3 C, shadow 23:19:22): the "car being met" hold. The
-- own car follows a lead 15 m ahead; an oncoming car 10 m ahead of the
-- own front closes at 40 m/s (there at 8 s of following); nothing else,
-- the straight clear for 600 m. The pass may start once that car is by:
-- the start comes within ~0.5 s of the meeting (its rear past the own
-- rear), no contact.
local function beingMet(maxS)
  local met, holds = nil, {}
  local r = run({segments = {{len = 2000}}, speed = 15, x = 1.75, maxS = maxS or 14,
    cars = function(_, line, back, Lb)
      return {laneCar(661, line, 2.16 + 15 + 2.25, 15), oncomingCar(662, back, Lb, 2.16 + 10 + 2.25 + 40 * 8, 25)}
    end,
    onFrame = function(game, _, rr)
      local b = FT.boxes(rr.F)[662]
      local own = ownBox(game)
      if not met and b and b.y + b.hl < own.y - own.hl then met = game.t - rr.t0 end
      -- the body over the divider (x = 0)
      if not rr.tDiv and own.x < own.hw then rr.tDiv = game.t - rr.t0 end
    end,
    ["until"] = function(g, _, rr) return rr.tDiv ~= nil and g.t > rr.t0 + rr.tDiv + 1 end})
  for _, e in ipairs(passes(r.game, r.ev0, "skip")) do
    if e.id == 662 or e.car == 662 or e.why == "oncoming" then holds[#holds + 1] = string.format("%.2f:%s/%s",
      (e.t or -1), tostring(e.why), tostring(e.sub)) end
  end
  r.met, r.holds = met, holds
  return r
end

T.test("vown pass F6: an oncoming car 10 m ahead closing at 40 m/s, the lead 15 m ahead, clear beyond -> the pass "
  .. "starts within 0.5 s of the meeting, no contact", function()
  local r = beingMet()
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met ~= nil, "the oncoming car went by")
  local start = r.p0 and r.p0.t - r.t0
  T.ok(start ~= nil, "a pass started: " .. skipLine(r))
  T.ok(r.tDiv and r.met and r.tDiv <= r.met + 0.5, string.format("over the divider %.2f s within 0.5 s of the meeting"
    .. " %.2f s (the start %.2f s)", r.tDiv or -1, r.met or -1, start or -1))
  T.ok(r.gap[662] == nil or r.gap[662] >= 0.4, string.format("the oncoming car met clear: %.2f m", r.gap[662] or -1))
  io.write(string.format("vown pass F6: met at %.2f s, the start at %.2f s, over the divider at %.2f s, the side gap"
    .. " %.2f m; %s\n", r.met or -1, start or -1, r.tDiv or -1, r.gap[662] or -1, skipLine(r)))
end)

-- 0.4.18 (log 20261206_005702 ge_t 361-363): a pass with neither way on nor back (choice "none"), its way "stop" or
-- "a", nothing braked it and the profile went on accelerating from 28 to 37 m/s over the plan's end speed (vEnd 30),
-- into a fishtail at the road's edge. VEH.passNoneCap keeps the own speed from growing: capped at max(vEnd + 2, the
-- speed at the cap's start + 1) over the path (st.passCaps) while the way is "stop" / "a", renewed as the car nears
-- its end, gone with the choice or the way "guard". It never brakes below the speed the car has: the owner's good
-- pass of the same log (557.7-563.1, 40-42 m/s through lock flips none / stop / a, done with a gap of 14.6 m) must
-- still finish ahead.
T.test("vown pass 0.4.18: the none choice's cap (way stop / a): no growth over vEnd + 2, never below the car's own "
  .. "speed, flips of the way keep it, gone with the choice", function()
  local r = run({segments = {{len = 3000}}, speed = 20, maxS = 2, cars = function() return {} end})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  local saved = {pass = st.pass, caps = st.passCaps, dirty = st.profDirty}
  local plan = {vEnd = 30}
  st.pass = {plan = plan}
  st.passCaps = nil
  V.passNoneCap({s = 200}, 28, plan, "none", "stop")
  local cp = st.passCaps and st.passCaps[1]
  T.ok(cp and math.abs(cp[3] - 32) < 1e-9, "the cap: vEnd 30 + 2 (the car at 28 m/s)")
  T.ok(cp and cp[1] == 150 and cp[2] == 450, "the cap's range from the car's place")
  T.eq(st.profDirty, true, "the profile is rebuilt")
  local first = st.passCaps
  -- flips of the way (the good pass) keep the very same cap, whatever the speed has grown to
  V.passNoneCap({s = 210}, 33, plan, "none", "a")
  V.passNoneCap({s = 220}, 34, plan, "none", "stop")
  T.ok(st.passCaps == first, "the way's flips keep the cap")
  V.passNoneCap({s = 400}, 34, plan, "none", "a")
  T.ok(st.passCaps ~= first and st.passCaps[1][2] > 600 and st.passCaps[1][3] == 32, "renewed near its end")
  V.passNoneCap({s = 400}, 34, plan, "none", "guard")
  T.eq(st.passCaps, nil, "gone with the way \"guard\"")
  -- a car already faster than vEnd + 2 (the good pass: 39.9 m/s, vEnd below) is not braked: the cap holds its speed
  V.passNoneCap({s = 500}, 39.9, plan, "none", "stop")
  T.ok(st.passCaps and math.abs(st.passCaps[1][3] - 40.9) < 1e-9, "the car's own speed + 1 when over vEnd + 2: "
    .. tostring(st.passCaps and st.passCaps[1][3]))
  V.passNoneCap({s = 500}, 41, plan, "a", nil)
  T.eq(st.passCaps, nil, "gone with the choice")
  T.eq(st.pass.noneV, nil, "its start speed forgotten")
  st.pass, st.passCaps, st.profDirty = saved.pass, saved.caps, saved.dirty
end)

-- The same cap in a drive: the car at ~28 m/s on a free road accelerates on (its wish is far above); with the cap
-- injected at ge_t 2 (vEnd 30: 32 m/s) it must stay under it.
T.test("vown pass 0.4.18: the none choice's cap in a drive - the speed stays under vEnd + 2 where it grew on",
  function()
  local function drive(cap)
    return run({segments = {{len = 3000}}, speed = 28, maxS = 10, cars = function() return {} end,
      onFrame = function(game, st, rr)
        if cap and not rr.inj and game.t - rr.t0 > 2 then
          rr.inj = true
          local V = vown(game).debugVeh()
          st.pass = {plan = {vEnd = 30}}
          V.passNoneCap({s = 0}, 28, st.pass.plan, "none", "stop")
          rr.caps = st.passCaps
          rr.caps[1][1], rr.caps[1][2] = -1e6, 1e6 -- (the whole path: the pass's own place is not run)
          st.pass = nil
        end
        -- (no pass is committed here, so each round drops the caps: put them back, as the pass step would)
        if rr.caps and not st.passCaps then st.passCaps, st.profDirty = rr.caps, true end
        -- (after the injection, the car's speed settled: the cap, 32, is under its speed at ge_t 2, it brakes to it)
        if game.t - rr.t0 > 5 then rr.vTop = max(rr.vTop or 0, FC.speed(game.car)) end
      end})
  end
  local free, capped = drive(false), drive(true)
  io.write(string.format("vown pass 0.4.18 none cap: top speed free %.1f, capped %.1f\n", free.vTop, capped.vTop))
  T.ok(free.vTop > 33, "without the cap the car grew on: " .. free.vTop)
  T.ok(capped.vTop < 33, "with the cap it stays under vEnd + 2 (+ the loop's overshoot): " .. capped.vTop)
end)

-- q96 (docs/briefs/q96_pass_model.md): the pass value model is a shadow. With fearless/passnet_weights present the
-- dec rows carry m = {id, go, c, n, d, w} and one passnet event says it is on; the drive does not change.
local function weightsModel()
  local PN = require("env").newEnv({}).require("fearless/passnet")
  local z, one = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {1, 1, 1, 1, 1, 1, 1, 1, 1, 1}
  local w = {0, 0, 0, 0, 0, 0, 0.3, 0, 0, 0}
  local m = {format = 1, mfv = 1, id = "wire1", mean = z, sd = one, lo = {-9, -9, -9, -9, -9, -9, -9, -9, -9, -9},
    hi = {9, 9, 9, 9, 9, 9, 9, 9, 9, 9},
    heads = {crash = {kind = "lin", b = -2, w = w}, near = {kind = "const", b = -1}, done = {kind = "lin", b = 1, w = w},
      wait = {kind = "const", b = 2}}}
  m.check = {}
  for i, x in ipairs({{v = 20, vL = 10, tPass = 5, sight = 100, needSpawn = 50}, {v = 8, vL = 6, tPass = 3, sight = 60,
    needSpawn = 30, need = 20, ids = 1, hw = 4, gapMode = 1}, {v = 30, vL = 5, tPass = 9, sight = 400, needSpawn = 60}}) do
    local o = PN.eval(m, x)
    m.check[i] = {x = x, crash = o.crash, near = o.near, done = o.done, wait = o.wait, go = o.go}
  end
  return m
end

T.test("vown pass: the pass model weights are a shadow: m in the dec rows, the same decisions without it", function()
  local function drive(weights)
    return run({segments = {{len = 1500}}, speed = 20, maxS = 45,
      setup = function(g)
        if weights then g.venv.package.loaded["fearless/passnet_weights"] = weights end
      end,
      cars = function(_, line) return {laneCar(601, line, 80, 15)} end,
      ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  end
  local function trace(r)
    local out = {}
    for _, e in ipairs(events(r.game, "dec", r.ev0)) do
      local x = {}
      for k, v in pairs(e.rec.x) do x[#x + 1] = k .. "=" .. tostring(v) end
      table.sort(x)
      out[#out + 1] = table.concat({e.rec.did, e.rec.seq, e.rec.act, tostring(e.rec.why), e.rec.t or "", table.concat(x, ",")}, "|")
    end
    return out
  end
  local off, on = drive(nil), drive(weightsModel())
  local a, b = trace(off), trace(on)
  T.ok(#a >= 2, "decisions were logged")
  T.deepEq(b, a, "the same decisions with and without the weights")
  T.eq(#passes(on.game, on.ev0, "start"), #passes(off.game, off.ev0, "start"), "the same pass starts")
  T.near(on.game.car.y, off.game.car.y, 1e-9, "the same drive")
  T.near(on.game.car.x, off.game.car.x, 1e-9, "the same drive (x)")
  local offPn, onPn = events(off.game, "passnet", off.ev0), events(on.game, "passnet", on.ev0)
  T.eq(#offPn, 1, "one passnet event per run start")
  T.eq(offPn[1].rec.on, 0, "off without the file")
  T.eq(offPn[1].rec.why, "missing", "and says why")
  T.eq(#onPn, 1, "one passnet event with the weights")
  T.eq(onPn[1].rec.on, 1, "on")
  T.eq(onPn[1].rec.id, "wire1", "its id")
  for _, e in ipairs(events(off.game, "dec", off.ev0)) do T.eq(e.rec.m, nil, "no m without the weights") end
  local n, withM = 0, 0
  for _, e in ipairs(events(on.game, "dec", on.ev0)) do
    local m = e.rec.m
    n = n + 1
    local x = e.rec.x
    local full = x.v and x.vL and x.tPass and x.sight and x.needSpawn
    T.eq(m ~= nil, full ~= nil, "m exactly when the five required inputs exist")
    if e.rec.act == "start" then T.ok(m, "the commit row has a verdict") end
    if m then withM = withM + 1 end
    m = m or {id = "wire1", go = 0, c = 0, n = 0, d = 0, w = 0}
    T.eq(m.id, "wire1", "m.id")
    T.ok(m.go == 0 or m.go == 1, "m.go is 0 or 1")
    for _, k in ipairs({"c", "n", "d"}) do
      T.ok(m[k] >= 0 and m[k] <= 1 and math.abs(m[k] * 1000 - math.floor(m[k] * 1000 + 0.5)) < 1e-6, "m." .. k .. " a 3-decimal probability")
    end
    T.ok(m.w >= 0, "m.w seconds")
  end
  T.eq(n, #events(off.game, "dec", off.ev0), "as many dec rows")
  T.ok(withM >= 1, "some rows carry m")
end)

T.test("vown pass: a refused or broken weights file leaves the model off and the dec rows plain", function()
  local bad = weightsModel()
  bad.check[2].crash = bad.check[2].crash + 0.1
  local function pn(w)
    local r = run({segments = {{len = 300}}, speed = 20, maxS = 2,
      setup = function(g) g.venv.package.loaded["fearless/passnet_weights"] = w end,
      cars = function(_, line) return {laneCar(601, line, 80, 15)} end})
    return events(r.game, "passnet", r.ev0)[1], r
  end
  local ev = pn(bad)
  T.eq(ev.rec.on, 0, "a failed check vector: off")
  T.ok(tostring(ev.rec.why):find("check 2", 1, true), "why: " .. tostring(ev.rec.why))
  ev = pn("not a table")
  T.eq(ev.rec.on, 0, "not a table: off")
  T.eq(ev.rec.why, "not a table", "why")
end)

-- q117. Following close, the pass from there, the run ------------------------------------------------

-- A long straight, a lane each way, the own car at v0 behind a car at vL dist m ahead. hold (s, optional): no pass
-- wanted until then (the car settles behind it). Returns r with gap0 / v0 (the bumper gap and the own speed as
-- the pass starts), tPast (from the hold's end, or the pass's start, until the own rear is past it), tOut (s the
-- body is over the centre line) and vLow (the least own speed before it is past).
local function closePass(v0, vL, dist, hold, car)
  local r
  r = run({segments = {{len = 5000}}, speed = v0, maxS = 80,
    cars = function(g, line)
      for key, x in pairs(car or {}) do g.car.p[key] = x end
      return {laneCar(601, line, dist, vL)}
    end,
    style = function(STY) if hold then STY.fearless.passGain = 100 end end,
    onFrame = function(game, _, rr)
      if hold and game.t >= rr.t0 + hold and not rr.tFree then
        rr.tFree = game.t
        vown(game).debugVeh().STYLE.fearless.passGain = 1
      end
      local own, b, v = ownBox(game), FT.boxes(rr.F)[601], FC.speed(game.car)
      if rr.p0 and not rr.gap0 then rr.gap0, rr.vStart = behindGap(own, b), v end
      if own.y - own.hl > b.y + b.hl then
        rr.tPast = rr.tPast or game.t - (rr.tFree or rr.p0 and rr.p0.t or rr.t0)
      else
        rr.vLow = min(rr.vLow or huge, v)
      end
      rr.over = own.x - OWN_HW < 0
      local dt = game.t - (rr.tLast or game.t)
      rr.tLast = game.t
      if rr.over then rr.tOut = (rr.tOut or 0) + dt end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and not rr.over and g.t > rr.p1.t + 1 end})
  io.write(string.format("vown pass: q117 %g m/s behind %g m/s%s: start gap %.1f m at %.1f m/s, past after %.2f s, %.2f s "
    .. "over the centre, least speed %.1f, aborts %d\n", v0, vL, hold and " (followed first)" or "", r.gap0 or -1,
    r.vStart or -1, r.tPast or -1, r.tOut or -1, r.vLow or -1, #passes(r.game, r.ev0, "abort")))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  return r
end

for _, case in ipairs({{12, 12}, {20, 20}, {28, 28}}) do
  T.test("vown pass: q117 followed at " .. case[2] .. " m/s, then passed", function()
    closePass(case[1], case[2], 45, 18)
  end)
end
for _, case in ipairs({{27, 15, 220}, {33, 20, 260}, {22, 12, 150}}) do
  T.test("vown pass: q117 a slower lead, " .. case[1] .. " behind " .. case[2] .. " m/s, the road free", function()
    closePass(case[1], case[2], case[3])
  end)
end

-- q122 A. The run: the own car arrives fast on a slower car; it keeps its speed and goes by with the surplus. A long
-- straight, the lead dist m ahead; onc (m, optional): an oncoming car starting that far ahead of the own start at 20 m/s
-- (it has gone by before the own car arrives). Returns r with the gap and speed where the speed first falls 0.5 m/s below
-- its peak (the lift), the gap and surplus at the pass's start, the least speed and the seconds from the first frame until
-- the own rear is past the lead (the lift's cost: the most the speed fell under its peak before that).
local function runUp(v0, vL, dist, onc, lim)
  local r
  r = run({segments = {{len = 6000}}, speed = v0, maxS = 70,
    cars = function(g, line, back, L)
      g.car.p.accelMax = 2 -- a car that gains little speed on the way (the sim's own tops out at 65 m/s)
      local cars = {laneCar(601, line, dist, vL)}
      if onc then cars[2] = oncomingCar(602, back, L, onc, 20) end
      return cars
    end,
    onFrame = function(game, _, rr)
      local own, b, v = ownBox(game), FT.boxes(rr.F)[601], FC.speed(game.car)
      local past = own.y - own.hl > b.y + b.hl
      if not past then rr.vPeak = max(rr.vPeak or 0, v) end
      if not past then rr.drop = max(rr.drop or 0, rr.vPeak - v) end
      if not rr.lift and not past and v < rr.vPeak - 0.5 then rr.lift = {gap = behindGap(own, b), v = v} end
      if rr.p0 and not rr.gap0 then rr.gap0, rr.vStart = behindGap(own, b), v end
      if past then rr.tPast = rr.tPast or game.t - rr.t0 end
      local ob = FT.boxes(rr.F)[602]
      if ob and not rr.metGap and ob.y < own.y then rr.metGap = behindGap(own, b) end
    end,
    ["until"] = function(g, _, rr) return rr.tPast ~= nil and g.t > rr.t0 + rr.tPast + 2 end})
  local l = r.lift
  io.write(string.format("vown pass: q122 %g m/s on %g m/s from %g m%s: lift %s, start gap %.1f m surplus %.1f m/s, lift cost %.1f m/s "
    .. "(peak %.1f), past after %.1f s, aborts %d%s\n", v0, vL, dist, onc and " (oncoming gone by)" or "",
    l and string.format("at %.0f m, %.1f m/s", l.gap, l.v) or "none", r.gap0 or -1, (r.vStart or -1) - vL, r.drop or -1, r.vPeak,
    r.tPast or -1, #passes(r.game, r.ev0, "abort"), r.metGap and string.format(", met at gap %.0f", r.metGap) or ""))
  T.eq(r.hit, nil, "no contact")
  T.ok((r.drop or 99) <= (lim and lim.drop or 2.3), string.format("the lift costs %.1f m/s", r.drop or -1))
  if lim then
    T.ok((r.gap0 or 0) >= lim.gap0, string.format("the pass started %.1f m behind", r.gap0 or -1))
  else
    T.eq(#guardEvents(r.game, "brake", r.ev0), 0, "no guard braking")
  end
  return r
end

-- (q129, the 11.12. game crash) A slow car appears 200 m ahead of a car at motorway speed (the game moved it there):
-- the pass line's ground probe ends in ~0.3 s (vobstacle probeBudget), the pass starts far behind it. Before, the
-- probe took ~2 s: at 80 m/s the car braked 49 m/s and started 32 m behind; at 60 m/s 24 m/s and 69 m. Now ~23 and
-- ~13 m/s: the guard still brakes while the own body is not yet beside the passed car (its full envelope then).
for _, case in ipairs({{80, 21, {drop = 28, gap0 = 120}}, {60, 21, {drop = 18, gap0 = 100}}}) do
  T.test("vown pass: q129 " .. case[1] .. " m/s onto a " .. case[2] .. " m/s car 200 m ahead -> the pass starts early", function()
    runUp(case[1], case[2], 200, nil, case[3])
  end)
end

for _, case in ipairs({{31, 13, 300, 585}, {25, 17, 300, 755}, {36, 20, 300, 670}}) do
  T.test("vown pass: q122 run " .. case[1] .. " m/s on " .. case[2] .. " m/s, the road free", function()
    runUp(case[1], case[2], case[3])
  end)
  T.test("vown pass: q122 run " .. case[1] .. " m/s on " .. case[2] .. " m/s, an oncoming car gone by", function()
    runUp(case[1], case[2], case[3], case[4])
  end)
end

-- q122 A. The pass refused late: a car stands in the oncoming lane 130 m beyond the lead's start, so the pass is wanted
-- but not possible until the lead is by it. The car brakes behind the lead (noAbs: a car without ABS) with no contact;
-- the line reports where the speed first fell 2 m/s under its peak.
local function refusedLate(v0, vL, noAbs)
  local r
  r = run({segments = {{len = 6000}}, speed = v0, maxS = 45,
    cars = function(g, line, back, L)
      g.car.p.accelMax = 2
      if noAbs then g.car.p.abs = false end
      return {laneCar(601, line, 300, vL), oncomingCar(602, back, L, 430, 0)}
    end,
    onFrame = function(game, _, rr)
      local own, b, v = ownBox(game), FT.boxes(rr.F)[601], FC.speed(game.car)
      local gap = behindGap(own, b)
      rr.vPeak = max(rr.vPeak or 0, v)
      if not rr.lift and v < rr.vPeak - 2 then rr.lift = {gap = gap, v = v} end
      if gap > 0 and not rr.beside then rr.gapLow = min(rr.gapLow or huge, gap) else rr.beside = true end
    end})
  local l = r.lift
  io.write(string.format("vown pass: q122 refused for good %g m/s on %g m/s%s: speed fell 2 m/s under its peak %.1f at %s, "
    .. "least gap %.1f m, aborts %d\n", v0, vL, noAbs and " (no ABS)" or "", r.vPeak or -1,
    l and string.format("a gap of %.0f m (%.1f m/s)", l.gap, l.v) or "none", r.gapLow or -1, #passes(r.game, r.ev0, "abort")))
  T.eq(r.hit, nil, "no contact")
  return r
end

for _, case in ipairs({{31, 13}, {25, 17}, {36, 20}}) do
  T.test("vown pass: q122 refused for good, " .. case[1] .. " m/s on " .. case[2] .. " m/s -> settles behind it, no contact",
    function() refusedLate(case[1], case[2]) end)
end
T.test("vown pass: q122 refused for good, 31 m/s on 13 m/s, no ABS -> settles behind it, no contact", function()
  refusedLate(31, 13, true)
end)

-- q122 A item 4. The passed car speeds up VL -> VT (3 m/s^2) once the own car is over the divider, on a free road: the
-- pass goes on and the car gets by, no turn back behind it (the end of the plan drifts, the way on still validates).
-- onc (m): an oncoming car comes in that far ahead of the own car one second after the speed-up: the pass is then
-- finished or ended behind the lead, no contact either way.
local function leadSpeedsUp(v0, VL, VT, onc)
  local tAcc, Lb
  local function lead(t)
    if not tAcc or t <= tAcc then return VL end
    return min(VT, VL + 3 * (t - tAcc))
  end
  local r = run({segments = {{len = 4000}}, speed = v0, maxS = 70,
    cars = function(g, line, back, L)
      Lb = L
      g.car.p.accelMax = 3
      return {laneCar(601, line, 150, lead), oncomingCar(602, back, L, 0, 20, true)}
    end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not tAcc and ps and ps.crossed then
        tAcc = game.t
        rr.acc = {t = game.t, ev = #game.events + 1}
      end
      if onc and tAcc and not rr.spawned and game.t >= tAcc + 1 then
        rr.spawned = game.t
        FT.respawn(rr.F, 602, Lb - (game.car.y + onc))
      end
    end,
    ["until"] = function(g, st, rr) return rr.acc ~= nil and g.t > rr.acc.t + 20 and not (st and st.pass) end})
  local ev = {}
  for _, e in ipairs(passes(r.game, r.ev0)) do
    if e.phase ~= "skip" and e.phase ~= "prep" then ev[#ev + 1] = e.phase .. ":" .. tostring(e.why or e.trigger) end
  end
  io.write(string.format("vown pass: q122 passed car %g -> %g m/s, own %g%s: %s; side gap %.2f m\n", VL, VT, v0,
    onc and ", an oncoming car comes in" or "", table.concat(ev, " "), r.gap[601] or -1))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.acc ~= nil, "the lead sped up after the divider: " .. trail(r.game))
  return r
end

for _, case in ipairs({{28, 17, 22}, {33, 26, 29}}) do
  T.test("vown pass: q122 the passed car speeds up " .. case[2] .. " -> " .. case[3] .. " m/s on a free road -> the car gets by",
    function()
      local r = leadSpeedsUp(case[1], case[2], case[3])
      T.eq(#passes(r.game, r.acc.ev, "back"), 0, "no turn back behind it")
      T.ok(#passes(r.game, r.acc.ev, "done") >= 1, "the pass done: " .. trail(r.game))
    end)
  T.test("vown pass: q122 the passed car speeds up " .. case[2] .. " -> " .. case[3] .. " m/s, an oncoming car comes in -> "
    .. "no contact", function()
    leadSpeedsUp(case[1], case[2], case[3], 400)
  end)
end

-- q141 (0.4.29 log 20261213_012516 ge_t 969-981, crash 36 -> 0 m/s): a double pass, own ~36 m/s out past the
-- divider with the first lead just behind and the second lead (20.5 m/s) a few tens of metres ahead, an oncoming
-- car (15 m/s, a constant speed) first seen ~190 m ahead, closing at ~50 m/s (3.7 s). (a) is refused (the
-- oncoming car in the out-stretch), (b) alongside; the slot between the two leads was refused on the front only:
-- the own car braking after the reaction (the car did not brake at all for ~0.5 s, full throttle, until the
-- guard's own trigger), 23 m (bumpers) at 15 m/s closing. The guard then stopped the car in the oncoming lane,
-- the second lead alongside for 3 s: head-on. Now the return into the slot is judged with the braking starting at
-- once (the pass's own decision, no perception delay: the slot's front car has been tracked for seconds).
local function q141Run(s802, vOnc, dOnc, vLead, now)
  local Lb, tR = nil, nil
  local function v901(t) return tR and vOnc or 0 end
  local W = {}
  local r = run({segments = {{len = 3000}}, speed = 29, maxS = 40, noGapNow = not now,
    cars = function(_, line, back, L)
      Lb = L
      return {laneCar(801, line, 70, vLead), laneCar(802, line, s802, vLead - 0.5),
        oncomingCar(901, back, L, 0, v901, true)}
    end,
    onFrame = function(game, st, rr)
      rr.ft = rr.ft or {}
      rr.ft[game.frame] = game.t
      local ps = st and st.pass
      local b1, b2 = FT.boxes(rr.F)[801], FT.boxes(rr.F)[802]
      if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= -6 then
        rr.spawned = {t = game.t, x = ownBox(game).x, v = FC.speed(game.car), lead = b1.y - game.car.y,
          next = b2 and b2.y - game.car.y or -1}
        tR = game.t
        FT.respawn(rr.F, 901, Lb - (game.car.y + dOnc))
      end
      local own = ownBox(game)
      local b9 = rr.spawned and FT.boxes(rr.F)[901]
      if b9 and not rr.met and b9.y < game.car.y + 5 then rr.met = {t = game.t, x = own.x} end
      W.x = own.x
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 12 end})
  local evs = {}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" and x.phase ~= "prep" then
      evs[#evs + 1] = string.format("%s/%s@%.2f", tostring(x.phase), tostring(x.why or x.choice or x.way),
        (r.ft[e.frame] or 0) - r.t0)
    end
  end
  local nb = #guardEvents(r.game, "brake", r.ev0)
  local sp = r.spawned
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "lock" and e.rec.choice == "none" then
      io.write(string.format("vown pass q141 none lock: carA %s carB %s whyB %s gapWhy %s\n", tostring(e.rec.carA),
        tostring(e.rec.carB), tostring(e.rec.whyB), tostring(e.rec.gapWhy)))
    end
  end
  io.write(string.format("vown pass q141 s802 %d: spawned %s (x %.2f v %.1f lead %.1f next %.1f), met %s x %.2f, "
    .. "guard brakes %d, end x %.2f, events %s, hit %s\n", s802, tostring(sp and sp.t), sp and sp.x or -9,
    sp and sp.v or -1, sp and sp.lead or -1, sp and sp.next or -1, tostring(r.met and r.met.t),
    r.met and r.met.x or -9, nb, W.x or -9, table.concat(evs, " "), tostring(r.hit)))
  return r, W, evs, nb
end

T.test("vown pass q141: the double pass's scene with the second lead ~28 / ~32 / ~36 m ahead -> no contact",
  function()
  for _, s802 in ipairs({100, 108, 112}) do
    local r = q141Run(s802, 15, 190, 29, true)
    T.ok(r.spawned ~= nil, s802 .. ": spawned")
    T.eq(r.hit, nil, s802 .. ": no contact")
  end
end)

-- q141: the slot's front car 20 m (bumpers) ahead at 20 m/s, own 35 m/s (closing 15), not braking yet, stopCap 7:
-- braking at once takes 15^2 / 14 = 16 m + minGap, braking after the reaction ~4-8 m more. Before, the slot was
-- refused on "front" at 20 m (the car then went alongside the front car while the guard braked it); now it fits
-- with the braking from this frame (info.now). At 14 m neither fits; with PASS_GAPNOW_NOW off the 20 m case is
-- refused as before.
T.test("vown pass q141: the slot's front gap judged with the braking from this frame when the car does not brake "
  .. "yet", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 0.5, cars = function() return {} end})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  local saved = {traffic = st.traffic, vehBrake = st.vehBrake, deficitCap = st.deficitCap, passCar = V.passCar,
    gapEase = st.gapEase, laneGapBack = st.laneGapBack}
  local d, pr = {front = 2.16, rear = 2.44}, {s = 100}
  local cars = {}
  V.passCar = function(id) local c = cars[id]; return c and {s = c.s, v = c.v, hl = c.hl, d = c.d} end
  st.traffic = {tracks = {[1] = {accel = 0}, [2] = {accel = 0}}}
  st.vehBrake = nil
  st.deficitCap = 7
  local res = {}
  for _, gap in ipairs({14, 20}) do
    -- the passed car 8 m (bumpers) behind at 20 m/s, the slot's front car gap m ahead at 20 m/s
    cars = {[1] = {s = 100 - 2.44 - 8 - 2.25, v = 20, hl = 2.25, d = 0},
      [2] = {s = 100 + 2.16 + gap + 2.25, v = 20, hl = 2.25, d = 0}}
    for _, now in ipairs({true, false}) do
      V.PASS_GAPNOW_NOW = now
      local ok, gi = V.passGapNow({ids = {1}, gap = {front = 2}}, pr, 35, V.style(), d)
      res[gap .. tostring(now)] = {ok = ok, why = gi and gi.why, now = gi and gi.now}
      io.write(string.format("vown pass q141 gap %d now-check %s: ok %s why %s now %s stopCap %.2f\n", gap,
        tostring(now), tostring(ok), tostring(gi and gi.why), tostring(gi and gi.now), V.stopCap()))
    end
  end
  V.PASS_GAPNOW_NOW = nil
  st.traffic, st.vehBrake, st.deficitCap, V.passCar = saved.traffic, saved.vehBrake, saved.deficitCap, saved.passCar
  st.gapEase, st.laneGapBack = saved.gapEase, saved.laneGapBack
  T.eq(res["20true"].ok, true, "20 m: fits with the braking from this frame")
  T.eq(res["20true"].now, true, "20 m: flagged as the immediate braking")
  T.eq(res["20false"].ok, false, "20 m, the old rule: refused")
  T.eq(res["20false"].why, "front", "20 m, the old rule: on the front")
  T.eq(res["14true"].ok, false, "14 m: refused either way")
  T.eq(res["14true"].why, "front", "14 m: on the front")
end)

-- q164d (G1b s802 92): out past the divider with every queue car behind and none ahead, neither way on nor back
-- (an oncoming car respawned out there): the return into the start lane is judged on the rear alone (it used to be
-- refused "clear": the guard then braked the car to a stop in the oncoming lane, head-on). A passed car right
-- behind and faster than the own car still refuses it ("rear"); VEH.passAheadFits is the way on ahead of the
-- passed cars before the meeting (the guard's brake waits).
T.test("vown pass q164d: past every passed car the return is judged on the rear alone; the way on ahead before "
  .. "the meeting", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 0.5, cars = function() return {} end})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  local saved = {traffic = st.traffic, vehBrake = st.vehBrake, passCar = V.passCar}
  local d, pr = {front = 2.16, rear = 2.44}, {s = 100}
  local cars = {}
  V.passCar = function(id) local c = cars[id]; return c and {s = c.s, v = c.v, hl = c.hl, d = c.d} end
  st.traffic = {tracks = {[1] = {accel = 0}}}
  st.vehBrake = nil
  local res = {}
  -- the passed car 8 m (bumpers) behind: at 20 m/s (own 35 m/s the gap grows) and at 40 m/s (it closes in)
  for _, vB in ipairs({20, 40}) do
    cars = {[1] = {s = 100 - 2.44 - 8 - 2.25, v = vB, hl = 2.25, d = 0}}
    local ok, gi = V.passGapNow({ids = {1}}, pr, 35, V.style(), d, true)
    res[vB] = {ok = ok, why = gi and gi.why, front = gi and gi.front}
    local ok0, gi0 = V.passGapNow({ids = {1}}, pr, 35, V.style(), d)
    res[vB].plain = {ok = ok0, why = gi0 and gi0.why}
  end
  -- the way on ahead: the passed car 30 m ahead at 20 m/s, own 40 m/s: 2.4 s to be passGap past it + the return
  cars = {[1] = {s = 100 + 30, v = 20, hl = 2.25, d = 0}}
  local plan = {ids = {1}}
  local fitsLate = V.passAheadFits(plan, pr, 40, d, V.style(), 3.9)
  local fitsSoon = V.passAheadFits(plan, pr, 40, d, V.style(), 3.0)
  local fitsSlot = V.passAheadFits({ids = {1}, gap = {front = 2}}, pr, 40, d, V.style(), 9)
  st.traffic, st.vehBrake, V.passCar = saved.traffic, saved.vehBrake, saved.passCar
  T.eq(res[20].ok, true, "the passed car behind and slower: fits on the rear alone")
  T.eq(res[20].why, "fits", "why: fits")
  T.eq(res[20].front, nil, "no front car in the info")
  T.eq(res[20].plain.ok, false, "any other refusal than an oncoming car: the pass's own end decides")
  T.eq(res[20].plain.why, "clear", "why: clear")
  T.eq(res[40].ok, false, "the passed car closing in: refused")
  T.eq(res[40].why, "rear", "refused on the rear")
  T.eq(fitsLate, true, "the way on ahead is done before a meeting 3.9 s away")
  T.eq(fitsSoon, false, "... and not before one 3 s away")
  T.eq(fitsSlot, false, "not with a slot's front car (VEH.passGapNow judges that)")
  -- Codex review: carA is nil when the drive profile ends before the planned return; the oncoming car noneWay's guard
  -- brakes for (wid) opens the rear-only return just the same
  local Tr = {tracks = {[7] = {class = "oncoming"}, [8] = {class = "lead"}}}
  T.eq(V.passOncoming(Tr, nil, 7), true, "carA nil + noneWay's car oncoming: the rear-only return opens")
  T.eq(V.passOncoming(Tr, 7, nil), true, "carA oncoming: opens")
  T.eq(V.passOncoming(Tr, nil, 8), false, "carA nil + noneWay's car a lead: stays closed")
  T.eq(V.passOncoming(Tr, nil, nil), false, "no car at all: stays closed")
  T.eq(V.passOncoming(Tr, 99, 98), false, "unknown tracks: stays closed")
end)

-- q156n (diag cases 2 and 3, log of 13.12.): a committed pass out past the divider, the own car alongside / just behind
-- the lead's rear at a big speed surplus, an oncoming car that appears only now (a bold start does not see it): the way
-- on ahead is refused (it meets the oncoming car first), the way back is refused ("alongside" / "brake": the own front is
-- inside minGap of the lead's rear) -> choice "none" -> the guard braked at stopA in the oncoming lane, ~4-5 s to fall
-- behind the lead, so the car stood / crawled out there with the oncoming car 0.15-0.6 s away. Now the way out of the
-- oncoming lane that ends EARLIER is taken (on ahead or back). Scenes (the lead's start distance s0 sets the own speed when alongside, ~27 m/s): A own front ~2 m past the lead's
-- rear, ttc 2.6 s (from ttc 2.9 main takes the way on ahead by itself: VEH.passAheadFits); B ~2.5 m behind it, ttc 2.4 s; C (control) the lead speeds up to 29.3 m/s so the own car is only ~0.7 m/s
-- faster, front ~1 m past its rear, ttc 3 s: back is the earlier way, the car must not take way "a".
local function q156nScene(o)
  local vOwn, vL = o.vOwn or 24, o.vL or 18 -- (the pass lifts the own car to ~27 m/s by the time it is alongside)
  local vOnc, W, tL = 18, {}, nil
  local function vLead(t)
    if o.leadJump and tL and t >= tL then return o.leadJump end
    return vL
  end
  local r = run({segments = {{len = 3000}}, speed = vOwn, maxS = 30,
    cars = function(_, line, back, L)
      W.L = L
      return {laneCar(801, line, o.s0 or 70, vLead), oncomingCar(901, back, L, 0, vOnc, true)}
    end,
    onFrame = function(game, st, rr)
      rr.ft = rr.ft or {}
      rr.ft[game.frame] = game.t
      local ps = st and st.pass
      local b1 = FT.boxes(rr.F)[801]
      if not rr.spawned and ps and ps.crossed and b1 and b1.y - game.car.y <= o.thr then
        rr.spawned = {t = game.t, x = ownBox(game).x, v = FC.speed(game.car), lead = b1.y - game.car.y}
        -- the front car's rear relative to the own front: > 0 the own front is past it
        rr.spawned.front = (game.car.y + 2.16) - (b1.y - 2.25)
        tL = game.t
        local dOnc = o.ttc * (FC.speed(game.car) + vOnc) + 2.16 + 2.25
        FT.respawn(rr.F, 901, W.L - (game.car.y + dOnc))
        rr.spawned.ttc = o.ttc
      end
      local own = ownBox(game)
      local b9 = rr.spawned and FT.boxes(rr.F)[901]
      if b9 and not rr.met then
        local gap = (b9.y - 2.25) - (game.car.y + 2.16)
        if gap <= 0 then rr.met = {t = game.t, x = own.x, v = FC.speed(game.car)} end
      end
      if rr.spawned and not rr.met then
        local lat = own.x - 1.75
        if abs(lat) > 1.75 then
          W.vOut = min(W.vOut or huge, FC.speed(game.car))
          W.tOut = (W.tOut or 0) + (game.frameDt and game.frameDt() or 1 / 60)
        end
      end
      if rr.spawned and not rr.met and b9 then W.gapLast = (b9.y - 2.25) - (game.car.y + 2.16) end
      W.x = own.x
      if rr.spawned and not rr.met and game.t - rr.spawned.t >= (W.nextTr or 0) then
        W.nextTr = (W.nextTr or 0) + 0.5
        W.tr = (W.tr or "") .. string.format(" %.1f:v%.1f/x%.2f/g%.1f", game.t - rr.spawned.t, FC.speed(game.car), own.x,
          W.gapLast or -1)
      end
    end,
    ["until"] = function(g, _, rr) return rr.spawned ~= nil and g.t > rr.spawned.t + 8 end})
  local sp = r.spawned
  local evs, lockNone, ways = {}, nil, {}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase ~= "skip" then
      evs[#evs + 1] = string.format("%s/%s@%.2f", tostring(x.phase), tostring(x.why or x.choice or x.way),
        (r.ft[e.frame] or 0) - r.t0)
    end
    if sp and x.phase == "lock" and x.choice == "none" then lockNone = lockNone or x end
    if sp and x.phase == "none" then ways[#ways + 1] = x end
  end
  local nb = #guardEvents(r.game, "brake", r.ev0)
  io.write(string.format("vown pass q156n %s: spawned %s (x %.2f v %.1f lead %.1f front-past-rear %.2f ttc %s), met %s x %.2f "
    .. "v %.1f, v out %s (%.2f s), guard brakes %d, end x %.2f, events %s, hit %s\n", o.name, tostring(sp and sp.t),
    sp and sp.x or -9, sp and sp.v or -1, sp and sp.lead or -1, sp and sp.front or -99, tostring(sp and sp.ttc),
    tostring(r.met and r.met.t), r.met and r.met.x or -9, r.met and r.met.v or -1, tostring(W.vOut), W.tOut or 0, nb,
    W.x or -9, table.concat(evs, " "), tostring(r.hit)))
  io.write("vown pass q156n " .. o.name .. " trace (s after the spawn: v / x / bumper gap to 901):" .. (W.tr or "") .. "\n")
  io.write(string.format("vown pass q156n %s none lock: carA %s whyB %s gapWhy %s; ways %s\n", o.name,
    tostring(lockNone and lockNone.carA), tostring(lockNone and lockNone.whyB), tostring(lockNone and lockNone.gapWhy),
    (function()
      local t = {}
      for _, x in ipairs(ways) do t[#t + 1] = tostring(x.way) .. "/" .. tostring(x.car) end
      return table.concat(t, ",")
    end)()))
  return r, W, sp, ways
end

local function q156nOut(label, r, W, sp, vL, xMin)
  T.ok(sp ~= nil and sp.x < 0.5, label .. ": spawned with the own car out past the divider: " .. tostring(sp and sp.x))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok((W.vOut or huge) >= 0.7 * vL, string.format("%s: never stands or crawls in the oncoming lane: min v %s vs %.1f",
    label, tostring(W.vOut), 0.7 * vL))
  T.ok(r.met ~= nil and r.met.x > xMin, label .. ": (Codex P3: the meeting observed) back in the own lane before the bumper gap reaches 0: x "
    .. tostring(r.met and r.met.x) .. " > " .. xMin)
end

T.test("vown pass q156n A: alongside the lead, an oncoming car 2.6 s away -> out of the oncoming lane by the earlier "
  .. "way, no stop out there", function()
  local r, W, sp = q156nScene({name = "A", s0 = 14, thr = 2.41, ttc = 2.6})
  q156nOut("A", r, W, sp, 18, 1.25)
end)

T.test("vown pass q156n B: 2.5 m behind the lead's rear, an oncoming car 2.3 s away -> out of the oncoming lane by "
  .. "the earlier way, no crawl out there", function()
  local r, W, sp = q156nScene({name = "B", s0 = 8, thr = 6.91, ttc = 2.4})
  -- (B: with the oncoming car 2.4 s away only the centre over the line (x > 0) is reachable, 0.4 m clear of it
  -- (fixed); main stood at 0 m/s out there and hit it, and from ttc 2.5 main passes too, so no stricter window exists)
  q156nOut("B", r, W, sp, 18, 0)
end)

T.test("vown pass q156n C: the own car barely faster than the lead, front ~1 m past its rear -> back is the earlier "
  .. "way, the car falls back (no way a), no contact", function()
  local r, W, sp, ways = q156nScene({name = "C", s0 = 14, thr = 3.41, ttc = 3.0, leadJump = 29.3})
  T.ok(sp ~= nil and sp.x < 0.5, "C: spawned with the own car out past the divider: " .. tostring(sp and sp.x))
  T.eq(r.hit, nil, "C: no contact")
  local wayA = false
  for _, x in ipairs(ways) do if x.way == "a" and x.car == 901 then wayA = true end end
  T.eq(wayA, false, "C: no none-way \"a\" for the oncoming car")
end)

-- q156o (the back-earlier case): B's geometry (the own front ~2.4 m behind the lead's rear, 24-25 vs 18 m/s) with the
-- lead 11 / 14 m ahead at the start: the way back is out before the meeting (tB < tMB) but ends under 0.7 of the lead's
-- speed. Before, that refusal let way "a" win with a negative slack (the car sped up alongside, contact out there at
-- ttc 2.6), and once the way back ran (lock b, "back"), the swerve took the returning line for one in the oncoming
-- lane and held it beyond the oncoming car's centre: the car stood at x -2.3 until it was hit. Now: no contact, back in
-- the own lane at the bumper gap 0. (ttc 2.3 at s0 11 stays out of reach: tB 3.15 > tMB 3.11.)
for _, c in ipairs({{11, 2.6}, {11, 3.0}, {14, 2.6}, {14, 3.0}}) do
  T.test(string.format("vown pass q156o: 2.4 m behind the lead's rear (s0 %d), an oncoming car %.1f s away -> the way "
    .. "back, the car returns into its lane before the meeting, no contact", c[1], c[2]), function()
    local name = "q156o " .. c[1] .. "/" .. c[2]
    local r, W, sp = q156nScene({name = name, s0 = c[1], thr = 6.91, ttc = c[2]})
    T.ok(sp ~= nil and sp.x < 0.5 and sp.front < 0, name .. ": spawned out past the divider, behind the lead's rear: "
      .. tostring(sp and sp.x) .. " / " .. tostring(sp and sp.front))
    T.eq(r.hit, nil, name .. ": no contact")
    T.ok((W.vOut or huge) >= 3, name .. ": (Codex P3) never stands in the oncoming lane: min v " .. tostring(W.vOut))
    T.ok(r.met ~= nil and r.met.x > 1.25, name .. ": back in the own lane at the bumper gap 0: x "
      .. tostring(r.met and r.met.x))
  end)
end

-- q156n unit: VEH.passBackT (the way back's time at the braking, the lead at its constant speed) and VEH.passAheadT, the
-- two times the earlier of which the none branch takes out of the oncoming lane.
T.test("vown pass q156n: passBackT alongside / behind / standing, and the earlier of the two ways", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 0.5, cars = function() return {} end})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  local saved = {traffic = st.traffic, passCar = V.passCar}
  local d, pr, sty = {front = 2.16, rear = 2.44}, {s = 100}, V.style()
  local minGap, merge, a = sty.minGap or 4, V.PASS_GAPNOW_MERGE_T, 6
  local cars = {}
  V.passCar = function(id) local c = cars[id]; return c and {s = c.s, v = c.v, hl = c.hl, d = c.d} end
  -- the lead's rear `past` m behind the own front (negative: the own front is that far behind the rear)
  local function lead(past, vL) cars = {[1] = {s = 100 + d.front - past + 2.25, v = vL, hl = 2.25, d = 0}} end
  local plan = {id = 1, ids = {1}}
  -- alongside (front 2 m past the rear), 30 vs 18 m/s: the own front is minGap behind the rear again at the later root
  lead(2, 18)
  local tAlong = V.passBackT(plan, pr, 30, d, sty, a)
  local t = tAlong - merge
  T.ok(math.abs(2 + 12 * t - a * t * t / 2 + minGap) < 1e-6, "alongside: p(t) = -minGap at t " .. t)
  T.ok(t > 3, "alongside at a 12 m/s surplus: seconds to fall back: " .. t)
  -- the own car stops before it gets there (v 4, lead 18, front 20 m past the rear): the lead drives away from the stand
  lead(20, 18)
  local tStand = V.passBackT(plan, pr, 4, d, sty, a)
  local ts = 4 / a
  local cs = 20 + minGap + (4 - 18) * ts - a * ts * ts / 2 -- the own front's gap to the line minGap behind the rear at the stand
  T.ok(math.abs(tStand - merge - (ts + cs / 18)) < 1e-6, "standing: the lead drives away from the stand: " .. tStand)
  -- already minGap + behind and slower: only the merge
  lead(-8, 25)
  T.eq(V.passBackT(plan, pr, 20, d, sty, a), merge, "behind and slower: the merge alone")
  -- a lead that stands never lets a standing car get behind it
  lead(2, 0)
  T.eq(V.passBackT(plan, pr, 0, d, sty, a), math.huge, "both standing, the front past the rear: never")
  cars = {}
  T.eq(V.passBackT(plan, pr, 30, d, sty, a), nil, "no lead: nil")
  -- the earlier way: fast alongside -> on ahead; a small surplus just behind -> back
  lead(2, 18)
  cars[2] = nil
  local tA1, tB1 = V.passAheadT(plan, pr, 40, d, sty), V.passBackT(plan, pr, 40, d, sty, a)
  T.ok(tA1 and tB1 and tA1 < tB1, string.format("40 vs 18 m/s alongside: ahead %.2f < back %.2f", tA1 or -1, tB1 or -1))
  lead(-3, 18)
  local tA2, tB2 = V.passAheadT(plan, pr, 20, d, sty), V.passBackT(plan, pr, 20, d, sty, a)
  T.ok(tA2 and tB2 and tB2 < tA2, string.format("20 vs 18 m/s 3 m behind the rear: back %.2f < ahead %.2f", tB2 or -1, tA2 or -1))
  T.eq(V.passAheadT({id = 1, ids = {1}, gap = {front = 2}}, pr, 40, d, sty), nil, "a slot's front car: no ahead time")
  T.eq(V.passAheadT(plan, pr, 18.3, d, sty), nil, "no speed surplus: no ahead time")
  st.traffic, V.passCar = saved.traffic, saved.passCar
end)

-- q156n round 2 (the edge window): A's geometry with the lead 25 m ahead (own ~35 m/s alongside) and the oncoming car
-- only 1.9 s away: neither way on ahead nor back fits, and main's guard brake delays the meeting (x 1.35-1.51 at the
-- bumper gap 0 at ttc 1.8-2.0). Judged by the exit time alone the car held its speed and merged later (x 0.14-0.44);
-- judged by the slack to the meeting it must be no worse than main (x >= main - 0.2 m), no contact.
T.test("vown pass q156n edge: alongside at ~35 m/s, an oncoming car 1.9 s away -> no later in the own lane than "
  .. "the guard's braking was, no contact", function()
  local r, W, sp = q156nScene({name = "edge", s0 = 25, thr = 2.41, ttc = 1.9})
  T.ok(sp ~= nil and sp.x < 0.5, "edge: spawned with the own car out past the divider: " .. tostring(sp and sp.x))
  T.eq(r.hit, nil, "edge: no contact")
  T.ok(r.met == nil or r.met.x >= 1.3, "edge: in the own lane at the bumper gap 0 (main 1.50 minus 0.2): x "
    .. tostring(r.met and r.met.x))
end)

T.test("vown pass q156n: passMeetBrakeT, the meeting while the own car brakes", function()
  local V = vown(run({segments = {{len = 600}}, speed = 20, maxS = 0.5, cars = function() return {} end}).game).debugVeh()
  -- 30 m/s vs 18 m/s oncoming, ttc 2 s (D 96 m), braking at 6: t solves 48 t - 3 t^2 = 96
  local t = V.passMeetBrakeT(2, 30, 18, 6)
  T.ok(math.abs(48 * t - 3 * t * t - 96) < 1e-6 and t > 2 and t < 5, "rolling: the smaller root: " .. tostring(t))
  -- a standstill before the meeting: v 6, vo 18, a 6 (stands after 1 s, 3 m), D = 5 * 24 = 120: (120 - 3) / 18
  T.ok(math.abs(V.passMeetBrakeT(5, 6, 18, 6) - (120 - 3) / 18) < 1e-9, "standing: the oncoming car closes the rest")
  T.eq(V.passMeetBrakeT(5, 6, 0, 6), math.huge, "an oncoming car that stands: never")
  T.eq(V.passMeetBrakeT(0, 30, 18, 6), 0, "already there: 0")
  T.eq(V.passMeetBrakeT(2, 30, 18, 0), nil, "no braking rate: nil")
end)
