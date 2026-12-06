local T = require("testlib")
local H = require("ge_drive")
local FC = require("fake_car")

local function losses(game)
  local n = 0
  for _, e in ipairs(H.events(game, "stopping")) do
    if e.rec.reason == "lost_control" then n = n + 1 end
  end
  return n
end

local function startDrive(g)
  H.startOwn(g)
  T.ok(H.stepUntil(g, function() return H.vown(g).debugState().mode == "drive" end, 120), H.trail(g))
end

T.test("vown hairpin stop: a 6 m/s late oncoming lane entry keeps the current aim and brakes", function()
  local g = H.newGame({car = {y = 30}})
  startDrive(g)
  local own = H.vown(g)
  local st, VEH = own.debugState(), own.debugVeh()
  local P = g.venv.require("fearless/path")
  local function line(offset)
    local pts = {{x = offset, y = 0, hw = 5.7}, {x = offset, y = 33, hw = 5.7}}
    for i = 1, 12 do
      local a = i * math.pi / 12
      pts[#pts + 1] = {x = offset + 5 * (1 - math.cos(a)), y = 33 + 5 * math.sin(a),
        hw = 5.7 - 4.1 * i / 12}
    end
    pts[#pts + 1] = {x = offset + 10, y = -20, hw = 1.6}
    return P.build(pts, {smoothIter = 0})
  end
  local old, lane = line(0), line(2.2)
  old.srcPts = st.win.srcPts
  lane.line, lane.lineMode = {ok = true}, "lane"
  st.path, st.win, st.hint = old, old, nil
  st.drivenLine, st.lineNow, st.laneMode, st.laneEntry = "full", "full", "lane", true
  st.laneMeet, st.laneL = {id = 25354, class = "oncoming", gap = 6.32, len = 4.58, vO = 0}, {mode = "lane"}
  st.traffic.tracks[25354] = {speed = 0, cosPsi = -1, class = "oncoming"}
  g.car.vx, g.car.vy = 0, 5.9
  FC.publish(g.car)
  local reason
  local ctx = {send = function(kind, _, row) if kind == "lane_hold" then reason = row end end}
  -- Supply the two solved lines from the hairpin fixture at the build boundary.
  local build = P.build
  P.build = function(pts, opts)
    if opts and opts.bounds then return lane end
    return build(pts, opts)
  end
  T.ok(not VEH.laneRebuild(ctx, P.project(old, 0, 30)), "the candidate was declined")
  P.build = build
  T.ok(reason and reason.aim_jump > 1 and reason.ttc < 2, "the jump and closing time are measured")
  T.eq(st.path, old, "no change to the pursuit path")
  T.eq(st.laneMode, "full")
  H.step(g)
  T.ok(g.venv.electrics.values.brake > 0, "the meeting's stop applies on the old line")
end)

T.test("vown hairpin stop: a path rebuild can explain a heading error, but a spin still stops", function()
  local g = H.newGame({car = {y = 30}})
  startDrive(g)
  local own = H.vown(g)
  local st, VEH = own.debugState(), own.debugVeh()
  local P = g.venv.require("fearless/path")
  local old = st.path
  local new = P.build({{x = -10, y = 29, hw = 5.7}, {x = 30, y = 29, hw = 5.7}})
  g.car.vx, g.car.vy = 0, 4.4
  FC.publish(g.car)
  VEH.jumpCheck(old, new, {send = function() end}, "window")
  st.path, st.win, st.hint = new, new, nil
  local q = P.project(new, 0, 29)
  local k = {rx = 0, ry = 29, fx = 0, fy = 1, speed = 4.4, u = 4.4, w = 0, r = 0}
  T.ok(VEH.headingLost(new, q, k.fx, k.fy, k.speed), "new tangent alone would trip the stop")
  T.ok(not VEH.headingFault(k, q), "the previous line explains the error")
  k.r = 1.5
  T.ok(VEH.headingFault(k, q), "high yaw cannot use the rebuild exemption")
  st.path, st.win, st.hint = old, old, nil
  g.car.th, g.car.vy = math.pi / 2 + math.rad(35), 8
  FC.publish(g.car)
  T.ok(H.stepUntil(g, function() return H.geState(g) == "stopping" end, 12), H.trail(g))
  T.eq(losses(g), 1, "rear slip still triggers lost_control")
end)

T.test("vown hairpin stop: a settled lost-control stop replans twice and then parks", function()
  local g = H.newGame({car = {y = 50}})
  startDrive(g)
  for attempt = 1, 3 do
    local car = g.car
    car.th, car.vx, car.vy = math.pi / 2 + math.rad(35), 0, 8
    FC.publish(car)
    T.ok(H.stepUntil(g, function() return H.geState(g) == "stopping" end, 12), H.trail(g))
    local old = H.vown(g).debugState().path
    car.th, car.r = math.pi / 2, 0
    FC.publish(car)
    local nextState = attempt < 3 and "driving" or "parked"
    T.ok(H.stepUntil(g, function() return H.geState(g) == nextState end, 300), H.trail(g))
    local events = H.events(g, "recover")
    T.eq(#events, math.min(attempt, 2))
    if attempt < 3 then
      T.eq(events[attempt].rec.attempt, attempt)
      T.ok(FC.speed(car) < 0.3 and H.vown(g).debugState().path ~= old, "resumed from a standstill on a new path")
      local y = car.y
      T.ok(H.stepUntil(g, function() return car.y > y + 3 end, 240), H.trail(g))
    end
  end
  T.eq(losses(g), 3)
end)
