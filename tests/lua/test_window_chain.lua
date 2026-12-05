-- The 2.6 km window chain on the car's side (docs/v0.3.4-topspeed-plan.md 3.5,
-- 3.6, 5, 8.2): the cost of building a window (fearless/path + the speed
-- profile) and the continuity anchor at 111 m/s with consecutive and late
-- windows. GE is emulated: a window cut with fearless/window from the car's
-- place on the route every 0.5 s, sent as GE's flat point array.
local T = require("testlib")
local CL = require("chain_lib") -- first: it sets the mod's package.path
local S = require("sim")
local FC = require("fake_car")
local P = require("fearless/path")
local SP = require("fearless/speed")
local C = require("fearless/control")
local WIN, route, cutAt = CL.WIN, CL.route, CL.cutAt

local abs, max, min, sin, sqrt = math.abs, math.max, math.min, math.sin, math.sqrt

local CORRIDOR = 0.75 -- vown PATH_CORRIDOR
local CORRIDOR_Z = 0.35 -- vown PATH_CORRIDOR_Z
local HW = CL.HW

-- 3.5: path.build + the speed profile for a 2.6 km window --------------------------------

T.test("window chain: building a thinned 2.6 km window and its profile takes <= 5 ms (median)", function()
  -- 1.5 m route points (the densest GE keeps), curves R 150-600 m and hills
  local nodes = route({{len = 400}, {r = 300, deg = 60, right = true}, {len = 300}, {r = 150, deg = 90},
    {len = 500}, {r = 600, deg = 45, right = true}, {len = 1200}}, 1.5, 0.3,
    function(s) return 15 * sin(s / 300) + 4 * sin(s / 70) end)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local prevW = cutAt(nodes, raw, 0, 0, 111)
  local w = cutAt(nodes, raw, 0, 55.5, 111) -- the next window, 0.5 s on
  T.ok(prevW and w, "windows")
  T.ok(#w.pts <= WIN.MAX_POINTS and w.length >= WIN.MAX_LEN,
    string.format("thinned: %d points, %.0f m", #w.pts, w.length))
  local prev = P.build(prevW.pts, {hw = 3, corridor = CORRIDOR, corridorZ = CORRIDOR_Z})
  local a = 0.7 * 0.6 * 0.95 * 9.81
  local times, path, prof = {}, nil, nil
  for i = 1, 25 do
    local t0 = os.clock()
    -- what vown does for a new window: the raw window for the anchor, the
    -- corridor build anchored on the previous one, the profile
    local rawW = P.build(w.pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
    local sCar = P.project(rawW, 0, 55.5).s
    path = P.build(w.pts, {hw = 3, corridor = CORRIDOR, corridorZ = CORRIDOR_Z,
      anchor = {path = prev, untilS = sCar + max(30, C.lookahead(111) + 111 * 0.6)}})
    prof = SP.profile(path, {aLat = SP.const(a), aBrake = SP.const(a), aAccel = SP.const(a),
      stopS = path.length, v0 = 111, sStart = sCar, vMax = 150})
    times[i] = (os.clock() - t0) * 1000
  end
  table.sort(times)
  local median = times[13]
  print(string.format("window chain: build + profile of a %.0f m window (%d points -> %d samples): median %.2f ms,"
    .. " min %.2f, max %.2f", w.length, #w.pts, path.n, median, times[1], times[#times]))
  T.ok(prof and #prof.v == path.n, "a profile")
  T.ok(median <= 5, "median <= 5 ms: " .. median)
end)

-- 3.6: the anchor at 111 m/s with consecutive and late windows ----------------------------

local newGame, vown, trail = CL.newGame, CL.vown, CL.trail

-- The pursuit target on `path` for the car at (x, y), speed v.
local function target(path, x, y, v)
  return C.pursuitPoint(path, P.project(path, x, y).s, v)
end

-- Drives the fast car at 111 m/s for `secs` s on a 6 km straight whose
-- nodes (every 14 m) jitter sideways by up to `jitter` m, so every window is
-- smoothed a little differently. GE cuts a window every 0.5 s; `late(n)`
-- returns a delay (s) for the n-th window: it is cut on time but delivered
-- late, and nothing else arrives meanwhile. Returns the measurements.
-- (Curves at 111 m/s: test_highspeed_steer.)
local function chain(secs, jitter, late)
  local nodes, line = route({{len = 6000}}, 14, jitter)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local clean = P.build(line, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local game = newGame({powerAccel = FC.FAST.powerAccel, drag = FC.FAST.drag, speed = 111})
  CL.start(game, nodes, raw, 111)
  local m = {maxLat = 0, maxLine = 0, maxJump = 0, maxJump30 = 0, landed = 0, late = 0, vMin = math.huge}
  local feed = CL.feeder(game, nodes, raw, FC.speed, late)
  local lastSeq = 1
  while game.t < secs do
    feed.tick()
    local st = vown(game).debugState()
    local before = st and st.win
    S.step(game)
    st = vown(game).debugState()
    T.ok(st, "the run goes on: " .. trail(game))
    if not st then break end
    local car, v = game.car, FC.speed(game.car)
    if st.seq ~= lastSeq and before and st.win ~= before then
      lastSeq, m.landed = st.seq, m.landed + 1
      local a, b = target(before, car.x, car.y, v), target(st.win, car.x, car.y, v)
      m.maxJump = max(m.maxJump, sqrt((a.x - b.x) ^ 2 + (a.y - b.y) ^ 2))
      -- the same window with the old fixed 30 m anchor, for comparison
      local pts = feed.sent[st.seq]
      local rawW = P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
      local alt = P.build(pts, {hw = 3, corridor = CORRIDOR,
        anchor = {path = before, untilS = P.project(rawW, car.x, car.y).s + 30}})
      local c = target(alt, car.x, car.y, v)
      m.maxJump30 = max(m.maxJump30, sqrt((a.x - c.x) ^ 2 + (a.y - c.y) ^ 2))
    end
    local plan = vown(game).plan()
    if plan and plan.mode == "drive" and plan.lat_err then m.maxLat = max(m.maxLat, abs(plan.lat_err)) end
    m.maxLine = max(m.maxLine, abs(P.project(clean, car.x, car.y).lat))
    m.vMin = min(m.vMin, v)
  end
  m.late = feed.late
  m.state = rawget(game.venv, "fearless_vdrive").onSerialize("save").run
  m.state = m.state and m.state.state or "manual"
  m.trail = trail(game)
  return m
end

T.test("window chain: consecutive and late windows at 111 m/s keep the car on the line", function()
  local cases = {
    {name = "every 0.5 s"},
    {name = "every 8th window 1 s late", late = function(n) return n % 8 == 0 and 1 or 0 end},
    {name = "every 8th window 1.5 s late", late = function(n) return n % 8 == 4 and 1.5 or 0 end},
  }
  for _, case in ipairs(cases) do
    local m = chain(25, 0.1, case.late)
    print(string.format("window chain at 111 m/s (%s): %d windows landed (%d late), max lateral error %.3f m"
      .. " (plan), %.3f m off the clean line, max target jump %.4f m (%.3f m with a fixed 30 m anchor),"
      .. " min speed %.1f m/s", case.name, m.landed,
      m.late, m.maxLat, m.maxLine, m.maxJump, m.maxJump30, m.vMin))
    T.eq(m.state, "driving", case.name .. ": still driving: " .. m.trail)
    T.ok(m.landed >= 30, case.name .. ": windows landed " .. m.landed)
    T.ok(not case.late or m.late >= 5, case.name .. ": late windows " .. m.late)
    -- 0.5 m (task 4's bound, was 0.3): the 90 m look-ahead at top speed
    -- (fearless/control lookahead) follows the windows' tenth-of-a-metre
    -- shifts of the noisy route less tightly than 40 m did (0.33 vs 0.23 m
    -- to the plan's line) while staying as near the clean line (0.34 vs 0.36 m).
    T.ok(m.maxLat < 0.5, case.name .. ": lateral error " .. m.maxLat)
    T.ok(m.maxLine < 0.5, case.name .. ": near the route line " .. m.maxLine)
    T.ok(m.maxJump < 0.002, case.name .. ": the pursuit target does not jump when a window lands " .. m.maxJump)
    T.ok(m.vMin > 105, case.name .. ": at top speed " .. m.vMin)
  end
end)

return T
