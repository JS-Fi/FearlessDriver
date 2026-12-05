-- 5k (docs/briefs/v0.4.3-centre.md): the own driver holds the car's body
-- centre on its line, not the ref node. obj:getPosition() is the ref node,
-- which sits off the lateral centre on many cars; fearless_vown measures the
-- offset once per run (M.centreLat, obj:getCenterPosition in the body frame)
-- and drives the centre. The fake car's ref node sits refLat to the left of
-- its body centre (car.x, car.y).
local T = require("testlib")
local FC = require("fake_car")
local H = require("ge_drive")
local LOADER = require("env").newEnv({})
local P = LOADER.require("fearless/path")
local newGame, stepUntil, events, trail, startOwn, geState =
  H.newGame, H.stepUntil, H.events, H.trail, H.startOwn, H.geState

local FPS = 60
local REF_LAT = 0.3

local function vown(game) return rawget(game.venv, "fearless_vown") end

-- The true rear axle's centre (the point vown projects) on the driving path:
-- the signed lateral error's mean and the largest |error| while driving
-- (> 5 m/s, after 30 m, before the route's last 40 m by the car's odometer).
-- noCentre: the car without obj:getCenterPosition (the old behaviour: the
-- ref node on the line).
local function drive(segments, refLat, noCentre, maxS)
  local game = newGame({car = {refLat = refLat}, segments = segments})
  if noCentre then game.venv.obj.getCenterPosition = nil end
  startOwn(game)
  local L = 0
  for _, seg in ipairs(segments) do L = L + (seg.len or seg.r * math.rad(seg.deg)) end
  local m = {sum = 0, n = 0, max = 0, frames = {}}
  local hint, odo, px, py = nil, 0, game.car.x, game.car.y
  stepUntil(game, function(g)
    local car = g.car
    m.frames[#m.frames + 1] = {car.x, car.y, car.th}
    odo, px, py = odo + math.sqrt((car.x - px) ^ 2 + (car.y - py) ^ 2), car.x, car.y
    local st = vown(g).debugState()
    if st and st.path and FC.speed(car) > 5 then
      local back = -car.p.wheelbase * car.p.frontWeight
      local rx, ry = car.x + math.cos(car.th) * back, car.y + math.sin(car.th) * back
      if st.path ~= m.path then m.path, hint = st.path, nil end
      local pr = P.project(st.path, rx, ry, hint)
      hint = pr.i
      if odo > 30 and odo < L - 40 and st.mode == "drive" then
        m.sum, m.n = m.sum + pr.lat, m.n + 1
        m.max = math.max(m.max, math.abs(pr.lat))
      end
    end
    local s = geState(g)
    return s == "parked" or s == "manual"
  end, (maxS or 60) * FPS)
  m.mean = m.n > 0 and m.sum / m.n or 0
  m.game = game
  return m
end

local function report(name, m)
  return string.format("%s: centre lat mean %.3f, max %.3f (%d frames)", name, m.mean, m.max, m.n)
end

for _, case in ipairs({
  {name = "a straight", segments = {{len = 300}}},
  {name = "a gentle curve (R 150 m)", segments = {{len = 60}, {r = 150, deg = 60, right = true}, {len = 120}}},
}) do
  T.test("5k centre: on " .. case.name .. " the body centre holds the line with the ref node 0.3 m beside it",
    function()
      local new = drive(case.segments, REF_LAT)
      local old = drive(case.segments, REF_LAT, true)
      print(report(case.name .. ", centre", new) .. " | " .. report("ref node (old)", old))
      T.ok(new.n > 300, "measured while driving: " .. new.n .. " " .. trail(new.game))
      T.ok(math.abs(new.mean) < 0.05, "the centre's mean lateral error < 5 cm: " .. new.mean)
      T.ok(new.max < 0.12, "the centre's largest lateral error < 12 cm: " .. new.max)
      -- the old code held the ref node: the centre ran REF_LAT to the right
      T.ok(math.abs(old.mean) > REF_LAT - 0.08, "without getCenterPosition the centre is off by ~0.3: " .. old.mean)
      local geo = events(new.game, "geometry")[1]
      T.ok(geo and geo.rec.centre_lat == -REF_LAT, "geometry event: centre_lat -0.3 (the centre right of the ref "
        .. "node): " .. tostring(geo and geo.rec.centre_lat))
      local geo0 = events(old.game, "geometry")[1]
      T.ok(geo0 and geo0.rec.centre_lat == 0, "geometry event: centre_lat 0 without getCenterPosition")
    end)
end

T.test("5k centre: without getCenterPosition a drive is bit for bit the drive with a centred ref node", function()
  local segments = {{len = 60}, {r = 80, deg = 45, right = true}, {len = 80}}
  -- Both drives run interpreted: a LuaJIT trace may round a float apart from
  -- the interpreter (arm64), and when a loop gets compiled depends on the
  -- code's layout in memory, so with the JIT on two equal drives can part in
  -- the last bit (seen after the 5j-A merge, gone with luajit -joff).
  jit.flush()
  jit.off()
  local okA, a = pcall(drive, segments, 0, false, 25)
  local okB, b = pcall(drive, segments, 0, true, 25)
  jit.on()
  if not okA then error(a, 0) end
  if not okB then error(b, 0) end
  T.eq(#a.frames, #b.frames, "as many frames")
  local same = true
  for i, f in ipairs(a.frames) do
    local g = b.frames[i]
    if not g or f[1] ~= g[1] or f[2] ~= g[2] or f[3] ~= g[3] then
      same = false
      print(string.format("first difference at frame %d", i))
      break
    end
  end
  T.ok(same, "identical x, y and heading in every frame")
  T.ok(#a.frames > 600, "a real drive: " .. #a.frames .. " frames")
end)
