-- q162: above 100 % the level's permanent bend grip share (> 1) scales the bend speed's lateral limit only.
local T = require("testlib")
local H = require("ge_drive")

local TRACK = {{len = 150}, {r = 40, deg = 70}, {len = 150}}

-- A bend drive at `level` with no overshoot draw (the draw is forced above p); returns the lowest planned curve speed and
-- the last aLat / aLatEllipse the plan was built with.
local function drive(level)
  local game = H.newGame({segments = TRACK})
  H.main(game).setLevel(level, true)
  H.startOwn(game)
  local SP = game.venv.require("fearless/speed")
  local st = H.vown(game).debugState()
  if st.explore then st.explore.rng = function() return 0.999 end end
  local orig, lat, latE = SP.profile, nil, nil
  SP.profile = function(path, o, ...)
    lat, latE = o.aLat, o.aLatEllipse
    return orig(path, o, ...)
  end
  local vMin = math.huge
  local n = H.stepUntil(game, function(g)
    local plan = H.vown(g).plan()
    if plan and plan.lim == "curve" and plan.v then vMin = math.min(vMin, plan.v) end
    return H.geState(g) == "parked"
  end, 2400)
  SP.profile = orig
  T.ok(n, H.trail(game))
  T.eq(st.bendOver, nil, "no overshoot draw")
  return vMin, lat, latE
end

T.test("q162: level 150's curve speed is sqrt(1.15) x level 100's; the ellipse's limit is the unscaled one", function()
  local v100, _, latE100 = drive(100)
  local v150, lat150, latE150 = drive(150)
  T.ok(v100 < 40, "the bend binds")
  T.near(v150 / v100, math.sqrt(1.15), 0.02, "curve speed ratio " .. v150 / v100)
  T.eq(latE100, nil, "100 %: no ellipse override (today's plan)")
  T.ok(latE150, "150 %: the ellipse reads the unscaled limit")
  for _, v in ipairs({5, 15, 30}) do
    T.near(lat150(v) / latE150(v), 1.15, 1e-9, "the bend limit is 1.15 x the real one at " .. v)
  end
end)

T.test("q162: hiGrip is 1 at and below 100, in a pass profile, a profiling move, a live pass and an evasion", function()
  local game = H.newGame({})
  H.startOwn(game)
  local own = H.vown(game)
  local st, veh = own.debugState(), own.debugVeh()
  st.pass, st.man, st.ev = nil, nil, nil
  for L, want in pairs({[30] = 1, [70] = 1, [100] = 1, [110] = 1.03, [130] = 1.09, [150] = 1.15}) do
    st.level = L
    T.eq(veh.hiGrip({}), want, L .. " %")
  end
  st.level = 150
  T.eq(veh.hiGrip({race = true}), 1, "a pass profile")
  st.man = {}
  T.eq(veh.hiGrip({}), 1, "a profiling move")
  st.man = nil
  st.pass = {done = false}
  T.eq(veh.hiGrip({}), 1, "a live pass")
  st.pass = nil
  st.ev = {rec = {}}
  T.eq(veh.hiGrip({}), 1, "an evasion")
  st.ev = nil
  st.level = 120
  T.eq(veh.calmLv({}), nil, "the calm side stays off above 100 %")
  st.level = 100
  T.eq(veh.calmLv({}), nil, "and at 100 %")
end)
