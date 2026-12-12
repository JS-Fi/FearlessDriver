-- Profiling as a player feature (task 9.4; docs/v0.3.7-profiling-plan.md 3.8,
-- 3.9, 4, 10; docs/briefs/task-9.3-design.md 7) on the fake car with the real
-- fearless_main, fearless_menu, fearless_profiler and the car's side: the
-- menu's "Profile car" -> the space check -> M1, M2a, M2b, M3 r 20 and 40
-- (a six-speed manual: the M3 start gear) -> the saved profile (the lateral
-- bin at c = 1, events.profile, the profiled stamp), the notices (main's run
-- notices silenced), the log events, the status line; then the next own
-- run gets the stamp and drives at the cap. Also: the refusal notices
-- (running, moving, other cars, traffic), the stopped notice and no stamp
-- when nothing finished.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local H = require("ge_drive")
local R = require("fake_rays")
local FC = require("fake_car")
local GRIP = E.newEnv().require("fearless/grip")
local PN = E.newEnv().require("fearless/pnotice")

local function pf(game) return rawget(game.genv, "fearless_profiler") end
local function profiles(game) return rawget(game.genv, "fearless_profiles") end

local function box(world, x0, y0, z0, x1, y1, z1)
  R.addBox(world, {min = {x = x0, y = y0, z = z0}, max = {x = x1, y = y1, z = z1}})
end

-- The car at the origin facing +y: walls ahead at 200 m (M2a and M2b fit),
-- 100 m left (M3 r 20 and 40 left, not 80) and 30 m right (no circle right).
local function room()
  local w = R.newWorld()
  box(w, -300, 200, 0, 300, 201, 3)
  box(w, -101, -300, 0, -100, 300, 3)
  box(w, 30, -300, 0, 31, 300, 3)
  return w
end

local function newGame(o)
  o = o or {}
  local game = H.newGame({car = o.car or {}, setup = o.setup})
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  H.step(game)
  T.ok(pf(game), "fearless_main loads fearless_profiler")
  return game
end

local function menuSelect(game, title)
  for _, it in ipairs(rawget(game.genv, "fearless_menu").items()) do
    if it.title == title then return it.onSelect(it), it end
  end
  error("no menu item '" .. title .. "'")
end

local function menuTitles(game)
  local out = {}
  for _, it in ipairs(rawget(game.genv, "fearless_menu").items()) do out[#out + 1] = it.title end
  return out
end

local function screenFrom(game, from)
  local out = {}
  for i = from or 1, #game.screen do out[#out + 1] = tostring(game.screen[i]) end
  return table.concat(out, " / ")
end

local function msgsOf(game, kind)
  local out = {}
  for _, m in ipairs(game.msgs) do if m.kind == kind then out[#out + 1] = m end end
  return out
end

-- The session from the menu, once (slow): game, notices from its start.
local session
local function e2e()
  if session then return session end
  local game = newGame({car = {gearbox = FC.MANUAL6, world = room()}})
  local s0 = #game.screen
  local over0 = game.car.overRev
  T.deepEq(menuSelect(game, "Profile car"), {"hide"}, "the page closes")
  T.ok(pf(game).active(), "the session runs; " .. screenFrom(game, s0))
  T.ok(H.screenHas(game, "Fearless Driver: checking space for profiling", s0), "checking notice")
  local titles = menuTitles(game)
  T.eq(titles[2], "Stop profiling", "the item while a session runs")
  local n = H.stepUntil(game, function(g) return not pf(g).active() end, 60 * 400)
  T.ok(n, "the session ends; " .. screenFrom(game, s0))
  session = {game = game, s0 = s0, over0 = over0, state = pf(game).state()}
  return session
end

T.test("profile e2e: menu -> check -> M1, M2a, M2b, M3 20/40 -> done", function()
  local s = e2e()
  local st = s.state
  T.eq(st.phase, "done", "done")
  T.eq(st.reason, "done", "reason")
  local kinds = {}
  for _, r in ipairs(st.results) do kinds[#kinds + 1] = r.move .. (r.void and "(void " .. tostring(r.why) .. ")" or "") end
  T.eq(table.concat(kinds, " "), "m1 m2a m2b m3 m3", "moves finished, none void")
  T.eq(menuTitles(s.game)[2], "Profile car", "the item back after the session")
end)

T.test("profile e2e: the saved profile: lateral bin c = 1, events.profile, profiled stamp", function()
  local s = e2e()
  local p = profiles(s.game).forVehicle(s.game.gveh)
  T.ok(type(p.profiled) == "table", "profiled stamped")
  local surf = p.profiled.surf
  T.ok(type(surf) == "string", "stamp surface " .. tostring(surf))
  T.eq(p.profiled.moves, 5, "stamp moves")
  T.ok(math.abs(p.profiled.at - os.time()) < 60, "stamp time")
  T.ok(p.stats.events.profile > 0, "events.profile " .. tostring(p.stats.events.profile))
  local lat = p.surfaces[surf] and p.surfaces[surf].lat
  local best = 0
  for _, b in ipairs(lat or {}) do if GRIP.hasData(b) then best = math.max(best, b[GRIP.C]) end end
  T.ok(best >= 1 - 1e-9, "a lateral bin of " .. surf .. " at c = 1: " .. best)
end)

T.test("profile e2e: notices: plans, moves, return, done; main's run notices silenced", function()
  local s = e2e()
  local game, s0 = s.game, s.s0
  local all = screenFrom(game, s0)
  T.ok(H.screenHas(game, "profiling - steering, straight", s0), "plans notice: " .. all)
  T.ok(H.screenHas(game, "circles 20/40 m", s0), "circles in the plans notice: " .. all)
  T.ok(H.screenHas(game, "profiling M1 steering", s0), "M1 notice")
  T.ok(H.screenHas(game, "profiling M2 braking", s0), "M2 notice")
  T.ok(H.screenHas(game, "profiling M3 circle 40 m", s0), "M3 notice")
  T.ok(H.screenHas(game, "returning to the start", s0), "return notice")
  local p = profiles(game).forVehicle(game.gveh)
  local lim = PN.latLimit(p, p.profiled.surf, p.profiled.mu)
  T.ok(lim, "a lateral limit")
  T.ok(H.screenHas(game, string.format("profiling done - %s, lateral limit %.2f g (confidence 100%%)",
    p.profiled.surf, lim.g), s0), "done notice: " .. tostring(game.screen[#game.screen]))
  for _, bad in ipairs({"AI driving", "AI off", "own AI driving", "parked", "arrived", "control returned",
    "stopping"}) do
    T.ok(not all:find(bad, 1, true), "no main run notice '" .. bad .. "': " .. all)
  end
end)

T.test("profile e2e: log events with their key fields", function()
  local s = e2e()
  local game = s.game
  local check = H.events(game, "profile_check")[1]
  T.ok(check and check.rec.ok == true and check.rec.rays and check.rec.plans, "profile_check")
  local starts, ends = H.events(game, "maneuver_start"), H.events(game, "maneuver_end")
  T.eq(#starts, 5, "maneuver_start per move")
  T.eq(#ends, 5, "maneuver_end per move")
  T.eq(starts[1].rec.move, "m1", "first move")
  T.ok(starts[4].rec.r == 20 and starts[5].rec.r == 40, "M3 radii")
  T.ok(ends[2].rec.brakeA, "M2a brakeA")
  T.eq(ends[1].rec.why, "done", "M1 why")
  T.eq(ends[1].rec.void, false, "M1 not void")
  local sc = H.events(game, "steer_check")
  local geSc
  for _, e in ipairs(sc) do if e.rec.g0_prior ~= nil then geSc = e end end
  T.ok(geSc and geSc.rec.g0 and geSc.rec.ok ~= nil, "steer_check after M1")
  T.eq(#H.events(game, "return_request"), 5, "return_request per move")
  T.eq(#H.events(game, "return_done"), 5, "return_done per move")
  local pe = H.events(game, "profile_end")[1]
  T.ok(pe and pe.rec.reason == "done" and pe.rec.moves == 5 and pe.rec.stamped == true, "profile_end")
end)

T.test("profile e2e: M3 start gear: r 20 in 1st, r 40 in a gear >= 2, no shift or over-rev in the ramp", function()
  local s = e2e()
  local game = s.game
  local gs = msgsOf(game, "gear_start")
  T.eq(#gs, 2, "a start gear per M3")
  T.eq(gs[1].gear, 1, "r 20: 1st (" .. tostring(gs[1].v) .. " m/s)")
  T.ok(gs[2].gear >= 2, "r 40: gear " .. tostring(gs[2].gear) .. " (" .. tostring(gs[2].v) .. " m/s)")
  local starts = H.events(game, "maneuver_start")
  T.eq(starts[5].rec.gear, gs[2].gear, "maneuver_start.gear")
  for _, m in ipairs(msgsOf(game, "shift")) do
    if m.run_id == gs[2].run_id then T.eq(m.reason, "launch", "r 40: only the launch shift") end
  end
  T.eq(game.car.overRev, s.over0, "no over-rev")
end)

T.test("profile e2e: status line; the next own run keeps the stamp and drives at the cap", function()
  local s = e2e()
  local game = s.game
  local s1 = #game.screen
  local _, it = menuSelect(game, "Profile: 0 runs, 0.0 km")
  T.ok(it, "status item")
  local p = profiles(game).forVehicle(game.gveh)
  local day = os.date("%Y-%m-%d", p.profiled.at)
  T.ok(H.screenHas(game, "/ profile " .. p.stats.events.profile .. ";", s1), "profile events: " .. screenFrom(game, s1))
  T.ok(H.screenHas(game, "; last profiling " .. day .. " on " .. p.profiled.surf .. " (lateral limit", s1),
    "last profiling: " .. screenFrom(game, s1))
  local st = profiles(game).status(game.gveh)
  T.eq(st.profile, p.stats.events.profile, "status profile count")
  T.ok(st.lim and st.lim.c >= 1 - 1e-9, "status lim")
  H.startOwn(game)
  local vp = H.vown(game).debugState().profile
  T.ok(vp and type(vp.profiled) == "table" and vp.profiled.at == p.profiled.at, "the car got the stamp")
  local cap = 1.0 -- the limit share is always full since q103 (no menu cap)
  local fMax = 0
  for v = 2, 30, 0.02 do fMax = math.max(fMax, GRIP.limit(vp, p.profiled.surf, "lat", v, cap).f) end
  T.ok(math.abs(fMax - cap) < 1e-3, "f at the cap: " .. fMax .. " vs " .. cap)
  for _ = 1, 120 do H.step(game) end
  H.main(game).toggle()
  H.stepUntil(game, function(g) return H.geState(g) == "manual" end, 600)
  local after = profiles(game).forVehicle(game.gveh)
  T.ok(type(after.profiled) == "table" and after.profiled.at == p.profiled.at, "the stamp survives the run")
end)

-- Refusals and stops ---------------------------------------------------------------------

T.test("profile notices: running, moving, other cars, traffic", function()
  local game = newGame()
  H.startOwn(game)
  local s0 = #game.screen
  menuSelect(game, "Profile car")
  T.ok(H.screenHas(game, "Fearless Driver: stop the AI first - profiling needs the car standing still", s0),
    "running: " .. screenFrom(game, s0))
  T.ok(H.events(game, "profile_refused")[1], "profile_refused logged")

  game = newGame()
  FC.place(game.car, 0, 0, math.pi / 2, 1)
  s0 = #game.screen
  menuSelect(game, "Profile car")
  T.ok(H.screenHas(game, "Fearless Driver: stop the car first", s0), "moving: " .. screenFrom(game, s0))

  game = newGame()
  W.addVehicle(game, 4242, {250, 0, 0})
  s0 = #game.screen
  menuSelect(game, "Profile car")
  T.ok(H.screenHas(game, "Fearless Driver: other cars within 300 m - profiling not started", s0),
    "cars: " .. screenFrom(game, s0))

  game = newGame({setup = function(g)
    rawset(g.genv, "gameplay_traffic", {getState = function() return "on" end, getTrafficAmount = function() return 3 end})
  end})
  s0 = #game.screen
  menuSelect(game, "Profile car")
  T.ok(H.screenHas(game, "Fearless Driver: traffic is on - profiling not started", s0), "traffic: " .. screenFrom(game, s0))
  T.ok(not pf(game).active(), "not started")
end)

T.test("profile notices: Stop profiling before any move finished -> stopped notice, no stamp", function()
  local game = newGame({car = {world = room()}})
  menuSelect(game, "Profile car")
  T.ok(H.stepUntil(game, function(g) return pf(g).state().phase == "running" end, 60 * 20), "M1 runs")
  for _ = 1, 30 do H.step(game) end
  local s0 = #game.screen
  menuSelect(game, "Stop profiling")
  T.ok(not pf(game).active(), "stopped")
  T.ok(H.screenHas(game, "profiling stopped (stopped from the menu) - results so far saved", s0),
    "stopped notice: " .. screenFrom(game, s0))
  H.stepUntil(game, function(g) return H.geState(g) == "manual" end, 600)
  local p = profiles(game).forVehicle(game.gveh)
  T.eq(p.profiled, nil, "no stamp")
  local pe = H.events(game, "profile_end")[1]
  T.ok(pe and pe.rec.reason == "button" and pe.rec.stamped ~= true, "profile_end without a stamp")
end)
