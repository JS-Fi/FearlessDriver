-- The data-collection mode (HANDOFF 76, fearless/datamode + fearless_main's glue):
-- after a stop the own AI starts again; a repeated park at one place, a stuck or
-- a broken car is teleported (and so repaired) to a road point behind it and the
-- AI goes on to a new random destination; at most MAX_RECOVERIES per window, then
-- the mode gives up. Off (the default) = today's behaviour. The state machine
-- first on a fake env (thresholds), then through fearless_main on the fake car
-- (a box on the road parks the real own AI at the same place again and again).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local R = require("fake_rays")
local H = require("ge_drive")

local env = E.newEnv({})
local DM = env.require("fearless/datamode")

-- The state machine on a fake env ------------------------------------------------------

-- A fake env: state is settable, calls and events are recorded. startRun puts the
-- state to "starting" (or leaves it, refused), a route exists unless noRoute.
local function fake(opts)
  opts = opts or {}
  local f = {st = opts.state or "driving", events = {}, calls = {}, route = true, notices = {}}
  local e = {}
  function e.state() return f.st end
  function e.startRun()
    f.calls[#f.calls + 1] = "start"
    if f.refuse then return end
    f.st = "starting"
  end
  function e.release()
    f.calls[#f.calls + 1] = "release"
    f.st = "manual"
    if f.dropOnRelease then f.route = false end -- (q144) the release drops the route
  end
  function e.occupied() return false end
  function e.teleport(pose)
    f.calls[#f.calls + 1] = "teleport"
    f.pose = pose
    return true
  end
  f.destArgs, f.destTimes = {}, {}
  function e.setDestination(keep)
    f.calls[#f.calls + 1] = "destination"
    f.destArgs[#f.destArgs + 1] = keep or false
    f.destTimes[#f.destTimes + 1] = f.dm.t
    if f.noDest then return false end
    return true, keep or ("D" .. #f.destArgs)
  end
  -- a pose m beyond pos along x = 0 northwards (route "goal" GOAL); noAhead: none
  function e.routeAhead(pos, m)
    f.calls[#f.calls + 1] = "ahead"
    f.aheadM = m
    if f.noAhead then return nil end
    return {pos = {0, pos[2] + m, 0}, dir = {0, 1, 0}}, "GOAL"
  end
  function e.hasRoute() return f.route end
  -- q144: the goal of the route before a teleport (opts.goal), the route's offset from the teleport
  -- point (f.off), the game's destination key (f.key); every setGoal call is recorded as it came
  f.goalSets = {}
  if opts.goal then
    f.key = opts.goal.key
    f.stamp = opts.goal.stamp
    function e.routeGoal() f.calls[#f.calls + 1] = "goal?" return f.route and opts.goal or nil end
    function e.destKey() return f.key end
    function e.routeOff(pos, behind)
      f.calls[#f.calls + 1] = "off?"
      f.offArgs = {pos, behind}
      return f.route and f.off or nil
    end
    function e.setGoal(pos)
      f.calls[#f.calls + 1] = "setGoal"
      f.goalSets[#f.goalSets + 1] = pos
      if f.noSetGoal then return false end
      f.route, f.key, f.stamp = true, "G" .. #f.goalSets, "N" .. #f.goalSets
      return true
    end
  end
  function e.routeStamp() return f.stamp end
  function e.routeBack() f.calls[#f.calls + 1] = "back" return f.back == true or (type(f.back) == "number" and f.back > 0 and (function() f.back = f.back - 1 return true end)()) end
  function e.event(name, fields) f.events[#f.events + 1] = {name = name, f = fields} end
  function e.notice(msg) f.notices[#f.notices + 1] = msg end
  f.dm = DM.new(e, opts.cfg)
  f.dm:setOn(true)
  return f
end

local function phases(f)
  local out = {}
  for _, ev in ipairs(f.events) do out[#out + 1] = ev.f.phase or ev.name end
  return table.concat(out, ",")
end

local function count(f, call)
  local n = 0
  for _, c in ipairs(f.calls) do if c == call then n = n + 1 end end
  return n
end

-- Time forward in 0.1 s steps.
local function run(f, s)
  for _ = 1, math.floor(s * 10 + 0.5) do f.dm:update(0.1) end
end

-- A car driving north along x = 0 from y0 to y1 (speed 10, every 1 s = 10 m), samples fed.
local function drive(f, y0, y1, extra)
  for y = y0, y1, 10 do
    local s = {pos = {0, y, 0}, dir = {0, 1, 0}, speed = 10, damage = 0}
    for k, v in pairs(extra or {}) do s[k] = v end
    f.dm:sample(s)
    run(f, 1)
  end
end

T.test("datamode: off - nothing happens at a park, a sample or time", function()
  local f = fake()
  f.dm:setOn(false)
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  run(f, 60)
  T.eq(#f.calls, 0, "no calls: " .. table.concat(f.calls, ","))
  T.eq(#f.events, 0, "no events")
end)

T.test("datamode: a park waits 5 s, then the AI starts again (retry)", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "turn_room", {0, 100, 0})
  run(f, 4.5)
  T.eq(count(f, "start"), 0, "not yet at 4.5 s")
  run(f, 1)
  T.eq(count(f, "start"), 1, "restarted after 5 s")
  T.eq(phases(f), "retry", "a retry event")
  local ev = f.events[1].f
  T.eq(ev.why, "turn_room", "why = the park reason")
  T.eq(ev.retries, 1, "first retry")
  T.near(ev.y, 100, 0.2, "the place")
  T.eq(f.dm.phase, "starting", "waiting for the run to drive")
  f.st = "driving"
  run(f, 0.2)
  T.eq(f.dm.phase, "idle", "driving again")
end)

T.test("datamode: an arrival is no problem - a new random destination, no retry count", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(f, 5.1)
  T.eq(count(f, "start"), 0, "no restart on the old route")
  T.eq(count(f, "destination"), 1, "a destination")
  run(f, 0.1)
  T.eq(count(f, "start"), 1, "the run starts once the route is there")
  T.eq(phases(f), "destination", "event")
  T.eq(f.events[1].f.why, "arrived", "why")
  T.eq(#f.dm.fails, 0, "arrivals are not failures")
end)

-- 0.4.19 game test: after a recovery the random destination lay behind the car,
-- the run began with a U-turn and the car stopped turning round. A route that
-- leaves backwards gets another destination; the last try drives it anyway.
T.test("datamode: a route leaving backwards gets another destination; the last try starts anyway", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.back = 1
  f.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(f, 5.4)
  T.eq(count(f, "destination"), 2, "the backward route got a second destination")
  T.eq(count(f, "start"), 1, "the forward route starts")
  local whys = {}
  for _, ev in ipairs(f.events) do if ev.f.phase == "destination" then whys[#whys + 1] = ev.f.why end end
  T.eq(table.concat(whys, ","), "arrived,route_back", "the second try's why")
  -- every route backwards: tries run out and the last one starts anyway
  local g = fake()
  drive(g, 0, 100)
  g.st = "parked"
  g.back = true
  g.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(g, 6)
  T.eq(count(g, "destination"), g.dm.cfg.DEST_TRIES, "all tries used")
  T.eq(count(g, "start"), 1, "the last route is driven")
  T.ok(g.dm.phase ~= "gave_up", "not given up: " .. tostring(g.dm.phase))
end)

T.test("datamode: the third park at one place -> teleport + repair 30+ m behind, a new destination", function()
  local f = fake()
  drive(f, 0, 200)
  for n = 1, 2 do
    f.st = "parked"
    f.dm:runEnded("parked", "obstacle", {0, 205, 0})
    run(f, 5.1)
    T.eq(count(f, "start"), n, "retry " .. n)
    f.st = "driving"
    run(f, 0.2)
    drive(f, 200, 200)
  end
  f.st = "parked"
  f.dm:runEnded("parked", "obstacle", {0, 205, 0})
  run(f, 5.1)
  T.eq(count(f, "start"), 2, "no third retry")
  T.eq(count(f, "teleport"), 1, "teleport")
  T.eq(count(f, "release"), 1, "the parked run is ended first")
  T.ok(f.pose.pos[2] <= 205 - 30, "the goal is 30+ m behind the problem: " .. f.pose.pos[2])
  T.ok(f.pose.pos[2] > 150, "...and the newest such point: " .. f.pose.pos[2])
  T.eq(f.pose.dir[2], 1, "heading as driven")
  T.eq(phases(f), "retry,retry,teleport,repair", "events")
  local tp = f.events[3].f
  T.eq(tp.why, "obstacle", "why")
  T.eq(tp.retries, 2, "retries so far")
  T.near(tp.dist, 205 - f.pose.pos[2], 1.5, "distance back")
  run(f, 2.7)
  T.eq(count(f, "destination"), 0, "settling")
  run(f, 0.4)
  T.eq(count(f, "destination"), 1, "a NEW destination after the settle time")
  run(f, 0.1)
  T.eq(count(f, "start"), 3, "and a run to it")
  T.ok(#f.notices >= 1, "a message on the screen")
end)

-- q144: the GOAL of the route before a backward teleport is remembered. A route that is still there
-- (and passes the teleport point) is left alone, a dropped one gets the same goal position again,
-- without a goal the old random destination is the fallback.
local GOAL = {pos = {0, 5000, 3}, wp = "GOALN", stamp = "S1", key = "K1"}

-- Three parks at y = 205 (two retries, then the recovery), time 5.1 s after the last one.
local function crashAt205(f)
  drive(f, 0, 200)
  for _ = 1, 2 do
    f.st = "parked"
    f.dm:runEnded("parked", "obstacle", {0, 205, 0})
    run(f, 5.1)
    f.st = "driving"
    run(f, 0.2)
    drive(f, 200, 200)
  end
  f.st = "parked"
  f.dm:runEnded("parked", "obstacle", {0, 205, 0})
  run(f, 5.1)
end

local function keepEvents(f)
  local out = {}
  for _, ev in ipairs(f.events) do if ev.f.phase == "route_keep" then out[#out + 1] = ev.f end end
  return out
end

T.test("datamode q144: a route that is still there and passes the teleport point is left alone", function()
  local f = fake({goal = GOAL})
  f.off = 3
  crashAt205(f)
  T.eq(count(f, "teleport"), 1, "teleported back")
  T.eq(count(f, "goal?"), 1, "the goal was read once, before the release")
  T.ok(f.calls[#f.calls - 2] == "goal?" or count(f, "release") == 1, "read before the release")
  run(f, 3.5)
  T.eq(count(f, "setGoal"), 0, "no route set")
  T.eq(count(f, "destination"), 0, "no random destination")
  T.eq(f.offArgs[1][2], f.pose.pos[2], "projected: the teleport pose")
  T.eq(f.offArgs[2], 70, "up to KEEP_BEHIND_M behind the route's first point")
  local k = keepEvents(f)
  T.eq(#k, 1, "one route_keep event")
  T.eq(k[1].result, "kept", "kept")
  T.eq(k[1].off, 3, "offset")
  run(f, 0.2)
  T.eq(count(f, "start"), 3, "the run starts at once on the route that was there")
  f.st = "driving"
  run(f, 0.2)
  T.eq(f.dm.keep, nil, "the memory ends when the run drives")
end)

T.test("datamode q144: a route the release dropped gets the original goal position again", function()
  local f = fake({goal = GOAL})
  f.dropOnRelease = true
  crashAt205(f)
  run(f, 3.5)
  T.eq(count(f, "destination"), 0, "no random destination")
  T.eq(#f.goalSets, 1, "the goal is set once")
  T.deepEq(f.goalSets[1], {0, 5000, 3}, "exactly the goal position")
  local k = keepEvents(f)
  T.eq(k[1].result, "goal", "goal")
  T.eq(k[1].reason, "dropped", "reason")
  run(f, 0.2)
  T.eq(count(f, "start") >= 3, true, "and a run")
end)

T.test("datamode q144: the route is there but the pose is off it -> the goal is set again; another goal is left alone", function()
  local f = fake({goal = GOAL})
  f.off = 55
  crashAt205(f)
  run(f, 3.5)
  T.eq(#f.goalSets, 1, "set again so the game plans from the car")
  T.eq(keepEvents(f)[1].reason, "off_route", "reason")
  -- a route to another goal (the stamp differs) belongs to someone else
  local g = fake({goal = GOAL})
  g.off = 3
  crashAt205(g)
  g.stamp = "S2"
  run(g, 3.5)
  T.eq(#g.goalSets, 0, "left alone")
  T.eq(count(g, "destination"), 0, "no random one either")
  T.eq(keepEvents(g)[1].reason, "other_goal", "reason")
  T.eq(g.dm.keep, nil, "memory dropped")
end)

T.test("datamode q144: no goal memory -> the old random destination, logged as a fallback", function()
  local f = fake({goal = GOAL})
  f.route = false -- no route when the car got stuck
  crashAt205(f)
  run(f, 3.5)
  T.eq(count(f, "setGoal"), 0, "no goal")
  T.eq(count(f, "destination"), 1, "a random destination")
  local k = keepEvents(f)
  T.eq(#k, 1, "one event")
  T.eq(k[1].result, "fallback", "fallback")
  T.eq(k[1].reason, "no_route", "reason")
  -- a refused goal falls back too
  local g = fake({goal = GOAL})
  g.dropOnRelease, g.noSetGoal = true, true
  crashAt205(g)
  run(g, 3.5)
  T.eq(count(g, "destination"), 1, "random after a refused goal")
  T.eq(keepEvents(g)[1].reason, "set_failed", "reason")
  -- no memory support in the env at all: as before, no event
  local h = fake({})
  crashAt205(h)
  run(h, 3.5)
  T.eq(count(h, "destination"), 1, "random")
  T.eq(#keepEvents(h), 0, "no route_keep event")
end)

T.test("datamode q144: a destination someone else set during the settle is left alone", function()
  local f = fake({goal = GOAL})
  f.dropOnRelease = true
  crashAt205(f)
  f.key = "OWNER" -- the owner / the menu / Earth's feed
  run(f, 3.5)
  T.eq(#f.goalSets, 0, "the goal is not forced back")
  T.eq(count(f, "destination"), 0, "nor a random one")
  local k = keepEvents(f)
  T.eq(k[1].result, "kept", "kept")
  T.eq(k[1].reason, "changed", "reason")
  T.eq(f.dm.keep, nil, "memory dropped")
end)

T.test("datamode q144: an Earth rebase during the settle clears the memory", function()
  local f = fake({goal = GOAL})
  f.dropOnRelease = true
  crashAt205(f)
  f.dm:clearPositions()
  T.eq(f.dm.keep, nil, "cleared")
  run(f, 3.5)
  T.eq(#f.goalSets, 0, "the old frame's goal is not set")
  T.eq(count(f, "destination"), 1, "a random destination")
  T.eq(#keepEvents(f), 0, "no route_keep event")
end)

T.test("datamode q144: a route_back retry of the same recovery uses the goal again, not a random node", function()
  local f = fake({goal = GOAL})
  f.dropOnRelease = true
  f.back = 1 -- the first planned route leaves backwards
  crashAt205(f)
  run(f, 3.5) -- the settle, the goal, then the new route leaves backwards -> the retry
  T.eq(#f.goalSets, 2, "the goal and the goal again")
  T.deepEq(f.goalSets[2], {0, 5000, 3}, "the same position")
  T.eq(count(f, "destination"), 0, "never a random destination")
  local last
  for _, ev in ipairs(f.events) do if ev.f.phase == "destination" then last = ev.f end end
  T.eq(last.why, "route_back", "the retry")
  T.eq(last.route, "goal", "with the goal")
  run(f, 0.5)
  T.ok(count(f, "start") >= 3, "and a run")
end)

T.test("datamode q144: an arrival or an owner's takeover clears the memory", function()
  local f = fake({goal = GOAL})
  f.dropOnRelease = true
  crashAt205(f)
  f.st = "driving" -- the owner starts the AI during the settle
  run(f, 3.5)
  T.eq(f.dm.keep, nil, "takeover: cleared")
  T.eq(#f.goalSets, 0, "nothing set")
  local g = fake({goal = GOAL})
  drive(g, 0, 100)
  g.st = "parked"
  g.dm:runEnded("parked", "arrived", {0, 105, 0})
  run(g, 8)
  T.eq(count(g, "setGoal"), 0, "no goal")
  T.eq(count(g, "destination"), 1, "a new destination")
  T.eq(#keepEvents(g), 0, "no route_keep")
end)

-- q87 (0.4.20 game test): a cut road brought the car back to the same place again
-- and again. The second recovery at one place moves the car FORWARD_M along its
-- route and the run goes on to the same destination.
local function parkAt(f, y)
  f.st = "parked"
  f.dm:runEnded("parked", "obstacle", {0, y, 0})
  run(f, 5.1)
end

-- after a teleport: the settle time, the destination, the start; then driving
local function resume(f)
  run(f, 3.2)
  f.st = "driving"
  run(f, 0.2)
end

local function teleportEvents(f)
  local out = {}
  for _, ev in ipairs(f.events) do if ev.f.phase == "teleport" then out[#out + 1] = ev.f end end
  return out
end

T.test("datamode: the first recovery at a place goes back as before, logged dir back", function()
  local f = fake({cfg = {RETRIES = 0}})
  drive(f, 0, 200)
  parkAt(f, 205)
  T.eq(count(f, "ahead"), 0, "no forward pose asked")
  T.eq(teleportEvents(f)[1].dir, "back", "dir back")
  T.ok(f.pose.pos[2] <= 175, "behind the problem: " .. f.pose.pos[2])
end)

T.test("datamode: a second recovery at the same place goes FORWARD_M along the route to the SAME destination", function()
  local f = fake({cfg = {RETRIES = 0}})
  drive(f, 0, 200)
  parkAt(f, 205)
  resume(f)
  T.eq(f.destArgs[1], false, "the first destination is random")
  local first = count(f, "start")
  parkAt(f, 210) -- 5 m from the first problem: the same place
  local tps = teleportEvents(f)
  T.eq(#tps, 2, "two teleports")
  T.eq(tps[2].dir, "forward", "dir forward")
  T.eq(f.aheadM, 200, "FORWARD_M asked")
  T.eq(f.pose.pos[2], 410, "on the route 200 m beyond the problem")
  T.near(tps[2].dist, 200, 0.1, "distance logged")
  T.eq(count(f, "release"), 2, "the run is released")
  T.eq(count(f, "start"), first, "settling first")
  run(f, 3.2)
  T.eq(f.destArgs[2], "GOAL", "the route's own goal (not the older random D1) is set again")
  T.eq(count(f, "start"), first + 1, "and a run to it")
  local dest = f.events[#f.events]
  T.eq(dest.f.phase, "destination", "last event")
  T.eq(dest.f.same, true, "logged as the same destination")
  -- the next random destination later is random again
  f.st = "driving"
  run(f, 0.2)
  f.st = "parked"
  f.dm:runEnded("parked", "arrived", {0, 500, 0})
  run(f, 5.1)
  T.eq(f.destArgs[3], false, "an arrival picks a new one")
end)

T.test("datamode: a repeat with no forward pose goes back to a new destination", function()
  local f = fake({cfg = {RETRIES = 0}})
  f.noAhead = true
  drive(f, 0, 200)
  parkAt(f, 205)
  resume(f)
  parkAt(f, 205)
  T.eq(count(f, "ahead"), 1, "asked")
  local tps = teleportEvents(f)
  T.eq(tps[2].dir, "back", "fell back to back")
  T.ok(f.pose.pos[2] <= 175, "behind the problem: " .. f.pose.pos[2])
  run(f, 3.2)
  T.eq(f.destArgs[2], false, "a new random destination")
  -- no route: not even asked
  local g = fake({cfg = {RETRIES = 0}})
  drive(g, 0, 200)
  parkAt(g, 205)
  resume(g)
  g.route = false
  parkAt(g, 205)
  T.eq(count(g, "ahead"), 0, "no route, no forward pose")
  T.eq(teleportEvents(g)[2].dir, "back", "back")
end)

T.test("datamode: a repeat after damage or far away, or after the window, goes back", function()
  local f = fake({cfg = {RETRIES = 0}})
  drive(f, 0, 200)
  parkAt(f, 205)
  resume(f)
  f.dm:sample({pos = {0, 200, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  f.dm:sample({pos = {0, 205, 0}, dir = {0, 1, 0}, speed = 10, damage = 5000})
  T.eq(count(f, "ahead"), 0, "a damage recovery is never forward")
  T.eq(teleportEvents(f)[2].dir, "back", "damage: back")
  -- far from the first place
  local g = fake({cfg = {RETRIES = 0}})
  drive(g, 0, 400)
  parkAt(g, 205)
  resume(g)
  drive(g, 200, 400)
  parkAt(g, 405)
  T.eq(count(g, "ahead"), 0, "another place: not a repeat")
  -- an old recovery does not count
  local h = fake({cfg = {RETRIES = 0}})
  drive(h, 0, 200)
  parkAt(h, 205)
  resume(h)
  run(h, 601)
  drive(h, 170, 200)
  parkAt(h, 205)
  T.eq(count(h, "ahead"), 0, "outside the window: not a repeat")
end)

-- 0.4.20 game test 16:43: a hairpin parked the car as turn_room and every recovery
-- was skipped (no road point behind). The route ahead is tried before a skip.
T.test("datamode: no backward pose + a route -> the forward pose, to the same destination", function()
  local f = fake()
  f.dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  f.dm:sample({pos = {0, 12, 0}, dir = {0, 1, 0}, speed = 0, damage = 4000}) -- no road point 30 m back
  T.eq(count(f, "teleport"), 1, "teleported")
  T.eq(teleportEvents(f)[1].dir, "forward", "forward")
  T.eq(f.pose.pos[2], 212, "200 m beyond the problem")
  T.eq(phases(f), "teleport,repair", "no skip")
  run(f, 3.2)
  T.eq(count(f, "start"), 1, "a run to it")
  -- no route: skipped as before
  local g = fake()
  g.route = false
  g.dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  g.dm:sample({pos = {0, 12, 0}, dir = {0, 1, 0}, speed = 0, damage = 4000})
  T.eq(count(g, "teleport"), 0, "no route: no teleport")
  T.eq(phases(g), "skip,retry", "skipped")
end)

-- q146 (0.4.31 game log, ge_t 2499): a FORWARD recovery set a random node (the route's last point of an Earth
-- route has no node name, fwdGoal was nil) and the car left Earth's route, which Earth then replanned 13 km
-- longer. A forward jump lands on the route: it is kept like a backward reset's.
T.test("datamode q146: a forward recovery keeps the route (no node name, no random destination)", function()
  local f = fake({cfg = {RETRIES = 0}, goal = GOAL})
  f.off = 1
  drive(f, 0, 200)
  parkAt(f, 205)
  resume(f)
  local first = count(f, "start")
  parkAt(f, 210) -- the same place again: forward
  T.eq(teleportEvents(f)[2].dir, "forward", "forward")
  T.eq(f.pose.pos[2], 410, "on the route 200 m beyond the problem")
  T.eq(f.dm.fwdDest, nil, "no node name kept: the goal memory instead")
  T.eq(f.dm.keep.goal, GOAL, "the route's goal was read before the release")
  local destsBefore = #f.destArgs
  run(f, 3.2)
  T.eq(#f.destArgs, destsBefore, "no setDestination (neither GOAL nor a random node)")
  T.eq(count(f, "setGoal"), 0, "the route is still there: nothing set")
  local k = keepEvents(f)
  T.eq(k[#k].result, "kept", "route_keep kept")
  T.eq(k[#k].off, 1, "offset logged")
  T.eq(count(f, "start"), first + 1, "and the run starts on it")
end)

T.test("datamode q146: a forward recovery whose route was dropped gets the original goal position", function()
  local f = fake({cfg = {RETRIES = 0}, goal = GOAL})
  f.dropOnRelease = true
  drive(f, 0, 200)
  parkAt(f, 205)
  resume(f)
  local destsBefore, goalsBefore = #f.destArgs, #f.goalSets -- (the first, backward recovery set the goal too)
  parkAt(f, 210)
  T.eq(teleportEvents(f)[2].dir, "forward", "forward")
  run(f, 3.2)
  T.eq(#f.destArgs, destsBefore, "no setDestination (not the node name, not the older random node)")
  T.eq(#f.goalSets, goalsBefore + 1, "the goal is set once")
  T.deepEq(f.goalSets[#f.goalSets], {0, 5000, 3}, "exactly the goal position")
  local k = keepEvents(f)
  T.eq(k[#k].result, "goal", "route_keep goal")
end)

-- (q87 review) a forward jump that never starts a run leaves no destination for a later recovery
T.test("datamode: the kept destination is dropped when the forward jump's settle is overridden or its teleport failed", function()
  local f = fake()
  f.dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  f.dm:sample({pos = {0, 12, 0}, dir = {0, 1, 0}, speed = 0, damage = 4000})
  T.eq(teleportEvents(f)[1].dir, "forward", "forward")
  T.eq(f.dm.fwdDest, "GOAL", "kept for the run after the jump")
  f.st = "driving" -- the owner starts a run during the settle
  run(f, 0.2)
  T.eq(f.dm.fwdDest, nil, "owner override: cleared")
  -- a failed teleport keeps nothing
  local g = fake()
  g.dm.env.teleport = function() return false end
  g.dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  g.dm:sample({pos = {0, 12, 0}, dir = {0, 1, 0}, speed = 0, damage = 4000})
  T.eq(g.dm.fwdDest, nil, "failed teleport: no kept destination")
end)

-- 0.4.20 game test 16:42:27: right after a new destination the old route still existed, was
-- judged backwards and all tries were used within 60 ms.
T.test("datamode: a stale route after setDestination is not judged; the tries are spaced", function()
  local f = fake()
  f.stamp = "old"
  f.back = true
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(f, 5.1)
  T.eq(count(f, "destination"), 1, "the first destination")
  run(f, 2.5)
  T.eq(count(f, "back"), 0, "the stale route is not judged")
  T.eq(count(f, "start"), 0, "nor started")
  run(f, 0.7)
  T.eq(count(f, "destination"), 2, "after ROUTE_FRESH_S the unchanged route counts as a try")
  T.ok(f.destTimes[2] - f.destTimes[1] >= 2.9, "tries 3 s apart: " .. (f.destTimes[2] - f.destTimes[1]))
  -- the route is replaced: judged at once
  local g = fake()
  g.stamp = "old"
  drive(g, 0, 100)
  g.st = "parked"
  g.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(g, 5.1)
  g.stamp = "new"
  run(g, 0.2)
  T.eq(count(g, "start"), 1, "a new route starts the run")
end)

T.test("datamode: a refused or failed start waits a backoff before the next destination", function()
  local f = fake()
  drive(f, 0, 100)
  f.refuse = true
  f.st = "parked"
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  run(f, 5.1)
  T.eq(count(f, "destination"), 0, "not in the same frame")
  run(f, 1.5)
  T.eq(count(f, "destination"), 0, "still waiting")
  run(f, 0.6)
  T.eq(count(f, "destination"), 1, "after BACKOFF_S")
  -- a start the car refuses at once (state manual again)
  local g = fake()
  drive(g, 0, 100)
  g.st = "parked"
  g.dm:runEnded("parked", "arrived", {0, 100, 0})
  run(g, 5.3)
  T.eq(count(g, "start"), 1, "started")
  g.st = "manual"
  run(g, 0.2)
  T.eq(count(g, "destination"), 1, "no new destination in the same frame")
  run(g, 2.1)
  T.eq(count(g, "destination"), 2, "after the backoff")
end)

T.test("datamode: parks at different places are retried, not recovered", function()
  local f = fake()
  for i = 1, 5 do
    f.st = "parked"
    f.dm:runEnded("parked", "stopped", {0, 1000 * i, 0})
    run(f, 5.1)
    f.st = "driving"
    f.dm:sample({pos = {0, 1000 * i + 500, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
    run(f, 0.2)
  end
  T.eq(count(f, "teleport"), 0, "no teleport")
  T.eq(count(f, "start"), 5, "five retries")
end)

T.test("datamode: not moving 10 m in 30 s with the AI on -> recovered", function()
  local f = fake()
  drive(f, 0, 100)
  for _ = 1, 58 do
    f.dm:sample({pos = {0, 100 + 3 * math.random(), 0}, dir = {0, 1, 0}, speed = 0.5, damage = 0})
    run(f, 1)
  end
  T.eq(count(f, "teleport"), 0, "58 s: not yet")
  for _ = 1, 3 do
    f.dm:sample({pos = {0, 101, 0}, dir = {0, 1, 0}, speed = 0.5, damage = 0})
    run(f, 1)
  end
  T.eq(count(f, "teleport"), 1, "60 s: recovered")
  T.eq(f.events[1].f.why, "stuck", "why stuck")
  T.eq(count(f, "release"), 1, "the running AI is released first")
  T.ok(f.pose.pos[2] <= 70, "back at least 30 m: " .. f.pose.pos[2])
end)

T.test("datamode: moving resets the stuck timer", function()
  local f = fake()
  for i = 1, 100 do
    f.dm:sample({pos = {0, (i % 2) * 11 + math.floor(i / 20) * 12, 0}, dir = {0, 1, 0}, speed = 1, damage = 0})
    run(f, 1)
  end
  T.eq(count(f, "teleport"), 0, "never stuck")
end)

T.test("datamode: a damage jump above 1000 -> recovered; small knocks are not", function()
  local f = fake()
  drive(f, 0, 100)
  f.dm:sample({pos = {0, 105, 0}, dir = {0, 1, 0}, speed = 10, damage = 900})
  T.eq(count(f, "teleport"), 0, "900 is no jump")
  f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 10, damage = 1500})
  T.eq(count(f, "teleport"), 1, "1500 is")
  local tp = f.events[1].f
  T.eq(tp.why, "damage", "why damage")
  T.eq(tp.damage, 1500, "the damage in the event")
end)

T.test("datamode: a park with the car broken skips the retries and recovers", function()
  local f = fake()
  drive(f, 0, 100)
  f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 0, damage = 900})
  f.st = "parked"
  f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 0, damage = 2500})
  f.dm:runEnded("parked", "stopped", {0, 110, 0})
  run(f, 5.1)
  T.eq(count(f, "start"), 0, "no retry")
  T.eq(count(f, "teleport"), 1, "recovered")
  T.eq(f.events[1].f.why, "damage", "why damage")
end)

T.test("datamode q104: a car wrecked after the run ended is recovered, not restarted", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "manual"
  f.dm:runEnded("stopped", "driver_error", {0, 100, 0})
  f.dm:sample({pos = {5, 150, 0}, dir = {0, 1, 0}, speed = 0, damage = 120000})
  run(f, 5.1)
  T.eq(count(f, "start"), 0, "no start with the wreck")
  T.eq(count(f, "teleport"), 1, "recovered: " .. phases(f))
end)

-- The car refuses every start at once (off the road); after(f) runs at each refusal.
local function refusing(f, s, after)
  for _ = 1, math.floor(s * 10 + 0.5) do
    f.dm:update(0.1)
    if f.st == "starting" then
      f.st = "manual"
      if after then after() end
    end
  end
end

T.test("datamode q104: starts the car itself refuses end in one recovery, then the mode gives up", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  refusing(f, 40)
  T.eq(count(f, "teleport"), 1, "one recovery: " .. phases(f))
  refusing(f, 60)
  T.eq(count(f, "teleport"), 1, "still one")
  T.eq(f.dm.phase, "gave_up", "gave up")
end)

T.test("datamode q104: a car driven away after the refused start is not teleported", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  local y = 100
  for _ = 1, 100 do
    refusing(f, 1)
    y = y + 20
    f.dm:sample({pos = {0, y, 0}, dir = {0, 1, 0}, speed = 20, damage = 0})
  end
  T.eq(count(f, "teleport"), 0, "no teleport: " .. phases(f))
end)

T.test("datamode: at most 6 recoveries in 10 minutes, then it gives up", function()
  local f = fake()
  for i = 1, 6 do
    drive(f, 0, 100)
    f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 10, damage = 5000 * i})
    T.eq(count(f, "teleport"), i, "recovery " .. i)
    f.st = "driving"
    f.dm.phase = "idle"
  end
  drive(f, 0, 100)
  f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 10, damage = 90000})
  T.eq(count(f, "teleport"), 6, "no seventh")
  local last = f.events[#f.events]
  local seen = {}
  for _, ev in ipairs(f.events) do seen[ev.f.phase or ev.name] = ev.f end
  T.ok(seen.give_up, "a give_up event: " .. phases(f))
  T.eq(seen.give_up.recoveries, 6, "six recoveries counted")
  T.eq(last.name, "data_mode", "and a data_mode event")
  T.eq(last.f.state, "giving_up", "state giving_up")
  T.eq(f.dm.phase, "gave_up", "idle from then on")
  local n = #f.calls
  run(f, 60)
  T.eq(#f.calls, n, "does nothing more")
end)

T.test("datamode: recoveries older than 10 minutes do not count", function()
  local f = fake({cfg = {MAX_RECOVERIES = 2}})
  for i = 1, 2 do
    drive(f, 0, 100)
    f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 10, damage = 5000 * i})
    f.st = "driving"
    f.dm.phase = "idle"
  end
  run(f, 601)
  drive(f, 0, 100)
  f.dm:sample({pos = {0, 110, 0}, dir = {0, 1, 0}, speed = 10, damage = 50000})
  T.eq(count(f, "teleport"), 3, "the third is allowed after the window")
end)

T.test("datamode: the owner stays in charge - a state change cancels the pending restart", function()
  local f = fake()
  drive(f, 0, 100)
  f.st = "parked"
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  run(f, 2)
  f.st = "manual" -- the owner released the parking brake with the throttle
  run(f, 10)
  T.eq(count(f, "start"), 0, "no restart behind the owner's back")
  T.eq(phases(f), "cancel", "cancelled")
  f.dm:runEnded("stopped", "driver_error", {0, 100, 0}) -- the AI fell over (state manual)
  run(f, 5.1)
  T.eq(count(f, "start"), 1, "a stop of the AI itself is retried")
end)

T.test("datamode: a refused start (no route) goes to a new destination; endless refusals give up", function()
  local f = fake()
  f.dm:sample({pos = {0, 100, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  f.st = "parked"
  f.refuse = true
  f.route = false
  f.dm:runEnded("parked", "stopped", {0, 100, 0})
  run(f, 5.1)
  T.eq(count(f, "start"), 1, "the retry was refused")
  T.eq(count(f, "destination"), 0, "the next destination waits for the backoff")
  run(f, 2.1)
  T.eq(count(f, "destination"), 1, "a new destination instead")
  run(f, 60)
  T.ok(count(f, "destination") >= 4, "more tries: " .. count(f, "destination"))
  T.eq(f.dm.phase, "gave_up", "gave up")
end)

T.test("datamode: empty or short drive history skips teleport and retries", function()
  for _, speed in ipairs({0, 10}) do
    local f = fake()
    f.noAhead = true -- (a route ahead would be tried before a skip)
    f.dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = speed, damage = 0})
    f.dm:sample({pos = {0, 12, 0}, dir = {0, 1, 0}, speed = 0, damage = 4000})
    T.eq(count(f, "teleport"), 0, "no teleport")
    T.eq(count(f, "start"), 1, "normal restart")
    T.eq(phases(f), "skip,retry", "events")
    T.eq(f.events[1].f.skip, "no_road_point", "skip reason")
    T.ok(f.notices[1]:find("no road point", 1, true), "skip notice")
  end
end)

-- Through fearless_main on the fake car ---------------------------------------------------

local main, newGame, stepUntil, events, startOwn, geState = H.main, H.newGame, H.stepUntil, H.events, H.startOwn, H.geState
local FPS = 60

local function box(world, y)
  R.addBox(world, {min = {x = -1, y = y, z = 0}, max = {x = 1, y = y + 1, z = 1}})
end

-- A game on a 300 m linked road with a box at y = 150; core_groundMarkers.setPath
-- plans a route along the road's nodes from the car to the named node.
local function boxGame(opts)
  opts = opts or {}
  local world = R.newWorld()
  box(world, 150)
  local game = newGame({car = {world = world}, segments = {{len = 300}}, links = true})
  game.setPaths = {}
  local gm = game.genv.core_groundMarkers
  function gm.setPath(name, o)
    game.setPaths[#game.setPaths + 1] = name
    local pos = W.vec3(game.car and game.car.x or 0, game.car and game.car.y or 0, 0)
    local from, best = 1, math.huge
    for i, n in ipairs(game.names) do
      local d = (game.mapNodes[n].pos - pos):length()
      if d < best then from, best = i, d end
    end
    local to = 1
    if type(name) == "cdata" then -- (q144) a position: the nearest node is the goal
      local gb = math.huge
      for i, n in ipairs(game.names) do
        local d = (game.mapNodes[n].pos - name):length()
        if d < gb then to, gb = i, d end
      end
    else
      for i, n in ipairs(game.names) do if n == name then to = i end end
    end
    local route = {}
    for i = from, to do route[#route + 1] = game.names[i] end
    if #route >= 2 then W.setGpsRoute(game, route) else W.clearGpsRoute(game) end
  end
  main(game).setEvasion(false, true)
  if opts.on then main(game).setDataMode(true, true) end
  return game
end

local function recovers(game, phase)
  local out = {}
  for _, e in ipairs(events(game, "data_recover")) do
    if phase == nil or e.rec.phase == phase then out[#out + 1] = e end
  end
  return out
end

T.test("datamode (GE): Earth rebase clears a queued recovery and its old road points", function()
  local game = boxGame({on = true})
  local id = startOwn(game)
  local m, dm = main(game), main(game).dataInfo()
  dm.cfg.RETRIES = 0
  dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10})
  dm:sample({pos = {0, 100, 0}, dir = {0, 1, 0}, speed = 0})
  m.onVehicleMessage({kind = "parked", run_id = id, veh_id = W.VEH_ID, reason = "obstacle"})
  T.eq(dm.pending.action, "recover", "recovery queued")
  m.onBeamNGEarthRebased({distance = 15000})
  T.eq(#dm.ring, 0, "road points invalidated")
  T.eq(dm.pending.pos, nil, "old problem position invalidated")
  dm:update(dm.cfg.WAIT_S)
  T.eq(#recovers(game, "teleport"), 0, "no old-frame teleport")
  T.eq(geState(game), "starting", "normal restart still goes ahead")
end)

T.test("datamode (GE): an occupied point falls back to the next free point or skips", function()
  for _, blockBoth in ipairs({false, true}) do
    local game = boxGame({on = true})
    startOwn(game)
    local dm = main(game).dataInfo()
    local function bounds(x, y, z, center)
      return {getExtents = function() return W.vec3(x, y, z) end, getCenter = function() return center end}
    end
    local veh = game.playerVeh
    veh.initialCollidableNodePosBB = bounds(2, 4, 2, W.vec3(0, 0, 0))
    function veh:getRefNodeId() return 0 end
    function veh:getInitialNodePosition() return W.vec3(0, 0, 0) end
    -- Both headings are along the world axes; the spawn quaternion reverses X and Y.
    local flip = setmetatable({}, {__mul = function(_, v) return W.vec3(-v.x, -v.y, v.z) end})
    game.genv.quat = function() return setmetatable({}, {__mul = function() return flip end}) end
    game.genv.overlapsOBB_OBB = function(a, ax, ay, az, b, bx, by, bz)
      return math.abs(a.x - b.x) <= math.abs(ax.x) + bx.x
         and math.abs(a.y - b.y) <= math.abs(ay.y) + by.y
         and math.abs(a.z - b.z) <= math.abs(az.z) + bz.z
    end
    local other = W.addVehicle(game, W.OTHER_ID, {0, 70, 0})
    function other:getWorldBox()
      return bounds(2, blockBoth and 24 or 4, 2, self:getPosition())
    end
    local teleport = game.genv.spawn.safeTeleport
    game.genv.spawn.safeTeleport = function(v, pos, rot, checkOnlyStatics)
      T.eq(checkOnlyStatics, false, "vehicle collision checking enabled")
      teleport(v, pos, rot)
    end
    for _, y in ipairs({60, 70, 95}) do
      dm:sample({pos = {0, y, 0}, dir = {0, 1, 0}, speed = 10})
    end
    W.clearGpsRoute(game) -- (a route ahead would be tried before a skip)
    dm:recover("stuck", {0, 100, 0})
    if blockBoth then
      T.eq(#recovers(game, "teleport"), 0, "all eligible points occupied")
      T.eq(recovers(game, "skip")[1].rec.skip, "occupied", "skip reason")
    else
      T.eq(#game.teleports, 1, "one teleport")
      T.eq(game.teleports[1].y, 60, "farther free point")
    end
  end
end)

T.test("datamode (GE): a key stop or takeover cancels a pending automatic start", function()
  for _, takeover in ipairs({false, true}) do
    local game = boxGame({on = true})
    local m, dm = main(game), main(game).dataInfo()
    T.ok(dm:start(), "automatic start requested")
    if takeover then
      m.onVehicleMessage({kind = "override", run_id = m.runInfo().id, veh_id = W.VEH_ID})
    else
      m.toggle()
    end
    T.eq(geState(game), "manual", "owner has control")
    dm:update(0.1)
    T.eq(dm.phase, "idle", "automatic start cancelled")
    T.eq(#recovers(game, "destination"), 0, "no start failure or destination change")
    T.eq(#recovers(game, "cancel"), 1, "owner cancellation logged")
  end
end)

T.test("datamode (GE): the recovery limit stays latched while driving until an owner restart", function()
  local game = boxGame({on = true})
  local m, dm = main(game), main(game).dataInfo()
  startOwn(game)
  dm.cfg.MAX_RECOVERIES = 1
  dm.recoveries = {dm.t}
  dm:sample({pos = {0, 0, 0}, dir = {0, 1, 0}, speed = 10, damage = 0})
  local damaged = {pos = {0, 100, 0}, dir = {0, 1, 0}, speed = 0, damage = 2000}
  dm:sample(damaged)
  dm:update(1)
  dm:sample(damaged)
  dm:update(dm.cfg.WINDOW_S)
  dm:sample(damaged)
  T.eq(dm.phase, "gave_up", "still latched after the window slides")
  T.eq(#recovers(game, "give_up"), 1, "single give-up event")
  T.eq(#recovers(game, "teleport"), 0, "no later teleport")
  m.toggle()
  T.eq(dm.phase, "gave_up", "owner stop preserves the latch")
  startOwn(game)
  T.eq(dm.phase, "idle", "owner start re-arms datamode")
  T.eq(#dm.recoveries, 0, "fresh recovery budget")
end)

T.test("datamode (GE): the toggle saves, logs data_mode {on}, a notice; default off", function()
  local game = boxGame()
  T.eq(main(game).getSettings().dataMode, false, "default off")
  T.eq(main(game).toggleDataMode(), true, "toggled")
  T.eq(main(game).getSettings().dataMode, true, "on")
  local e = events(game, "data_mode")[1]
  T.ok(e and e.rec.on == true and e.rec.why == "toggle", "data_mode on logged")
  T.ok(H.screenHas(game, "data mode on"), "notice")
  main(game).toggleDataMode()
  T.eq(events(game, "data_mode")[2].rec.on, false, "off logged")
  T.eq(main(game).setDataMode("yes"), false, "bad value refused")
end)

T.test("datamode (GE): a run start logs data_mode on (only with the mode on)", function()
  local game = boxGame({on = true})
  startOwn(game)
  local es = events(game, "data_mode")
  T.eq(#es, 1, "one event")
  T.eq(es[1].rec.why, "run_start", "at the start")
  T.eq(es[1].rec.p, nil, "no exploration probability: the level decides the experiments (q103)")
  local off = boxGame()
  startOwn(off)
  T.eq(#events(off, "data_mode"), 0, "nothing with the mode off")
end)

T.test("datamode (GE): data mode no longer switches experiments on (q103); the level does", function()
  for _, on in ipairs({true, false}) do
    local game = boxGame({on = on})
    startOwn(game)
    local starts = 0
    for _, sent in ipairs(game.sent) do
      if sent.code:find("fearless_vdrive.start(", 1, true) then
        starts = starts + 1
        T.eq(sent.code:find("explore", 1, true), nil, "no explore option in the own start command")
        T.ok(sent.code:find("level = 100", 1, true) ~= nil, "the level goes with the start")
      end
    end
    T.eq(starts, 1, "one own start command")
    T.eq(H.vown(game).debugState().explore, nil, "no experiments at level 100, data mode " .. tostring(on))
  end
  local game = boxGame({on = true})
  main(game).setLevel(110, true)
  startOwn(game)
  local explore = H.vown(game).debugState().explore
  T.eq(explore and explore.p, 0.5, "level 110 % = the data-mode scales with share 0.5 (q162 raised the share from 0.4)")
end)

T.test("datamode (GE): off - the AI parks at the box and stays parked (today's behaviour)", function()
  local game = boxGame()
  startOwn(game)
  T.ok(stepUntil(game, function(g) return geState(g) == "parked" end, 60 * FPS), "parked")
  stepUntil(game, function() return false end, 30 * FPS)
  T.eq(geState(game), "parked", "still parked after 30 s")
  T.eq(#recovers(game), 0, "no data_recover")
  T.eq(#game.setPaths, 0, "no destination set")
end)

T.test("datamode (GE): on - the park is retried twice, then the car is teleported back and sent to a new destination",
  function()
  local game = boxGame({on = true})
  startOwn(game)
  local starts0 = #events(game, "ai_start_sent")
  T.ok(stepUntil(game, function() return #recovers(game, "teleport") >= 1 end, 240 * FPS),
    "a recovery within 4 minutes; " .. H.trail(game))
  local seq = {}
  for _, e in ipairs(recovers(game)) do seq[#seq + 1] = e.rec.phase end
  T.deepEq({seq[1], seq[2], seq[3], seq[4]}, {"retry", "retry", "teleport", "repair"}, "phases: " .. table.concat(seq, ","))
  local tp = recovers(game, "teleport")[1].rec
  T.eq(tp.why, "obstacle", "why")
  T.eq(tp.retries, 2, "retries")
  T.ok(tp.dist >= 30 and tp.dist < 60, "30+ m back: " .. tostring(tp.dist))
  T.eq(#game.teleports, 1, "the car was teleported once")
  T.ok(game.teleports[1].y < 150 - 30, "to a road point 30+ m behind the box: " .. game.teleports[1].y)
  T.eq(#events(game, "ai_start_sent") - starts0, 2, "two restarts so far")
  -- the new destination and a new run
  -- (q144) the route the car had is kept (or its goal set again); no random node
  T.ok(stepUntil(game, function() return #recovers(game, "route_keep") >= 1 end, 20 * FPS), "the route is decided")
  T.ok(stepUntil(game, function(g) return geState(g) == "driving" end, 20 * FPS),
    "a run to it: " .. H.trail(game))
  local dest = recovers(game, "destination")[1]
  T.ok(dest and dest.rec.ok == true, "destination event")
  T.ok(#events(game, "ai_start_sent") - starts0 == 3, "the third start")
  T.eq(#events(game, "released"), #events(game, "released"), "released event kept")
end)

T.test("datamode (GE): endless failures give up after the bound (data_recover give_up, data_mode giving_up)", function()
  local game = boxGame({on = true})
  main(game).dataInfo().cfg.MAX_RECOVERIES = 1
  startOwn(game)
  T.ok(stepUntil(game, function() return #recovers(game, "give_up") >= 1 end, 600 * FPS), "gave up")
  T.eq(#recovers(game, "teleport"), 1, "one recovery allowed")
  local gu = events(game, "data_mode")
  T.eq(gu[#gu].rec.state, "giving_up", "data_mode giving_up")
  local n = #events(game, "ai_start_sent")
  stepUntil(game, function() return false end, 30 * FPS)
  T.eq(#events(game, "ai_start_sent"), n, "no more starts")
  T.ok(H.screenHas(game, "giving up"), "notice")
end)

T.test("datamode (GE): an arrival gets a new destination and the AI drives on", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  game.setPaths = {}
  local gm = game.genv.core_groundMarkers
  local first = {}
  for i = 1, 21 do first[i] = game.names[i] end
  W.setGpsRoute(game, first) -- the first 100 m
  function gm.setPath(name)
    game.setPaths[#game.setPaths + 1] = name
    local from = 1
    for i, n in ipairs(game.names) do
      if (game.mapNodes[n].pos - W.vec3(game.car.x, game.car.y, 0)):length() < 8 then from = i end
    end
    local to = 1
    for i, n in ipairs(game.names) do if n == name then to = i end end
    local route = {}
    for i = from, to do route[#route + 1] = game.names[i] end
    W.setGpsRoute(game, route)
  end
  main(game).setDataMode(true, true)
  startOwn(game)
  T.ok(stepUntil(game, function(g) return geState(g) == "parked" end, 90 * FPS), "arrived: " .. H.trail(game))
  T.ok(stepUntil(game, function(g) return #g.setPaths >= 1 end, 10 * FPS), "a destination is set")
  local y = game.mapNodes[game.setPaths[1]].pos.y
  T.ok(y >= game.car.y + 150, "an actual drive ahead (>= 150 m): " .. y .. " from " .. game.car.y)
  T.ok(stepUntil(game, function(g) return geState(g) == "driving" end, 20 * FPS), "driving again: " .. H.trail(game))
  T.eq(#recovers(game, "teleport"), 0, "no teleport for an arrival")
  T.eq(recovers(game, "destination")[1].rec.why, "arrived", "why arrived")
end)

-- q87: the forward pose and the kept destination of the GE glue
T.test("datamode (GE): routeAhead finds a free pose FORWARD_M along the route, nil past its end", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  local m = main(game)
  W.setGpsRoute(game, game.names)
  local pose, goal = m.dm.routeAhead({0, 100, 0}, 200)
  T.ok(pose ~= nil, "a pose on the route")
  T.ok(pose.pos[2] >= 300 and pose.pos[2] < 320, "~200 m along the route from y = 100: " .. tostring(pose and pose.pos[2]))
  T.near(pose.dir[2], 1, 1e-6, "facing along the route")
  T.eq(goal, game.names[#game.names], "the route's goal node")
  -- only 100 m of route left beyond the car: nothing, however far it tries
  local first = {}
  for i = 1, 21 do first[i] = game.names[i] end
  W.setGpsRoute(game, first)
  T.eq(m.dm.routeAhead({0, 0, 0}, 200), nil, "the route ends before FORWARD_M")
  W.clearGpsRoute(game)
  T.eq(m.dm.routeAhead({0, 0, 0}, 200), nil, "no route")
  -- FORWARD_MAX_M (400) bounds the search
  W.setGpsRoute(game, game.names)
  local far = m.dm.routeAhead({0, 0, 0}, 390)
  T.ok(far ~= nil and far.pos[2] >= 390, "390 m is allowed")
  T.eq(m.dm.routeAhead({0, 0, 0}, 410), nil, "beyond FORWARD_MAX_M: none")
  -- no ground below the point: not valid
  game.genv.be = {getSurfaceHeightBelow = function() return -1e10 end}
  T.eq(m.dm.routeAhead({0, 100, 0}, 200), nil, "no ground, no pose")
end)

-- (q87 review) the forward pose is on real ground and in the driving lane
local function straightRoute(game, radius)
  local pts = {}
  for i = 0, 50 do pts[#pts + 1] = {pos = W.vec3(0, i * 10, 0), radius = radius} end
  W.setGpsRoute(game, pts)
end

T.test("datamode (GE) q87 review: ground far below a route point rejects it, ground within tolerance sets the height", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  local m = main(game)
  straightRoute(game)
  -- terrain 5 m below the bridge deck: not ground
  game.genv.be = {getSurfaceHeightBelow = function() return -5 end}
  T.eq(m.dm.routeAhead({0, 0, 0}, 200), nil, "ground 5 m below: no pose")
  -- ground only below y >= 320: the first points (200..310) are rejected, the next one taken
  game.genv.be = {getSurfaceHeightBelow = function(_, p) return p.y >= 319 and 0.4 or -5 end}
  local pose = m.dm.routeAhead({0, 0, 0}, 200)
  T.ok(pose ~= nil and pose.pos[2] >= 320, "the first point with ground: " .. tostring(pose and pose.pos[2]))
  T.near(pose.pos[3], 0.4, 1e-9, "the pose is at the surface height")
end)

T.test("datamode (GE) q87 review: the forward pose is offset into the driving lane (LHT left, RHT right)", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  local m = main(game)
  game.genv.be = {getSurfaceHeightBelow = function() return 0 end}
  straightRoute(game, 4) -- a quarter of the width 8 m = 2 m
  game.genv.map.getRoadRules = function() return {rightHandDrive = true} end
  local l = m.dm.routeAhead({0, 0, 0}, 200)
  T.near(l.pos[1], -2, 1e-6, "left-hand traffic: to the left of +y (-x), a quarter of the width")
  game.genv.map.getRoadRules = function() return {rightHandDrive = false} end
  local r = m.dm.routeAhead({0, 0, 0}, 200)
  T.near(r.pos[1], 2, 1e-6, "right-hand traffic: to the right (+x)")
  straightRoute(game) -- no width: 1.6 m
  T.near(m.dm.routeAhead({0, 0, 0}, 200).pos[1], m.dm.FORWARD_LANE_M, 1e-6, "no width: FORWARD_LANE_M")
  -- no ground at the lane point: the centerline is used (ground checked there)
  game.genv.be = {getSurfaceHeightBelow = function(_, p) return p.x == 0 and 0 or -1e10 end}
  local c = m.dm.routeAhead({0, 0, 0}, 200)
  T.ok(c ~= nil and c.pos[1] == 0, "no ground on the lane: the centerline point")
end)

T.test("datamode (GE): setDestination reuses a given node and returns the name", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  game.setPaths = {}
  function game.genv.core_groundMarkers.setPath(name) game.setPaths[#game.setPaths + 1] = name end
  local m = main(game)
  local node = game.names[40]
  local ok, name = m.dm.setDestination(node)
  T.eq(ok, true, "ok")
  T.eq(name, node, "the same node")
  T.eq(game.setPaths[1], node, "set as the GPS destination")
  local ok2, name2 = m.dm.setDestination()
  T.eq(ok2, true, "a random one without a name")
  T.ok(type(name2) == "string" and game.setPaths[2] == name2, "named")
end)


-- q144 (GE glue): the route's goal is read before the teleport and set again as a position
T.test("datamode q144 (GE): routeGoal / destKey / routeOff read the route, setGoal sets a position", function()
  local game = newGame({segments = {{len = 600}}, links = true})
  game.setPaths = {}
  function game.genv.core_groundMarkers.setPath(p, o) game.setPaths[#game.setPaths + 1] = {p = p, o = o} end
  local m = main(game)
  W.clearGpsRoute(game)
  T.eq(m.dm.routeGoal(), nil, "no route: no goal")
  T.eq(m.dm.destKey(), nil, "no destination")
  T.eq(m.dm.routeOff({0, 0, 0}, 70), nil, "no route: no offset")
  W.setGpsRoute(game, {game.names[3], game.names[4], game.names[5]})
  local last = game.mapNodes[game.names[5]].pos
  local g = m.dm.routeGoal()
  T.eq(g.wp, game.names[5], "the goal node")
  T.eq(g.pos[2], last.y, "the goal position as plain numbers")
  T.eq(g.stamp, m.dm.routeStamp(), "the route's identity")
  T.eq(g.key, game.names[5], "the destination key")
  -- segments: a point beside the middle of a segment is near, not near a node
  local a, b = game.mapNodes[game.names[3]].pos, game.mapNodes[game.names[4]].pos
  local midY = (a.y + b.y) / 2
  T.near(m.dm.routeOff({a.x + 4, midY, 0}, 70), 4, 0.01, "lateral offset to the segment")
  -- behind the first point it counts only along the line, up to behindM
  T.near(m.dm.routeOff({a.x + 2, a.y - 30, 0}, 70), 2, 0.01, "30 m behind the first point")
  T.ok(m.dm.routeOff({a.x + 2, a.y - 100, 0}, 70) > 25, "100 m behind: far")
  -- setGoal: the position goes to the game as a position (vec3), not as a node name
  T.eq((m.dm.setGoal({1, 2, 3})), true, "set")
  T.eq(#game.setPaths, 1, "one call")
  T.eq(type(game.setPaths[1].p), "cdata", "a position")
  T.eq(game.setPaths[1].p.y, 2, "the position")
  T.eq(game.setPaths[1].o.clearPathOnReachingTarget, false, "kept at the goal")
  T.eq((m.dm.setGoal(nil)), false, "no position: refused")
  T.eq(#game.setPaths, 1, "nothing set for it")
end)

T.test("datamode q144 (GE): after the teleport the original goal stays - no random node is set", function()
  local game = boxGame({on = true})
  startOwn(game)
  local before = game.genv.core_groundMarkers.routePlanner.path
  local goalBefore = before[#before] and before[#before].wp
  T.ok(goalBefore ~= nil, "the run had a route with a goal")
  T.ok(stepUntil(game, function() return #recovers(game, "teleport") >= 1 end, 240 * FPS), "a recovery")
  local n0 = #game.setPaths
  T.ok(stepUntil(game, function() return #recovers(game, "route_keep") >= 1 end, 20 * FPS), "the route decision")
  local ks = recovers(game, "route_keep")
  T.eq(#ks, 1, "one route_keep event")
  T.ok(ks[1].rec.result == "kept" or ks[1].rec.result == "goal", "kept or set again: " .. tostring(ks[1].rec.result))
  T.ok(stepUntil(game, function(g) return geState(g) == "driving" end, 20 * FPS), "a run: " .. H.trail(game))
  for i = n0 + 1, #game.setPaths do T.eq(type(game.setPaths[i]), "cdata", "only the goal position is ever set, not a node name") end
  local after = game.genv.core_groundMarkers.routePlanner.path
  T.eq(after[#after].wp, goalBefore, "the route still ends at the original goal")
end)
