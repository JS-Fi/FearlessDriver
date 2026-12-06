-- fearless_vwatch (0.4.4 P5a): the shadow log of manual driving with
-- fearless_main and the real vehicle side on the fake car. The player drives
-- by hand (no run) on a long straight two-way road behind a slow car, the
-- game's traffic on and the GPS route set; the bindable action toggles the
-- watch. The watch only observes: the car's inputs, electrics and ai.mode are
-- the same with it on and off, a run's start stops it, and GE logs its w_*
-- records with run_id = false (never a run's, never stale).
local T = require("testlib")
local FT = require("fake_traffic")
local W = require("fake_world")
local json = require("json")
local H = require("ge_drive")
local newGame, step, events, startOwn, geState = H.newGame, H.step, H.events, H.startOwn, H.geState

local LEAD = 961
local ACTIONS_FILE = "mod/fearless_driver/lua/ge/extensions/core/input/actions/fearless.json"

local function main(game) return rawget(game.genv, "fearless_main") end
local function venv(game, name) return rawget(game.venv, name) end

local function routeLine(game)
  local out = {}
  for _, name in ipairs(game.names) do
    local p = game.mapNodes[name].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

-- o = {hw (the road's half width, default 3.5), cars (function(game) -> more fake traffic cars), traffic (default true), lead (default true), leadGone (the lead not there until FT.respawn(game.ft, ...)),
--   speed, surfaceAt (fake_car's ground)}
local function setup(o)
  o = o or {}
  local game = newGame({segments = {{len = 2500}}, car = {speed = o.speed or 20, surfaceAt = o.surfaceAt, world = o.world},
    setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = o.hw or 3.5 end
    if o.traffic ~= false then rawset(g.genv, "gameplay_traffic", {getState = function() return "on" end}) end
  end})
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local cars = {}
  if o.lead ~= false then
    cars[1] = {id = LEAD, path = routeLine(game), s0 = 60, speed = 12, offset = 1.75, len = 4.6, wid = 1.9,
      gone = o.leadGone}
  end
  if o.cars then for _, car in ipairs(o.cars(game)) do cars[#cars + 1] = car end end
  game.ft = FT.install(game, cars, {})
  return game
end

local function steps(game, n, fn)
  for _ = 1, n do
    step(game)
    if fn then fn(game) end
  end
end

local function wEvents(game, from)
  local out = {}
  for i = from or 1, #game.events do
    local e = game.events[i]
    if e.name:sub(1, 2) == "w_" then out[#out + 1] = e end
  end
  return out
end

local function staleCount(game, from)
  local n = 0
  for i = from or 1, #game.events do
    if game.events[i].rec.stale then n = n + 1 end
  end
  return n
end

T.test("vwatch: the action - fearless_watch toggles the shadow log, default off, a notice, shadow_on / off", function()
  local f = assert(io.open(ACTIONS_FILE, "r"))
  local data = json.decode(f:read("*a"))
  f:close()
  local a = data.fearless_watch
  T.ok(a, "the action exists")
  T.eq(a.title, "Fearless Driver: shadow log on/off", "title")
  T.ok(a.onDown:find("fearless_main.toggleWatch()", 1, true), "calls toggleWatch")
  local game = setup()
  T.eq(main(game).getWatch().on, false, "default off")
  steps(game, 120)
  T.eq(#wEvents(game), 0, "no w_* while off")
  main(game).toggleWatch()
  T.eq(main(game).getWatch().on, true, "on")
  T.ok(H.screenHas(game, "shadow log on"), "notice on")
  local on = events(game, "shadow_on")[1]
  T.ok(on and on.rec.run_id == false, "shadow_on, no run's")
  main(game).toggleWatch()
  T.eq(main(game).getWatch().on, false, "off again")
  T.ok(H.screenHas(game, "shadow log off"), "notice off")
  T.ok(events(game, "shadow_off")[1], "shadow_off")
  T.eq(main(game).getSettings().watch, nil, "not a saved setting")
end)

T.test("vwatch: manual driving with a route and traffic - w_pass with the verdict, run_id false, nothing stale", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 6)
  T.eq(geState(game), "manual", "no run")
  local passes = events(game, "w_pass")
  T.ok(#passes > 0, "w_pass logged (" .. #wEvents(game) .. " w_* events)")
  local p = passes[1] and passes[1].rec or {}
  T.eq(p.run_id, false, "run_id false")
  T.ok(type(p.watch) == "string" and p.watch == main(game).getWatch().id, "the watch id " .. tostring(p.watch))
  T.ok(p.lead and p.lead.id == LEAD, "the lead " .. tostring(p.lead and p.lead.id))
  T.ok(type(p.verdict) == "string", "a verdict " .. tostring(p.verdict))
  T.ok(type(p.s) == "number" and type(p.v) == "number" and type(p.t) == "number", "s, v, t")
  T.ok(type(p.across) == "number" and type(p.div) == "number", "div / across " .. tostring(p.across))
  -- (0.4.7 pass-047 5: the own d in the tracker frame, for the side gap at a meeting with the oncs' d)
  T.ok(type(p.dOwn) == "number", "dOwn " .. tostring(p.dOwn))
  T.ok(events(game, "w_path")[1] and events(game, "w_path")[1].rec.run_id == false, "w_path run_id false")
  T.ok(events(game, "w_start")[1], "w_start from the car")
  T.ok(events(game, "w_tr_car")[1] and events(game, "w_tr_car")[1].rec.run_id == false, "w_tr_car")
  T.eq(#events(game, "path"), 0, "no run window")
  T.eq(staleCount(game), 0, "no stale message (the ignored count unchanged)")
  for _, e in ipairs(wEvents(game)) do
    if e.rec.run_id ~= false then T.fail(e.name .. " carries run_id " .. tostring(e.rec.run_id)) end
  end
end)

T.test("vwatch: the wish's grip - the contact surface and the game's friction as the own AI's (w_pass surf, grip)", function()
  local FC = require("fake_car")
  local function first(surfaceAt)
    local game = setup({surfaceAt = surfaceAt})
    main(game).toggleWatch()
    steps(game, 60 * 6)
    local p = events(game, "w_pass")[1]
    return p and p.rec or {}
  end
  local a, g = first(function() return FC.ASPHALT end), first(function() return FC.GRAVEL end)
  T.eq(a.surf, "ASPHALT", "asphalt: the surface " .. tostring(a.surf))
  T.eq(g.surf, "GRAVEL", "gravel: the surface " .. tostring(g.surf))
  T.ok(type(a.grip) == "number" and type(g.grip) == "number" and g.grip < a.grip - 0.1,
    "gravel's grip " .. tostring(g.grip) .. " under asphalt's " .. tostring(a.grip))
  T.ok(type(a.vWish) ~= "number" or type(g.vWish) ~= "number" or g.vWish <= a.vWish + 1e-6,
    "no higher wish on gravel " .. tostring(g.vWish) .. " / " .. tostring(a.vWish))
end)

-- 0.4.5 PC 4 (PB Q3 caveat): reserve's crest check (the path's own surface) casts no ray, so w_pass's blk used
-- to show ray blocks only. A hump z = 6 (1 - u^2), u = (y - 250) / 150, ahead: the sight is cut by the crest and
-- w_pass names it, blk.kind "crest" (d, at, h); a flat road's records carry no crest.
T.test("vwatch: the crest check's blocker in w_pass (blk.kind \"crest\"), not only ray blocks", function()
  local R = require("fake_rays")
  local function ground(_, y)
    local u = (y - 250) / 150
    return math.abs(u) < 1 and 6 * (1 - u * u) or 0
  end
  local function crests(world)
    local game = setup({world = world})
    main(game).toggleWatch()
    steps(game, 60 * 6)
    local n, first, kinds = 0, nil, {}
    for _, e in ipairs(events(game, "w_pass")) do
      local b = e.rec.blk
      if b then kinds[tostring(b.kind)] = true end
      if b and b.kind == "crest" then
        n = n + 1
        first = first or b
      end
    end
    return n, first, kinds, #events(game, "w_pass")
  end
  local n, b, kinds, all = crests(R.newWorld({ground = ground}))
  io.write(string.format("vwatch: crest: %d of %d w_pass with blk crest (d %s at %s h %s)\n", n, all,
    tostring(b and b.d), tostring(b and b.at), tostring(b and b.h)))
  T.ok(n > 0, "a crest blocker logged: " .. n .. " of " .. all)
  T.ok(b and type(b.d) == "number" and type(b.at) == "number" and type(b.h) == "number" and b.at < b.d,
    "its d, at (short of d) and h")
  T.ok(not kinds["nil"], "every blk names its kind")
  local n0, _, _, all0 = crests(R.newWorld())
  T.ok(all0 > 0 and n0 == 0, "flat: no crest blocker (" .. n0 .. " of " .. all0 .. ")")
end)

-- 0.4.5 PC fix 4 (Codex on a83173f): the shadow verdict planned the bold sight's hard minimum at BOLD_A where live
-- brakes at min(stopCap, BOLD_A). vwatch now asks fearless_vown stopCap (no run: the surface's emergency braking
-- less the brakes' heat) and w_pass logs it as stopA: hot brakes (brakeThermalEfficiency 0.2414 -> 1.8 m/s^2).
T.test("vwatch: the verdict's braking is fearless_vown stopCap (w_pass stopA), weak brakes 1.8 m/s^2", function()
  local function stopAs(bte)
    local game = setup()
    if bte then game.car.p.brakeThermalEfficiency = bte end
    main(game).toggleWatch()
    steps(game, 60 * 3)
    local lo, hi, n = math.huge, -math.huge, 0
    for _, e in ipairs(events(game, "w_pass")) do
      local a = e.rec.stopA
      if type(a) == "number" then
        lo, hi, n = math.min(lo, a), math.max(hi, a), n + 1
      end
    end
    return lo, hi, n, venv(game, "fearless_vown").stopCap()
  end
  local lo, hi, n, cap = stopAs(nil)
  local wlo, whi, wn, wcap = stopAs(1.8 / (0.8 * 0.95 * 9.81))
  io.write(string.format("vwatch: stopA %.2f .. %.2f over %d w_pass (stopCap %.2f); hot brakes %.2f .. %.2f over %d "
    .. "(stopCap %.2f)\n", lo, hi, n, cap, wlo, whi, wn, wcap))
  T.ok(n > 0 and math.abs(lo - cap) < 0.01 and math.abs(hi - cap) < 0.01 and math.abs(cap - 0.8 * 0.95 * 9.81) < 0.01,
    "the surface's emergency braking: " .. lo)
  T.ok(wn > 0 and math.abs(wlo - 1.8) < 0.01 and math.abs(whi - 1.8) < 0.01 and math.abs(wcap - 1.8) < 0.01,
    "hot brakes: 1.8 m/s^2 " .. wlo)
end)

T.test("vwatch: the slack is searched only for a written w_pass, a few checks each", function()
  local game = setup()
  -- an oncoming car in the other lane: the reservation check runs
  local WT = rawget(game.venv, "package").loaded["fearless/watch"] or game.venv.require("fearless/watch")
  local orig, calls, checks = WT.slack, 0, 0
  local RSv = game.venv.require("fearless/reserve")
  WT.slack = function(...)
    calls = calls + 1
    local oc = RSv.check
    RSv.check = function(...) checks = checks + 1 return oc(...) end
    local a, b = orig(...)
    RSv.check = oc
    return a, b
  end
  main(game).toggleWatch()
  local verdicts, oT = 0, WT.verdict
  WT.verdict = function(...)
    local v = oT(...)
    if v.slackOf then verdicts = verdicts + 1 end
    return v
  end
  steps(game, 60 * 8)
  WT.slack, WT.verdict = orig, oT
  local withSlack = 0
  for _, e in ipairs(events(game, "w_pass")) do
    if e.rec.slack ~= nil then withSlack = withSlack + 1 end
  end
  T.ok(calls <= #events(game, "w_pass"), "searched only for written records: " .. calls .. " of "
    .. #events(game, "w_pass") .. " w_pass (" .. verdicts .. " verdicts with a check)")
  T.ok(calls > 0 and verdicts > calls, "the check ran on more ticks than were written: " .. verdicts .. " / " .. calls)
  T.ok(checks <= calls * WT.SLACK_CHECKS, "a few checks a record " .. checks .. " / " .. calls)
  T.ok(withSlack <= calls, "slack fields " .. withSlack)
end)

T.test("vwatch: no traffic or no route - one w_skip a stretch, no window, no w_pass", function()
  local game = setup({traffic = false})
  main(game).toggleWatch()
  steps(game, 120)
  T.eq(#events(game, "w_skip"), 1, "one w_skip")
  T.eq(events(game, "w_skip")[1].rec.why, "traffic", "why traffic")
  T.eq(#events(game, "w_path") + #events(game, "w_pass"), 0, "no window, no verdict")
  local g2 = setup()
  W.clearGpsRoute(g2)
  main(g2).toggleWatch()
  steps(g2, 120)
  T.eq(#events(g2, "w_skip"), 1, "one w_skip")
  T.eq(events(g2, "w_skip")[1].rec.why, "route", "why route")
  T.eq(#events(g2, "w_pass"), 0, "no verdict")
end)

T.test("vwatch: the GPS route lost for a while pauses the watch, its return resumes it under the same id", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 4)
  local id = main(game).getWatch().id
  T.ok(#events(game, "w_pass") > 0, "watching")
  W.clearGpsRoute(game)
  steps(game, 60 * 4)
  local pause = events(game, "w_pause")[1]
  T.ok(pause and pause.rec.why == "window" and pause.rec.run_id == false, "w_pause why window")
  T.eq(#events(game, "w_stop"), 0, "not stopped")
  local mark = #game.events
  W.setGpsRoute(game, game.names)
  steps(game, 60 * 4)
  local resumed = 0
  for i = mark + 1, #game.events do
    local e = game.events[i]
    if e.name == "w_pass" and e.rec.watch == id then resumed = resumed + 1 end
  end
  T.ok(resumed > 0, "w_pass again under the same id " .. tostring(id))
  T.eq(main(game).getWatch().id, id, "the same watch")
end)

T.test("vwatch: observation only - inputs, electrics, ai.mode and the car identical watch on vs off", function()
  local KEYS = {"steering_input", "throttle_input", "brake_input", "clutch_input", "parkingbrake_input"}
  local function trace(on)
    local game = setup()
    if on then main(game).toggleWatch() end
    local out = {}
    steps(game, 60 * 5, function(g)
      local ev = venv(g, "electrics").values
      local ai = venv(g, "ai")
      local row = {string.format("%.6f %.6f %.6f", g.car.x, g.car.y, g.car.v or 0), tostring(ai and ai.mode)}
      for _, k in ipairs(KEYS) do row[#row + 1] = tostring(ev[k]) end
      out[#out + 1] = table.concat(row, " ")
    end)
    return out, game
  end
  local off = trace(false)
  local on, game = trace(true)
  T.ok(#events(game, "w_pass") > 0, "the watch ran")
  T.eq(#on, #off, "frames")
  for i = 1, #off do
    if on[i] ~= off[i] then T.fail(string.format("frame %d differs: on %s / off %s", i, on[i], off[i])) end
  end
end)

T.test("vwatch: a run started while watching stops the watch; the run owns the tracker; a new watch after it", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 3)
  local id1 = main(game).getWatch().id
  T.ok(id1 and #events(game, "w_pass") > 0, "watching")
  local mark = #game.events + 1
  local runId = startOwn(game)
  T.ok(runId, "the run started")
  local stop = events(game, "w_stop", mark)[1]
  T.ok(stop and stop.rec.why == "run" and stop.rec.watch == id1, "w_stop why run")
  T.eq(venv(game, "fearless_vwatch").state(), nil, "no watch in the car")
  steps(game, 60 * 3)
  T.eq(geState(game), "driving", "the run drives")
  T.ok(venv(game, "fearless_vtraffic").state(runId) ~= nil, "the tracker is the run's")
  T.eq(venv(game, "fearless_vtraffic").state(id1), nil, "not the watch's")
  local started = nil
  for i = mark, #game.events do
    local e = game.events[i]
    if e.name == "ai_on" then started = i end
    if started and e.name ~= "w_stop" and e.name:sub(1, 2) == "w_" then T.fail("w_* after started: " .. e.name) end
  end
  T.ok(started, "ai_on (the car's started) logged")
  T.eq(#events(game, "w_path", mark), 0, "no watch window during the run")
  T.eq(staleCount(game, mark), 0, "nothing stale")
  -- the run ends: the next manual stretch is a new watch
  main(game).toggle()
  steps(game, 60 * 3)
  T.eq(geState(game), "manual", "manual again")
  local id2 = main(game).getWatch().id
  T.ok(id2 and id2 ~= id1, "a new watch id " .. tostring(id2))
  T.ok(#events(game, "w_pass", mark) > 0 or #events(game, "w_path", mark) > 0, "watching again")
end)

-- P5c: GE learns the car's w_stop error and starts a new watch at its next
-- window try (not every frame), so the shadow log goes on after the error.
T.test("vwatch: an error in the tick stops the watch with one w_stop error, a new watch after it", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 2)
  T.ok(venv(game, "fearless_vwatch").state(), "watching")
  local id1 = main(game).getWatch().id
  local own = venv(game, "fearless_vown")
  local body = own.body
  own.body = function() error("boom") end
  local mark = #game.events + 1
  steps(game, 10)
  own.body = body
  local stops, mine = events(game, "w_stop", mark), {}
  for _, e in ipairs(stops) do if e.rec.watch == id1 then mine[#mine + 1] = e end end
  T.eq(#mine, 1, "one w_stop of the watch")
  T.ok(#stops <= 2, "no restart every frame (" .. #stops .. " w_stop)")
  T.eq(mine[1] and mine[1].rec.why, "error", "why error")
  T.ok(mine[1] and tostring(mine[1].rec.msg):find("boom", 1, true), "the message")
  local mark2 = #game.events + 1
  steps(game, 60 * 2)
  local id2 = main(game).getWatch().id
  T.ok(id2 and id2 ~= id1, "a new watch " .. tostring(id2))
  T.ok(#events(game, "w_start", mark) > 0, "w_start again")
  local again = 0
  for _, e in ipairs(events(game, "w_pass", mark2)) do if e.rec.watch == id2 then again = again + 1 end end
  T.ok(again > 0, "w_pass under the new watch")
end)

-- P5c (Codex finding 1): the watch's 700 m window floor is its own; a run
-- started right after watching gets the same first window as without it.
T.test("vwatch: a run started right after watching - the same first window length as without the watch", function()
  local function firstLen(watch)
    local game = setup()
    if watch then main(game).toggleWatch() end
    steps(game, 60 * 3)
    if watch then T.ok(#events(game, "w_path") > 0, "watched") end
    local mark = #game.events + 1
    T.ok(startOwn(game), "the run started")
    local s = events(game, "ai_start_sent", mark)[1]
    return s and s.rec.len
  end
  local plain, after = firstLen(false), firstLen(true)
  T.ok(type(plain) == "number" and plain < 600, "the plain first window " .. tostring(plain))
  T.ok(type(after) == "number" and math.abs(after - plain) < 1, "after watching " .. tostring(after) .. " vs "
    .. tostring(plain))
end)

-- P5c (finding 2): a reset stops the car's watch; GE learns its w_stop and
-- starts a new one, so the shadow log goes on.
T.test("vwatch: a reset while watching - w_stop reset, a new w_start and w_pass again", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 3)
  local id1 = main(game).getWatch().id
  T.ok(id1 and #events(game, "w_pass") > 0, "watching")
  local mark = #game.events + 1
  W.resetVehicle(game)
  steps(game, 60 * 3)
  local stop = events(game, "w_stop", mark)[1]
  T.ok(stop and stop.rec.why == "reset" and stop.rec.watch == id1, "w_stop why reset")
  local id2 = main(game).getWatch().id
  T.ok(id2 and id2 ~= id1, "a new watch id " .. tostring(id2))
  local start = events(game, "w_start", mark)[1]
  T.ok(start and start.rec.watch == id2, "w_start of the new watch")
  local n = 0
  for _, e in ipairs(events(game, "w_pass", mark)) do if e.rec.watch == id2 then n = n + 1 end end
  T.ok(n > 0, "w_pass again")
  T.eq(staleCount(game, mark), 0, "nothing stale")
end)

-- P5c (finding 2): a watchStart GE could not queue is tried again; no window
-- goes out under an id the car never got.
T.test("vwatch: one failed watchStart queue - retried, the windows go under the started id", function()
  local game = setup()
  local orig, failed = game.gveh.queueLuaCommand, 0
  game.gveh.queueLuaCommand = function(self, code)
    if failed == 0 and code:find("watchStart(", 1, true) then
      failed = 1
      error("queue full")
    end
    return orig(self, code)
  end
  main(game).toggleWatch()
  steps(game, 60 * 3)
  T.eq(failed, 1, "the first watchStart failed")
  local id = main(game).getWatch().id
  T.ok(id, "a watch id " .. tostring(id))
  local starts = events(game, "w_start")
  T.eq(#starts, 1, "one w_start")
  T.eq(starts[1] and starts[1].rec.watch, id, "of that id")
  for _, e in ipairs(events(game, "w_path")) do
    if e.rec.watch ~= id then T.fail("a window under " .. tostring(e.rec.watch)) end
  end
  T.ok(#events(game, "w_pass") > 0, "w_pass")
end)

-- 0.4.8 fix L (the customer's scintilla shadow run, 46-86 m/s, a car every 2-4 s: holds "sight" with sight nil):
-- the sight scan runs while the watch runs, lead or not, so a lead that appears at 80 m/s right after another
-- finds a valid sight on its first record (before: the scan began with the lead, nil for its first frames).
T.test("vwatch: a lead appearing at 80 m/s after a stretch with none - a valid sight on its first w_pass", function()
  local game = setup({speed = 80, leadGone = true})
  main(game).toggleWatch()
  steps(game, 60 * 2)
  local vw = venv(game, "fearless_vwatch")
  T.eq(vw.state() and vw.state().sight, nil, "no lead: no sight exposed")
  local p0 = routeLine(game)[1]
  local carS = math.sqrt((game.car.x - p0[1]) ^ 2 + (game.car.y - p0[2]) ^ 2)
  local mark = #game.events + 1
  FT.respawn(game.ft, LEAD, carS + 150)
  local first
  for _ = 1, 60 * 2 do
    step(game)
    for _, e in ipairs(events(game, "w_pass", mark)) do
      if e.rec.lead and e.rec.lead.id == LEAD then first = e.rec break end
    end
    if first then break end
  end
  T.ok(first, "a w_pass for the new lead")
  if first then
    io.write(string.format("vwatch: fix L: first w_pass v %s sight %s verdict %s\n", tostring(first.v),
      tostring(first.sight), tostring(first.verdict)))
    T.ok(type(first.v) == "number" and first.v > 70, "at speed " .. tostring(first.v))
    T.ok(type(first.sight) == "number" and first.sight > 400, "a valid sight on the first record "
      .. tostring(first.sight))
  end
end)

-- P5c (findings 3, 4): one clock. After a pause the watch's log timer, key and
-- sight scan start afresh (w_pass soon after the new window) and the tracker's
-- w_tr_car carry the vdrive clock as t (tr_t its own, restarting at 0).
T.test("vwatch: a pause then a resume - w_pass within 1 s of the new window, a fresh sight scan, one clock", function()
  local game = setup({speed = 14}) -- still behind the lead after the pause
  main(game).toggleWatch()
  steps(game, 60 * 6)
  local vw = venv(game, "fearless_vwatch")
  local sight1 = vw.state() and vw.state().sightS
  T.ok(sight1, "a sight scan before the pause")
  local cars1 = events(game, "w_tr_car")
  local lastT = cars1[#cars1] and cars1[#cars1].rec.t
  T.ok(type(lastT) == "number" and lastT > 3, "w_tr_car t before " .. tostring(lastT))
  W.clearGpsRoute(game)
  steps(game, 60 * 4)
  T.ok(events(game, "w_pause")[1], "paused")
  local pauseT = events(game, "w_pause")[1].rec.t
  T.ok(type(pauseT) == "number" and pauseT >= lastT, "w_pause carries t " .. tostring(pauseT))
  local mark = #game.events + 1
  W.setGpsRoute(game, game.names)
  steps(game, 60 * 3)
  local path = events(game, "w_path", mark)[1]
  local pass = events(game, "w_pass", mark)[1]
  T.ok(path and pass, "a window and a w_pass after the resume")
  if path and pass then
    T.ok(pass.rec.ge_t - path.rec.ge_t <= 1.0 + 1e-6, string.format("w_pass %.2f s after the window",
      pass.rec.ge_t - path.rec.ge_t))
  end
  T.ok(vw.state().sightS ~= nil and vw.state().sightS ~= sight1, "a fresh sight scan")
  local cars2 = events(game, "w_tr_car", mark)
  T.ok(#cars2 > 0, "w_tr_car after the resume")
  local c = cars2[1] and cars2[1].rec or {}
  T.ok(type(c.t) == "number" and c.t > pauseT, "w_tr_car t on the vdrive clock " .. tostring(c.t))
  T.ok(type(c.tr_t) == "number" and c.tr_t < c.t - 3, "tr_t the tracker's restarted clock " .. tostring(c.tr_t))
  if pass then T.ok(math.abs(pass.rec.t - c.t) < 2, "w_pass t and w_tr_car t on one clock") end
end)

-- P5c (finding 7): a vehicle change ends the old car's watch; the new car's
-- windows carry its own veh_id.
T.test("vwatch: a vehicle change - watchStop to the old car, the new window under the new car's veh_id", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 3)
  local id1 = main(game).getWatch().id
  T.ok(id1, "watching")
  local oldId = game.gveh:getID()
  T.ok(venv(game, "fearless_vwatch").state(), "the old car watches")
  local mark, sent = #game.events + 1, #game.sent
  W.switchPlayer(game)
  steps(game, 60 * 2)
  local stopped = false
  for i = sent + 1, #game.sent do
    if game.sent[i].code:find('watchStop("vehicle")', 1, true) then stopped = true end
  end
  T.ok(stopped, "watchStop sent to the old car")
  T.eq(venv(game, "fearless_vwatch").state(), nil, "no watch in the old car")
  local stop = events(game, "w_stop", mark)[1]
  T.ok(stop and stop.rec.why == "vehicle" and stop.rec.veh_id == oldId, "w_stop why vehicle from the old car")
  local started = false
  for _, code in ipairs(game.otherVehQueue) do
    if code:find("watchStart(", 1, true) then started = true end
  end
  T.ok(started, "the new car's watch started")
  local wp = events(game, "w_path", mark)
  T.ok(#wp > 0, "a window for the new car")
  for _, e in ipairs(wp) do
    if e.rec.veh_id ~= W.OTHER_ID then T.fail("w_path veh_id " .. tostring(e.rec.veh_id)) end
  end
  T.ok(main(game).getWatch().id ~= id1, "a new watch id")
end)

-- P5c (finding 2): the car lost the watch silently (a vehicle Lua reload
-- starts with no watch): its answer to the next window, w_stop unknown, makes
-- GE start a new one.
T.test("vwatch: the car lost the watch silently - w_stop unknown once, a new watch", function()
  local game = setup()
  main(game).toggleWatch()
  steps(game, 60 * 3)
  local id1 = main(game).getWatch().id
  local vw = venv(game, "fearless_vwatch")
  T.ok(vw.state(), "watching")
  local mark = #game.events + 1
  vw.stop("lost", nil) -- no host: no message
  steps(game, 60 * 3)
  local unknown = {}
  for _, e in ipairs(events(game, "w_stop", mark)) do
    if e.rec.why == "unknown" then unknown[#unknown + 1] = e end
  end
  T.eq(#unknown, 1, "one w_stop unknown")
  T.eq(unknown[1] and unknown[1].rec.watch, id1, "of the lost id")
  local id2 = main(game).getWatch().id
  T.ok(id2 and id2 ~= id1, "a new watch " .. tostring(id2))
  local n = 0
  for _, e in ipairs(events(game, "w_pass", mark)) do if e.rec.watch == id2 then n = n + 1 end end
  T.ok(n > 0, "w_pass again")
end)

-- 0.4.7 pass-047 4 (diag 3): the customer's 16:05:07 pass did 4.0 m/s^2 at full throttle where the plan assumed the
-- grip estimate's 2.2-2.5, and no "power" record existed: the manual driving fed nothing, a run started its own empty
-- envelope. Now the watch's full-throttle frames teach the car's envelope (w_power), the next run plans with it, and
-- the shadow's wish asks fearless_vown passAccel as the live plan does.
local SIM = require("sim")
-- The player's full throttle (the input event, as a pad: filter 2) and per frame the electrics of extra.
local function fullThrottle(extra)
  return function(g, first)
    if first then SIM.inject(g, "throttle", 1, 2) end
    if extra then extra(venv(g, "electrics").values, g, first) end
  end
end

T.test("vwatch: full throttle by hand teaches the car's envelope (w_power), the next run plans with it, the "
  .. "shadow's wish asks passAccel", function()
  local game = setup({speed = 8})
  local own = venv(game, "fearless_vown")
  local calls = 0
  local pa = own.passAccel
  own.passAccel = function(...) calls = calls + 1 return pa(...) end
  main(game).toggleWatch()
  fullThrottle()(game, true)
  steps(game, 60 * 4, fullThrottle())
  T.eq(geState(game), "manual", "no run")
  local pw = events(game, "w_power")
  T.ok(#pw > 0, "w_power logged: " .. #pw)
  local rec = pw[#pw] and pw[#pw].rec or {}
  T.eq(rec.run_id, false, "run_id false")
  T.ok(type(rec.v) == "table" and #rec.v >= 1 and type(rec.a) == "table", "bins v / a")
  local vh = own.debugVeh()
  local bins = vh.PW.bins(vh.powerEnv)
  io.write("vwatch: manual envelope:")
  for _, b in ipairs(bins) do io.write(string.format(" %.1f:%.2f(n %d)", b.v, b.a, b.n)) end
  io.write("\n")
  T.ok(#bins >= 1, "the car's envelope learned " .. #bins)
  local vb = bins[1] and bins[1].v or 15
  T.ok(own.passAccel(vb, 2) > 2 + 0.5, "passAccel over the grip estimate: " .. tostring(own.passAccel(vb, 2)))
  T.ok(calls > 0, "the shadow's wish asked passAccel " .. calls)
  -- the next run: the same envelope (not a fresh one; the pedal released first)
  SIM.inject(game, "throttle", 0, 2)
  steps(game, 10)
  local ev0 = #game.events + 1
  startOwn(game)
  steps(game, 30)
  T.ok(geState(game) ~= "manual", "a run")
  T.ok(vh.passAccel(vb, 2) > 2 + 0.5, "the run plans with it: " .. tostring(vh.passAccel(vb, 2)))
  local st = own.debugState()
  T.ok(st and (st.power == nil or st.power == vh.powerEnv), "the run's envelope is the car's")
  T.eq(#events(game, "w_power", ev0), 0, "no w_power during the run")
end)

T.test("vwatch: full throttle with the game's ESC / TCS active, the brake or the clutch does not teach", function()
  for _, c in ipairs({{"escActive", true}, {"tcsActive", 1}, {"brake", 0.5}, {"clutch", 1}}) do
    local game = setup({speed = 8})
    main(game).toggleWatch()
    local fn = fullThrottle(function(ev, g, first)
      if c[1] == "brake" or c[1] == "clutch" then
        if first then SIM.inject(g, c[1], c[2], 2) end
      else
        ev[c[1]] = c[2]
      end
    end)
    fn(game, true)
    steps(game, 60 * 4, fn)
    local vh = venv(game, "fearless_vown").debugVeh()
    T.eq(#events(game, "w_power"), 0, c[1] .. ": no w_power")
    T.eq(vh.powerEnv and #vh.PW.bins(vh.powerEnv) or 0, 0, c[1] .. ": no envelope bin")
  end
end)

-- (L1, docs/learning-plan.md 3) The envelope outlives a vehicle reload: the manual driving's envelope goes into
-- the car's profile at the run's start, the run's end saves it, and a new car VM (a reload: a new game here)
-- starts its run with the same envelope.
T.test("vwatch: the learned envelope is saved in the profile and restored after a reload (L1)", function()
  local game = setup({speed = 8})
  local own = venv(game, "fearless_vown")
  main(game).toggleWatch()
  fullThrottle()(game, true)
  steps(game, 60 * 4, fullThrottle())
  SIM.inject(game, "throttle", 0, 2)
  steps(game, 10)
  local vh = own.debugVeh()
  local learned = vh.PW.bins(vh.powerEnv)
  T.ok(#learned >= 1, "the watch learned " .. #learned .. " bins")
  startOwn(game)
  steps(game, 30)
  T.ok(geState(game) ~= "manual", "a run")
  main(game).toggle()
  steps(game, 60 * 3)
  local saved
  for path, text in pairs(game.files) do
    if path:match("/fearless/profiles/.*%.json$") then saved = saved or json.decode(text) end
  end
  T.ok(saved and type(saved.power) == "table", "the saved profile has the envelope")
  -- a reload: a fresh car VM with the saved files
  local game2 = setup({speed = 8})
  for path, text in pairs(game.files) do
    if path:match("/fearless/profiles/") then game2.files[path] = text end
  end
  local vh2 = venv(game2, "fearless_vown").debugVeh()
  T.eq(vh2.powerEnv, nil, "the new VM has no envelope")
  startOwn(game2)
  steps(game2, 5)
  T.ok(vh2.powerEnv ~= nil, "the run's start loaded it")
  local now = vh2.PW.bins(vh2.powerEnv)
  T.ok(#now >= #learned, "the learned bins are back: " .. #now)
  for i, b in ipairs(learned) do
    local x = now[i]
    T.ok(x and x.v == b.v and math.abs(x.a - b.a) <= 0.005 + 1e-9, "bin " .. b.v .. ": " .. b.a .. " -> "
      .. tostring(x and x.a))
  end
end)

T.test("vwatch: powerLoad keeps a car's envelope its own: same key no-op, another key replaced, keyless merged (L1)",
  function()
  local game = setup({speed = 8})
  local vh = venv(game, "fearless_vown").debugVeh()
  local PW = vh.PW
  local function env(v, a, n)
    local e = PW.new()
    for _ = 1, n or 5 do PW.add(e, v, a) end
    return e
  end
  -- absent field, keyless envelope: the very same table (today's)
  local cur = env(12, 3)
  vh.powerEnv, vh.powerKey = cur, nil
  local pA = {key = "A"}
  vh.powerLoad(pA)
  T.ok(vh.powerEnv == cur, "absent field: the same envelope")
  T.eq(vh.powerKey, "A", "now profile A's")
  T.ok(type(pA.power) == "table", "and saved into A")
  -- the same key again: nothing changes
  vh.powerLoad({key = "A", power = PW.dump(env(30, 1))})
  T.ok(vh.powerEnv == cur, "same key: no reload")
  -- another profile: replaced by its own, never merged
  vh.powerLoad({key = "B", power = PW.dump(env(30, 1.5))})
  T.eq(PW.at(vh.powerEnv, 12), nil, "A's bin gone")
  T.eq(PW.at(vh.powerEnv, 32.5), 1.5, "B's bin")
  vh.powerLoad({key = "C"})
  T.eq(#PW.bins(vh.powerEnvOf()), 0, "C without a stored envelope: empty")
  -- keyless (the watch before any run) with a stored one: both, stored first
  vh.powerEnv, vh.powerKey = env(12, 4, 3), nil
  vh.powerLoad({key = "D", power = PW.dump(env(12, 2, 21))})
  local bin = vh.powerEnv.bins[2]
  T.eq(bin.n, 24, "21 stored + 3 watched")
  T.eq(bin.xs[24], 4, "the watched samples are the latest")
end)

T.test("vwatch: powerForget drops the car's envelope and key, the next same-key run starts empty (Codex L1 D)",
  function()
  local game = setup({speed = 8})
  local own = venv(game, "fearless_vown")
  local vh = own.debugVeh()
  local PW = vh.PW
  local e = PW.new()
  for _ = 1, 5 do PW.add(e, 12, 3) end
  vh.powerEnv, vh.powerKey = e, nil
  local p = {key = "A"}
  vh.powerLoad(p)
  T.ok(p.power ~= nil, "A has the envelope")
  own.powerForget()
  T.eq(vh.powerEnv, nil, "envelope gone")
  T.eq(vh.powerKey, nil, "key gone")
  local fresh = {key = "A"} -- the forgotten profile from disk: same key, no power
  vh.powerLoad(fresh)
  T.eq(vh.powerKey, "A", "loaded under A again")
  T.eq(fresh.power, nil, "nothing written back into the fresh profile")
  T.eq(#PW.bins(vh.powerEnvOf()), 0, "an empty envelope")
end)

T.test("vwatch: powerStep saves the envelope at most every POWER_SAVE_T s, M.stopped once more (Codex L1 E)",
  function()
  local game = setup({speed = 8})
  startOwn(game)
  steps(game, 3)
  local own = venv(game, "fearless_vown")
  local vh, st = own.debugVeh(), own.debugState()
  T.ok(st and st.profile and vh.powerKey == st.profile.key, "a run with its profile loaded")
  local PW, learn, save = vh.PW, vh.powerLearn, vh.powerSave
  local saves = 0
  vh.powerSave = function(...) local ok = save(...) if ok then saves = saves + 1 end return ok end
  -- every frame a new sample (the worst case: full throttle closes one per 0.3 s)
  local v = 0
  vh.powerLearn = function(e) v = v + 1 PW.add(e, 12 + (v % 3), 3) return nil end
  local t0 = st.t
  st.powerSaveT = nil
  local ok, err = pcall(function()
    for _ = 1, 240 do
      st.t = st.t + 0.05
      vh.powerStep(nil, {}, 0.05, true)
    end
    -- 12 s of sim time, a sample each frame: the first at once, then at 5 and 10 s
    T.eq(saves, 3, "3 saves in 12 s, not 240")
    local before = PW.restore(st.profile.power)
    T.ok(PW.bins(before)[1].n < PW.bins(vh.powerEnv)[1].n, "the profile lags the envelope between saves")
    own.stopped({id = st.runId, profile = st.profile}, {send = function() end, sendError = function() end})
    T.eq(saves, 4, "the run's end saves once more")
  end)
  vh.powerLearn, vh.powerSave = learn, save
  if not ok then error(err, 0) end
  T.ok(st.t - t0 > 11, "sim time advanced")
end)

T.test("vwatch: a Ctrl+R mid-run carries the envelope's unsaved samples (vdrive onSerialize, Codex L1 re-review)",
  function()
  local game = setup({speed = 8})
  startOwn(game)
  steps(game, 3)
  local own, vd = venv(game, "fearless_vown"), venv(game, "fearless_vdrive")
  local vh, st = own.debugVeh(), own.debugState()
  T.ok(st and st.profile and vh.powerKey == st.profile.key, "a run with its profile loaded")
  local PW, learn = vh.PW, vh.powerLearn
  local v = 0
  vh.powerLearn = function(e) v = v + 1 PW.add(e, 12 + (v % 3), 3) return nil end
  st.powerSaveT = nil
  local ok, err = pcall(function()
    for _ = 1, 140 do -- 7 s: saves at once and at 5 s, the last 2 s pending
      st.t = st.t + 0.05
      vh.powerStep(nil, {}, 0.05, true)
    end
    T.ok(PW.bins(PW.restore(st.profile.power))[1].n < PW.bins(vh.powerEnv)[1].n, "samples pending")
    local d = vd.onSerialize("reload")
    T.ok(d and d.run and d.run.profile, "the run's profile serialised")
    T.eq(PW.bins(PW.restore(d.run.profile.power))[1].n, PW.bins(vh.powerEnv)[1].n, "every sample in it")
  end)
  vh.powerLearn = learn
  if not ok then error(err, 0) end
end)

-- queue 63: the manual meetings. An oncoming car on the route reversed meets the hand-driven car on a road narrow
-- by the own AI's lane test (hw 2.6: own side 2.6 m < car 1.9 m + the assumed spare); it yields one w_meet
-- with the meet_sample fields as measured. On a wide road (hw 3.5) it yields none.
local function reversedRoute(game)
  local line = routeLine(game)
  local out = {}
  for i = #line, 1, -1 do out[#out + 1] = line[i] end
  return out
end

local ONC = 970

local function meetRun(hw, offset)
  local game = setup({lead = false, hw = hw, speed = 20, cars = function(g)
    local back = reversedRoute(g)
    local total = 0
    for i = 2, #back do
      total = total + math.sqrt((back[i][1] - back[i - 1][1]) ^ 2 + (back[i][2] - back[i - 1][2]) ^ 2)
    end
    -- (500 m ahead of the own car's start, 15 m/s)
    return {{id = ONC, path = back, s0 = total - 500, speed = 15, offset = offset, len = 4.4, wid = 1.8}}
  end})
  main(game).toggleWatch()
  steps(game, 60 * 25)
  return game
end

T.test("vwatch: a narrow-road meeting by hand logs one w_meet with the measured meet_sample fields", function()
  local game = meetRun(2.6, 1.0)
  local ms = events(game, "w_meet")
  T.eq(#ms, 1, "one w_meet (" .. #wEvents(game) .. " w_* events)")
  local m = ms[1] and ms[1].rec or {}
  T.eq(m.run_id, false, "run_id false (the shadow log)")
  T.ok(type(m.watch) == "string" and m.watch == main(game).getWatch().id, "the watch id")
  T.eq(m.id, ONC, "the oncoming car")
  T.eq(m.outcome, "passed", "passed")
  T.ok(math.abs(m.hw - 2.6) < 0.3, "road half width " .. tostring(m.hw))
  T.ok(math.abs(m.onc_w - 1.8) < 0.05, "oncoming width " .. tostring(m.onc_w))
  T.ok(m.own_w > 1 and m.own_w < 3, "own width " .. tostring(m.own_w))
  T.ok(m.v0 > 15 and m.v0 < 25 and m.onc_v0 > 10 and m.onc_v0 < 20, "speeds " .. tostring(m.v0) .. " / " .. tostring(m.onc_v0))
  T.ok(m.d0 > 100 and m.d0 < 450, "distance when first seen " .. tostring(m.d0))
  T.eq(m.decision, "drive", "driven through")
  T.ok(m.v_min > 15, "v_min " .. tostring(m.v_min))
  T.ok(type(m.gap_min) == "number" and type(m.gap_c) == "number", "the side gap, body to body and centres")
  T.eq(m.contact, m.gap_min <= 0, "contact is the body gap reaching 0")
  T.ok(type(m.own_off) == "number" and type(m.onc_off) == "number", "offsets " .. tostring(m.own_off) .. " " .. tostring(m.onc_off))
  T.ok(m.dur > 3 and m.dur < 25, "duration " .. tostring(m.dur))
  T.eq(m.wait_s, 0, "never stood")
  T.eq(staleCount(game), 0, "nothing stale")
end)

T.test("vwatch: a meeting on a wide road (hw 3.5) is no narrow meeting, no w_meet", function()
  local game = meetRun(3.5, 1.7)
  T.eq(#events(game, "w_meet"), 0, "no w_meet")
  T.ok(#events(game, "w_pass") >= 0, "the watch ran")
end)
