-- Top speed contracts of 0.3.4 (docs/v0.3.4-topspeed-plan.md 5, 8.1) on the
-- GE window chain with the real vehicle side: the fast fake car (FC.FAST)
-- on a long straight without the scan, plan.lim along the run, the
-- win_dump log event (plan 3.8), the car command's size for a 2.6 km window
-- and the stop when GE falls silent at top speed (plan 3.5, 8.2).
local T = require("testlib")
local FC = require("fake_car")
local W = require("fake_world")
local R = require("fake_rays")

local H = require("ge_drive")
local main, vown, geState, newGame, step, stepUntil, sentCmds, seqOf, events, trail, startOwn =
  H.main, H.vown, H.geState, H.newGame, H.step, H.stepUntil, H.sentCmds, H.seqOf, H.events, H.trail, H.startOwn

local abs, max = math.abs, math.max

local parsePts = H.parsePts

-- A win_dump record back to points (m): x, y, z cm, the first absolute.
local function undump(rec)
  local out, x, y, z = {}, 0, 0, 0
  for i = 1, rec.n do
    x, y, z = x + rec.x[i], y + rec.y[i], z + rec.z[i]
    out[i] = {x = x / 100, y = y / 100, z = z / 100, hw = rec.hw[i] >= 0 and rec.hw[i] / 10 or nil}
  end
  return out
end

T.test("win_dump: the 1st, 21st and 41st window of a run go to the log, not to the link", function()
  local game = newGame({segments = {{len = 3000}}})
  local linkEvents = {}
  rawset(game.genv, "fearless_link", {event = function(name) linkEvents[#linkEvents + 1] = name end})
  main(game).setObstacles(false, true)
  local from = #game.sent + 1
  startOwn(game)
  local p0 = #events(game, "path")
  T.ok(stepUntil(game, function(g) return #events(g, "path") - p0 >= 45 end, 60 * 40), "45 windows; " .. trail(game))
  local sets = sentCmds(game, "setPath", from)
  local dumps = events(game, "win_dump")
  T.eq(#dumps, 3, "three dumps in 45 windows")
  local bySeq = {}
  for _, s in ipairs(sets) do bySeq[seqOf(s.code)] = s.code end
  for j, d in ipairs(dumps) do
    T.eq(d.rec.seq, seqOf(sets[20 * (j - 1) + 1].code), "dump " .. j .. " is window " .. (20 * (j - 1) + 1))
    local want = parsePts(bySeq[d.rec.seq])
    T.ok(#want > 10, "window points parsed: " .. #want)
    T.eq(d.rec.n, #want, "point count")
    T.eq(#d.rec.x, #want, "x array has every point")
    T.eq(#d.rec.hw, #want, "hw array has every point")
    local got, worst = undump(d.rec), 0
    for i, p in ipairs(want) do
      local q = got[i]
      worst = max(worst, abs(q.x - p.x), abs(q.y - p.y), abs(q.z - p.z))
      T.ok(p.hw == nil and q.hw == nil or (p.hw and q.hw and abs(p.hw - q.hw) < 1e-9), "hw at " .. i)
    end
    T.ok(worst <= 0.01 + 1e-9, "points within 1 cm: " .. worst)
    T.eq(d.rec.run_id, main(game).getState().run_id, "carries the run")
  end
  for _, name in ipairs(linkEvents) do T.ok(name ~= "win_dump", "win_dump stays off the link") end
  T.ok(#linkEvents > 0, "other events reach the link")
  -- a new run counts again from its first window
  main(game).toggle()
  T.ok(stepUntil(game, function(g) return geState(g) == "manual" end, 60 * 60), "stopped; " .. trail(game))
  local d0 = #events(game, "win_dump")
  startOwn(game)
  local p1 = #events(game, "path")
  T.ok(stepUntil(game, function(g) return #events(g, "path") > p1 end, 120), "a window in the new run")
  T.eq(#events(game, "win_dump"), d0 + 1, "the new run's first window is dumped")
end)

-- DoD of docs/v0.3.4-topspeed-plan.md 8.2: the fast car, the scan off, a 6 km
-- straight on the 2.6 km window chain -> >= 95 % of its full-throttle top
-- (114.6 m/s, test_fake_car.lua): >= 108.9 m/s.
-- Measured (task 2): top 110.3 m/s, lateral error 0.000 m. Over 100 m/s only
-- the forward pass binds ("none": ~1 200 frames, the engine and drag limit
-- the car), never the window end (task 1 with 1.5 km windows: 90 "window"
-- frames and a 105.2 m/s cruise); the peak falls where the goal's braking
-- begins ("end").
local REF_TOP = 114.6 -- m/s: FC.FAST's full-throttle top (test_fake_car.lua)

T.test("top speed: FC.FAST on a 6 km straight without the scan reaches >= 95 % of its top on the line", function()
  local game = newGame({segments = {{len = 6000}}, car = FC.FAST})
  main(game).setObstacles(false, true)
  startOwn(game)
  local top, topLim, maxLat, accelLims, reached, cruise, goalSeen = 0, nil, 0, {}, false, {}, false
  stepUntil(game, function(g)
    local plan, v = vown(g) and vown(g).plan(), FC.speed(g.car)
    if plan and plan.mode == "drive" then
      if v > top then top, topLim = v, plan.lim end
      if plan.lat_err then maxLat = max(maxLat, abs(plan.lat_err)) end
      if v >= 95 then reached = true end
      if not reached and v > 1 then accelLims[tostring(plan.lim)] = (accelLims[tostring(plan.lim)] or 0) + 1 end
      goalSeen = goalSeen or plan.lim == "end"
      if v >= 100 and not goalSeen then cruise[tostring(plan.lim)] = (cruise[tostring(plan.lim)] or 0) + 1 end
    end
    return geState(g) == "parked" or geState(g) == "manual"
  end, 60 * 200)
  local function list(t)
    local out = {}
    for k, n in pairs(t) do out[#out + 1] = k .. " " .. n end
    table.sort(out)
    return out
  end
  local lims, over = list(accelLims), list(cruise)
  print(string.format("top speed: %.2f m/s (%.1f %% of %.1f), plan.lim at the top %s, max lateral error %.3f m,"
    .. " accelerating: %s; over 100 m/s: %s", top, top / REF_TOP * 100, REF_TOP, tostring(topLim), maxLat,
    table.concat(lims, ", "), table.concat(over, ", ")))
  T.eq(geState(game), "parked", "parked at the goal; " .. trail(game))
  T.ok(top >= 0.95 * REF_TOP, "top speed >= 95 % of the reference: " .. top)
  T.ok(maxLat < 1, "on the line: " .. maxLat)
  T.ok(accelLims.none and #lims == 1, "accelerating to 95 m/s: plan.lim none only: " .. table.concat(lims, ", "))
  T.ok(cruise.none and #over == 1, "over 100 m/s the window end never binds (none only): " .. table.concat(over, ", "))
  T.ok(topLim == "none" or topLim == "end", "at the top: none or the goal's braking: " .. tostring(topLim))
end)

-- The fast car already at speed (fake_car opts.speed) at (x, y) heading th.
local function fastCar(speed, extra)
  local car = {powerAccel = FC.FAST.powerAccel, drag = FC.FAST.drag, speed = speed}
  for k, v in pairs(extra or {}) do car[k] = v end
  return car
end

-- docs/v0.3.4-topspeed-plan.md 3.5: the car command (setPath, and start with
-- its first window) must stay within 24 kB. Worst case: a 2.6 km window at
-- the 600-point cap, coordinates of five digits and negative, z = -512 m and
-- two-digit half-widths: map nodes every 4.3 m, which thinning would drop, so
-- the GE's thinning is switched off to keep every one of them.
local CMD_LIMIT = 24576
local function bigCommands(thin, sides)
  local th = math.rad(225) -- south-west: x and y grow more negative
  local x0, y0, z0, ds = -15000.37, -15000.73, -512.34, 4.3
  local c, sn = math.cos(th), math.sin(th)
  local game = newGame({segments = {{len = 100}},
    car = fastCar(111, {x = x0, y = y0, heading = th, world = R.newWorld({ground = function() return z0 end})}),
    setup = function(g)
      local names = {}
      for i = 0, math.floor(9000 / ds) do
        local name = "big" .. i
        g.mapNodes[name] = {pos = W.vec3(x0 + c * ds * i, y0 + sn * ds * i, z0), radius = 10.25, links = {}}
        names[#names + 1] = name
        -- (sides: every node a junction of that many side roads, 40 m off)
        for k = 1, sides or 0 do
          local a = th + math.pi / 2 + (k - 1) * 2 * math.pi / ((sides or 0) + 1)
          local nm = name .. "s" .. k
          local q = g.mapNodes[name].pos
          g.mapNodes[nm] = {pos = W.vec3(q.x + math.cos(a) * 40.123, q.y + math.sin(a) * 40.123, z0), radius = 3.25,
            links = {}}
          local e = {drivability = 1, oneWay = false, inNode = name, outNode = nm}
          g.mapNodes[name].links[nm], g.mapNodes[nm].links[name] = e, e
        end
      end
      W.setGpsRoute(g, names)
    end})
  local WIN = game.genv.package.loaded["fearless/window"]
  local saved = WIN.FAR_SPACING
  if not thin then WIN.FAR_SPACING = {} end
  main(game).setObstacles(false, true)
  local from = #game.sent + 1
  startOwn(game)
  local p0 = #events(game, "path")
  stepUntil(game, function(g) return #events(g, "path") - p0 >= 4 end, 60 * 5)
  WIN.FAR_SPACING = saved
  local out = {}
  for _, name in ipairs({"start", "setPath"}) do
    local big, pts, code = 0, 0, nil
    for _, cmd in ipairs(sentCmds(game, name, from)) do
      if #cmd.code > big then big, pts, code = #cmd.code, #parsePts(cmd.code), cmd.code end
    end
    out[name] = {bytes = big, pts = pts, code = code}
  end
  local lens = 0
  for _, e in ipairs(events(game, "path")) do lens = max(lens, e.rec.len or 0) end
  for _, e in ipairs(events(game, "ai_start_sent")) do lens = max(lens, e.rec.len or 0) end
  return out, lens, geState(game)
end

T.test("window chain: the car command for a 600-point 2.6 km window stays within 24 kB", function()
  local real, realLen = bigCommands(true)
  local worst, worstLen, state = bigCommands(false)
  print(string.format("car command: thinned 2.6 km window (nodes every 4.3 m): start %d B / %d points, setPath %d B /"
    .. " %d points; worst case (no thinning): start %d B / %d points, setPath %d B / %d points, %.0f m (limit %d B)",
    real.start.bytes, real.start.pts, real.setPath.bytes, real.setPath.pts, worst.start.bytes, worst.start.pts,
    worst.setPath.bytes, worst.setPath.pts, worstLen, CMD_LIMIT))
  T.eq(state, "driving", "the run drives")
  T.ok(realLen >= 2600 and worstLen >= 2500, string.format("2.6 km windows: %.0f / %.0f m", realLen, worstLen))
  T.ok(real.setPath.pts < 600, "thinned: below the cap " .. real.setPath.pts)
  for _, name in ipairs({"start", "setPath"}) do
    T.eq(worst[name].pts, 600, name .. ": the worst case is at the point cap")
    T.ok(worst[name].bytes <= CMD_LIMIT, name .. " within 24 kB: " .. worst[name].bytes)
  end
end)

-- docs/v0.3.4-topspeed-plan.md 5, 8.2: GE falls silent at ~111 m/s with the
-- limit cap (the menu cap is gone: q103; was 0.5, the softest braking): the car must stop on the
-- last window it got, before its end, not drive off it.
T.test("window chain: GE silent at 111 m/s -> the car stops before the last window's end", function()
  local game = newGame({segments = {{len = 9000}}, car = fastCar(111)})
  main(game).setObstacles(false, true)
  startOwn(game)
  -- (q103: no menu cap any more; the car's own cap setter is still there) the softest braking, as before
  local ownSt = vown(game).debugState()
  ownSt.cap, ownSt.profDirty = 0.5, true
  stepUntil(game, function(g) return g.t > 4 end, 60 * 10)
  local v0 = FC.speed(game.car)
  local sets = sentCmds(game, "setPath")
  local last = parsePts(sets[#sets].code)
  local windowEnd = last[#last].y
  local ySilent = game.car.y
  W.clearGpsRoute(game)
  local from = #game.sent + 1
  local vMax = 0
  T.ok(stepUntil(game, function(g)
    vMax = max(vMax, FC.speed(g.car))
    return geState(g) == "parked" or geState(g) == "manual"
  end, 60 * 120), "stopped; " .. trail(game))
  local margin = windowEnd - game.car.y
  print(string.format("GE silent at %.1f m/s: stopped %.2f m before the last window's end (%.0f m ahead"
    .. " when GE fell silent)", v0, margin, windowEnd - ySilent))
  T.ok(v0 >= 108, "at top speed when GE fell silent: " .. v0)
  T.eq(#sentCmds(game, "setPath", from), 0, "no windows after the silence")
  T.eq(geState(game), "parked", "parked; " .. trail(game))
  local parked = nil
  for _, m in ipairs(game.msgs) do if m.kind == "parked" then parked = m end end
  T.ok(parked and parked.reason == "path_end", "parked path_end; " .. trail(game))
  T.ok(margin > 0 and margin < 30, string.format("stopped before the window end: car %.1f, end %.1f", game.car.y,
    windowEnd))
  T.ok(vMax <= v0 + 1, "no speed-up without windows: " .. vMax)
end)

-- The junctions literal's top-level entries of a car command: per entry
-- {i = index, legs = true when it carries legs}, in order.
local function junctionEntries(code)
  local jl = code and (code:match("junctions = (%b{})") or code:match(", (%b{})%) end$"))
  local out = {}
  if not jl then return out end
  local body, k = jl:sub(2, -2), 1
  while k <= #body do
    local ch = body:sub(k, k)
    if ch == "{" then
      local e = body:match("^%b{}", k)
      out[#out + 1] = {i = tonumber(e:match("^{(%d+)")), legs = true}
      k = k + #e
    elseif ch:match("%d") then
      local d = body:match("^%d+", k)
      out[#out + 1] = {i = tonumber(d), legs = false}
      k = k + #d
    else
      k = k + 1
    end
  end
  return out
end

-- stop-047 P-M1: a dense junction network (every node of the 2.6 km window
-- a junction of three side roads) doubled the start command to 34 kB with
-- the junctions' legs. The command stays within 24 kB: every junction listed,
-- the legs on the nearest ones along the window (all of them up to where the
-- budget ends, none after).
T.test("window chain: in a dense junction network the car command keeps within 24 kB, legs on the nearest junctions",
  function()
  local cmds, len, state = bigCommands(true, 3)
  T.eq(state, "driving", "the run drives")
  T.ok(len >= 2600, string.format("a 2.6 km window: %.0f m", len))
  for _, name in ipairs({"start", "setPath"}) do
    local c = cmds[name]
    local es = junctionEntries(c.code)
    local nLegs, firstPlain, gap = 0, nil, false
    -- (one entry per junction point; the merged ones carry several entries of one index)
    local byI, order = {}, {}
    for _, e in ipairs(es) do
      if byI[e.i] == nil then order[#order + 1] = e.i end
      byI[e.i] = byI[e.i] or e.legs
    end
    for _, i in ipairs(order) do
      if byI[i] then
        nLegs = nLegs + 1
        if firstPlain then gap = true end
      elseif not firstPlain and i > 2 then
        firstPlain = i
      end
    end
    print(string.format("car command, dense junctions: %s %d B, %d points, %d junction points, %d with legs (first "
      .. "without at point %s)", name, c.bytes, c.pts, #order, nLegs, tostring(firstPlain)))
    T.ok(c.bytes <= CMD_LIMIT, name .. " within 24 kB: " .. c.bytes)
    T.ok(#order >= 100, name .. ": the junctions listed: " .. #order)
    T.ok(nLegs >= 50, name .. ": the nearest junctions carry legs: " .. nLegs)
    T.ok(byI[order[1]] == true or order[1] <= 2, name .. ": the first junction ahead carries legs")
    T.ok(not gap, name .. ": no legs beyond the first junction without them")
  end
end)
