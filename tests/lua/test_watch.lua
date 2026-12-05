-- fearless/watch (0.4.4 P5a, the shadow log of manual driving): the "would
-- try" pass verdict, pure. The road and traffic as test_pass: a straight road
-- along +x (lat > 0 = right = y < 0), the own car's rear axle at x = 0 (s 50)
-- in the right lane, the traffic state built with fearless/traffic as
-- fearless_vtraffic does.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local W = env.require("fearless/watch")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local SP = env.require("fearless/speed")
local STY = env.require("fearless/style")
local RS = env.require("fearless/reserve")
local abs = math.abs

local STYLE = STY.fearless
local DIMS = {front = 3.7, rear = 0.9, halfWidth = 0.925}
local S0 = 50

local function centre(lanes, hw)
  local out = {}
  for x = -50, 800, 5 do out[#out + 1] = {x = x, y = 0, z = 0, hw = hw, lf = lanes and lanes[1], lb = lanes and lanes[2]} end
  return out
end

local function road(lanes, hw)
  local nodes = centre(nil, hw)
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = 0, hw, lanes and lanes[1], lanes and lanes[2] end
  path.laneKnown = lanes ~= nil
  return path
end

local ROAD = road({1, 1}, 3.5)
local CENTRE = centre({1, 1}, 3.5)

local function ego(v, lat) return {s = S0, v = v, dims = DIMS, lat = lat or 1.75} end

local function wish(path, v0, vMax)
  return SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = vMax, v0 = v0,
    sStart = S0})
end

local function car(id, x, y, vx, wid)
  local hx = vx < 0 and -1 or 1
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = 0, z = 0}, dir = {x = hx, y = 0, z = 0},
    len = 4.5, wid = wid or 1.9, parked = false, damage = 0}
end

local function traffic(list, cen, egoY)
  local S = TR.new(STYLE)
  local prior = {}
  for i, c in ipairs(list) do
    prior[i] = setmetatable({pos = {x = c.pos.x - c.vel.x * 0.1, y = c.pos.y, z = 0}}, {__index = c})
  end
  TR.track(S, prior, -0.1)
  TR.track(S, list, 0)
  TR.project(S, cen or CENTRE, {x = 1.4, y = egoY or -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

local function verdict(list, o)
  o = o or {}
  local path = o.path or ROAD
  local S = traffic(list, o.centre, o.egoY)
  return W.verdict(S, path, wish(path, o.v or 15, o.vMax or 25), ego(o.v or 15, o.lat), o.style or STYLE, 0,
    {rhd = false, hwCar = o.hwCar or 3.5, sight = o.sight, picAge = o.picAge or 0, stopA = o.stopA,
      lineProf = function(line) return wish(line, o.v or 15, o.vMax or 25) end}), S
end

-- the verdict with its slack searched in full (no budget: the reference)
local function verdictSlack(list, o)
  local v, S = verdict(list, o)
  if v.slackOf then v.slack = v.slackOf(nil, 100) end
  return v, S
end

T.test("watch: a slow lead, the road clear and seen far enough -> pass", function()
  local v = verdict({car(1, 25, -1.75, 15)}, {sight = 600})
  T.eq(v.verdict, "pass", "would try: " .. tostring(v.verdict))
  T.eq(v.id, 1, "the lead")
  T.eq(v.mode, "oncoming", "a two-way road")
  T.eq(v.by, "seen", "the sight seen")
  T.ok(v.need and v.need < 600, "need " .. tostring(v.need))
  T.ok(v.dPass and v.dPass > 0 and v.tPass and v.tPass > 0, "dPass / tPass")
  T.near(v.vL, 15, 1e-6, "vL")
end)

T.test("watch: short sight -> sight, with the sight and the need", function()
  -- (the picture too old for the tracking's trust: the sight alone decides)
  local v = verdict({car(1, 25, -1.75, 15)}, {sight = 60, picAge = 99})
  T.eq(v.verdict, "sight", "held for the sight: " .. tostring(v.verdict))
  T.ok(v.need and v.need > 60, "need beyond the sight " .. tostring(v.need))
  T.eq(v.by, nil, "neither seen nor trusted")
end)

-- 0.4.5 PC 3: the shadow verdict follows the live bold sight (fearless/reserve sightOk "bold", the start's margin)
T.test("watch: the sight between the bold floor and needSpawn, nothing oncoming -> pass (bold); refused when a car "
  .. "is tracked within the need or the picture is stale", function()
  local full = verdict({car(1, 25, -1.75, 15)}, {sight = 600})
  local H = RS.SIGHT_HYST
  local sight = full.needSpawn + H - 5
  local v = verdict({car(1, 25, -1.75, 15)}, {sight = sight})
  io.write(string.format("watch: bold: sight %.1f, need %.1f, needSpawn %.1f, floor %s, hardMin %s, boldDiv %s -> %s "
    .. "by %s\n", sight, full.need, full.needSpawn, tostring(v.floor), tostring(v.hardMin), tostring(v.boldDiv),
    tostring(v.verdict), tostring(v.by)))
  T.eq(v.verdict, "pass", "would try: " .. tostring(v.verdict))
  T.eq(v.by, "bold", "on the bold sight")
  T.eq(v.bold, true, "bold logged")
  T.ok(v.floor and abs(v.floor - RS.boldFloor(v.needSpawn, STYLE)) < 1e-6
    and v.floor <= v.needSpawn - STYLE.boldSightSlack + 1e-6, "floor = reserve boldFloor (0.4.8 N1: at most needSpawn "
    .. "- slack, 0.1 x needSpawn when less)")
  T.ok(v.hardMin and v.hardMin + H <= sight and v.boldDiv and v.boldDiv + H < sight, "over the hard minimum")
  T.eq(full.bold, nil, "seen in full: no bold fields")
  -- the same sight as the live passSightStart would judge it (one function)
  T.eq(RS.sightOk(sight, v.need, v.needSpawn, STYLE, {picAge = 0, margin = H,
    bold = {free = true, min = v.hardMin, div = v.boldDiv}}), "bold", "fearless/reserve sightOk the same")
  -- a car tracked within the need (oncoming, slow, beyond the reservation's reach): bold (0.4.7 pass-047, "Rohkea
  -- ohitus kaikkialle": the reservation and validate judge it; 0.4.6 held "sight")
  local onc = verdict({car(1, 25, -1.75, 15), car(7, full.need - 20, 1.75, -3)}, {sight = sight})
  T.eq(onc.verdict, "pass", "an oncoming car within the need the reservation clears: " .. tostring(onc.verdict))
  T.eq(onc.by, "bold", "bold")
  -- a crossing car on the road within the need still holds it (not swept as coming our way along the road)
  local cr = {id = 8, pos = {x = full.need - 20, y = 1.75, z = 0}, vel = {x = 0, y = 3, z = 0}, dir = {x = 0, y = 1,
    z = 0}, len = 4.5, wid = 1.9, parked = false, damage = 0}
  local cross = verdict({car(1, 25, -1.75, 15), cr}, {sight = sight})
  T.eq(cross.verdict, "sight", "a crossing car within the need: held \"sight\" " .. tostring(cross.verdict))
  local stale = verdict({car(1, 25, -1.75, 15)}, {sight = sight, picAge = RS.PIC_AGE + 0.1})
  T.eq(stale.verdict, "sight", "a stale picture: " .. tostring(stale.verdict))
  -- (0.4.8 N1: the floor reserve boldFloor, 0.1 x needSpawn here; was needSpawn - boldSightSlack)
  local low = verdict({car(1, 25, -1.75, 15)}, {sight = RS.boldFloor(full.needSpawn, STYLE) + H - 1})
  T.eq(low.verdict, "sight", "under the floor + margin: " .. tostring(low.verdict))
  -- (0.4.8 fix I) a refused bold sight names its failing condition, with the floor, hard minimum and divider
  T.eq(cross.boldWhy, "free", "the crossing car: boldWhy free")
  T.eq(stale.boldWhy, "pic", "the stale picture: boldWhy pic")
  -- (far under the floor, the first condition that fails; on a 40 m slack: at fearless 160 the plan's floor here
  -- lies under the hard minimum, which then holds it; 0.4.8 N1: the share of needSpawn off, boldSightShare 1)
  local S40 = setmetatable({boldSightSlack = 40, boldSightShare = 1}, {__index = STYLE})
  local under = verdict({car(1, 25, -1.75, 15)}, {sight = 20, style = S40})
  T.eq(under.verdict, "sight", "under the floor: held")
  T.eq(under.boldWhy, "floor", "under the floor: boldWhy floor")
  T.ok(under.floor and abs(under.floor - (under.needSpawn - 40)) < 1e-6 and under.hardMin
    and under.boldDiv, "its floor, hardMin and boldDiv")
  T.eq(under.bold, nil, "not bold")
  T.ok(low.boldWhy == "floor" or low.boldWhy == "hardMin", "low: " .. tostring(low.boldWhy))
  T.eq(v.boldWhy, nil, "a bold verdict: no boldWhy")
  T.eq(full.boldWhy, nil, "seen: no boldWhy")
  T.eq(verdict({car(1, 25, -1.75, 15)}, {sight = nil}).verdict, "sight", "an unknown sight")
end)

-- 0.4.5 PC fix 4 (Codex on a83173f): the shadow judged at BOLD_A where live brakes at min(stopCap, BOLD_A); with
-- the live stopCap 1.8 m/s^2 (opts.stopA, fearless_vwatch passes fearless_vown stopCap) the hard minimum grows
-- past the sight: "sight", as live, where BOLD_A gave pass / bold.
T.test("watch: opts.stopA (the live stopCap) 1.8 m/s^2 -> the bold sight's hard minimum past the sight: \"sight\"",
  function()
  -- (at 25 m/s: 1.8 m/s^2 stops in 174 m, the hard minimum ~190 m)
  -- (on 0.4.6's 100 m slack: at 0.4.8 fix I's 160 the floor + margin lies under the hard minimum at BOLD_A, so this
  -- sight would not be bold at BOLD_A either; the case is the hard minimum's braking, not the floor)
  local lead = car(1, 40, -1.75, 15)
  local o = {v = 25, vMax = 25, style = setmetatable({boldSightSlack = 100}, {__index = STYLE})}
  local full = verdict({lead}, setmetatable({sight = 600}, {__index = o}))
  local sight = full.needSpawn - 100 + RS.SIGHT_HYST + 1
  local strong = verdict({lead}, setmetatable({sight = sight}, {__index = o}))
  local weak = verdict({lead}, setmetatable({sight = sight, stopA = 1.8}, {__index = o}))
  local hW = weak.hardMin
  io.write(string.format("watch: stopA: sight %.1f (needSpawn %.1f): BOLD_A -> %s by %s (hardMin %s); 1.8 -> %s by "
    .. "%s\n", sight, full.needSpawn, strong.verdict, tostring(strong.by), tostring(strong.hardMin), weak.verdict,
    tostring(weak.by)))
  T.eq(strong.by, "bold", "at BOLD_A: bold")
  T.eq(weak.verdict, "sight", "at stopCap 1.8: held \"sight\"")
  T.eq(weak.by, nil, "not bold")
  -- (0.4.8 fix I: the refused bold sight logs the hard minimum that holds it, boldWhy)
  T.eq(weak.bold, nil, "no bold")
  T.eq(weak.boldWhy, "hardMin", "boldWhy hardMin")
  T.ok(hW and hW + RS.SIGHT_HYST > sight, "its hard minimum + margin past the sight: " .. tostring(hW))
end)

-- 0.4.5 PC fix 3 (Codex on a83173f): a slow oncoming car 0.25 m beyond the need at the start was 0.05 m inside it
-- 0.1 s later, the start's bold -> the committed round's nil. The start's oncFree counts over need + SIGHT_HYST
-- as its sight (fearless_vown passBold's margin): a car between the need and need + SIGHT_HYST refuses the bold
-- start; one beyond it does not. (0.4.7 pass-047: an oncoming car no longer counts in oncFree, so the margin is
-- checked on a crossing car, which still does: one on the road moving off sideways at 3 m/s)
T.test("watch: a crossing car 0.25 m beyond the need -> no bold start; beyond need + SIGHT_HYST -> bold",
  function()
  local function crossing(x)
    return {id = 7, pos = {x = x, y = 1.75, z = 0}, vel = {x = 0, y = 3, z = 0}, dir = {x = 0, y = 1, z = 0},
      len = 4.5, wid = 1.9, parked = false, damage = 0}
  end
  local lead = car(1, 25, -1.75, 15)
  local full = verdict({lead}, {sight = 600})
  local hold = verdict({lead}, {sight = nil})
  local H = RS.SIGHT_HYST
  local sight = full.needSpawn + H - 5
  -- (the tracker's ds of the oncoming car at x: its offset from x)
  local T7 = traffic({lead, crossing(400)}).tracks[7]
  T.eq(T7.class, "crossing")
  local off = 400 - T7.ds
  local need = math.max(full.need, hold.need)
  local near = verdict({lead, crossing(need + 0.25 + off)}, {sight = sight})
  local far = verdict({lead, crossing(need + H + 1 + off)}, {sight = sight})
  io.write(string.format("watch: oncFree margin: need %.1f (plan %.1f), sight %.1f: +0.25 m -> %s by %s, "
    .. "+%.0f m -> %s by %s\n", full.need, hold.need, sight, near.verdict, tostring(near.by), H + 1, far.verdict,
    tostring(far.by)))
  T.eq(near.verdict, "sight", "0.25 m beyond the need: held \"sight\"")
  T.eq(near.by, nil, "not bold")
  T.eq(far.verdict, "pass", "beyond need + SIGHT_HYST: would try")
  T.eq(far.by, "bold", "on the bold sight")
end)

T.test("watch: an oncoming car within the pass's reach -> oncoming + its id", function()
  local v = verdict({car(1, 25, -1.75, 15), car(7, 260, 1.75, -20)}, {sight = 600})
  T.eq(v.verdict, "oncoming", "the reservation refused: " .. tostring(v.verdict))
  T.eq(v.onc, 7, "the oncoming car")
end)

T.test("watch: no lead -> lead; a lead beyond passReach is none", function()
  T.eq(verdict({}, {sight = 600}).verdict, "lead", "an empty road")
  T.eq(verdict({car(9, 300, 1.75, -20)}, {sight = 600}).verdict, "lead", "only an oncoming car")
  local S = traffic({car(1, 25, -1.75, 15)})
  T.eq(W.lead(S, {passReach = 10}), nil, "beyond the reach")
  T.eq(W.lead(S, STYLE).id, 1, "within it")
end)

T.test("watch: plan skips - gain and horizon", function()
  local g = verdict({car(1, 25, -1.75, 24)}, {sight = 600, v = 24})
  T.eq(g.verdict, "gain", "no gain on a 24 m/s lead with a 25 m/s wish: " .. tostring(g.verdict))
  T.ok(g.vWish and g.vL, "the gain's speeds")
  local short = setmetatable({passReach = 100}, {__index = STYLE})
  local h = verdict({car(1, 25, -1.75, 15)}, {sight = 600, style = short})
  T.eq(h.verdict, "horizon", "a long pass beyond the reach: " .. tostring(h.verdict))
  T.ok(h.sub ~= nil, "the horizon's branch " .. tostring(h.sub))
  -- (0.4.7 pass-047 5: the "sret" branch carries the return's distance dRet and its bound passReach)
  io.write(string.format("watch: horizon %s dRet %s bound %s\n", tostring(h.sub), tostring(h.dRet), tostring(h.bound)))
  T.eq(h.sub, "sret", "the return beyond passReach 100")
  T.ok(h.dRet and h.dRet > 100 and h.bound == 100, string.format("dRet %s > bound %s", tostring(h.dRet),
    tostring(h.bound)))
end)

T.test("watch: lanes unknown - the passing side must fit (fearless/pass fits)", function()
  local narrow, cen = road(nil, 2.6), centre(nil, 2.6)
  local v = verdict({car(1, 25, -0.3, 13, 2.0)}, {sight = 600, path = narrow, centre = cen, egoY = -1.3, lat = 1.3,
    hwCar = 2.6, v = 13})
  T.eq(v.verdict, "fit", "a 5.2 m road with a 2 m lead: " .. tostring(v.verdict))
  T.ok(v.fit and v.fit.need and v.fit.room and v.fit.room < v.fit.need, "room < need")
  local wide, cw = road(nil, 5), centre(nil, 5)
  local v2 = verdict({car(1, 25, -1.75, 15)}, {sight = 600, path = wide, centre = cw, hwCar = 5})
  T.ok(v2.verdict ~= "fit", "a 10 m road fits: " .. tostring(v2.verdict))
end)

T.test("watch: path - the window's flat array, its lanes and junctions; across the divider", function()
  local flat = {}
  for x = 0, 300, 10 do
    for _, n in ipairs({x, 0, 0, 3.5}) do flat[#flat + 1] = n end
  end
  local path = W.path(flat, nil, false, {11})
  T.ok(path and path.length > 290, "built")
  T.eq(path.laneKnown, false, "no lane counts")
  T.eq(#path.srcPts, 31, "the raw points kept (vtraffic's centre)")
  local marked = 0
  for _, p in ipairs(path.pts) do if p.junction then marked = marked + 1 end end
  T.ok(marked > 0, "samples near the junction point marked")
  T.eq(W.path({0, 0, 0, 3}, nil, false, nil), nil, "one point: no path")
  -- right-hand traffic, no lane data: the divider at the centre; the own body right of it
  local div, m = W.across(ROAD, S0, 1.75, 0.925, false)
  T.near(div, 0, 1e-9, "divider at the centre")
  T.ok(m > 0, "own side " .. m)
  local _, m2 = W.across(ROAD, S0, -1.75, 0.925, false)
  T.ok(m2 < 0, "across " .. m2)
  local _, m3 = W.across(ROAD, S0, -1.75, 0.925, true)
  T.ok(m3 > 0, "left-hand traffic: the left lane is the own one " .. m3)
end)

T.test("watch: wish - the default grip's profile from the car's speed", function()
  local prof = W.wish(ROAD, S0, 15, nil, nil, STYLE.gripShare)
  T.ok(prof and prof.v, "a profile")
  T.near(SP.at(ROAD, prof, S0), 15, 0.5, "starts at the car's speed")
  T.ok(SP.at(ROAD, prof, S0 + 150) > 20, "accelerates on the straight")
end)

-- The acceptance on the stand-in pass line from the car (0.4.4 P8, shadow drive 2's
-- crash: 39 m/s behind a 13 m/s lead, the oncoming car past the own car only ~0.1-0.2 s
-- before the catch-up point, "pass" on a check from sIn alone)
local function fast(list, v, vMax)
  return verdictSlack(list, {sight = 600, v = v or 39, vMax = vMax or 40})
end

T.test("watch: the crash case - the line is out before the catch-up point -> oncoming, a negative slack", function()
  local v = fast({car(1, 53, -1.75, 13), car(7, 75, 1.75, -11.7)})
  T.eq(v.verdict, "oncoming", "the live AI would not pull out: " .. tostring(v.verdict))
  T.eq(v.onc, 7, "the oncoming car")
  T.ok(v.slack and v.slack < 0, "failed by " .. tostring(v.slack))
  -- the line crosses the divider well before sIn (the old check's start)
  local S = traffic({car(1, 53, -1.75, 13)})
  local PSm = env.require("fearless/pass")
  local plan = PSm.plan(S, ROAD, wish(ROAD, 39, 40), ego(39), STYLE, {id = 1, now = 0, rhd = false})
  local line = W.passLine(ROAD, plan, ego(39), false)
  local RSm = env.require("fearless/reserve")
  local s0 = RSm.interval(line, {halfWidth = DIMS.halfWidth}, {from = S0, to = plan.sRet + 10, at = plan.sIn})
  T.ok(s0 and s0 < plan.sIn - 20, "the divider crossed at " .. tostring(s0) .. " before sIn " .. plan.sIn)
end)

T.test("watch: the fast pass with a clear oncoming lane -> pass, no slack", function()
  local v = fast({car(1, 53, -1.75, 13)})
  T.eq(v.verdict, "pass", "clear: " .. tostring(v.verdict))
  T.eq(v.slack, nil, "no oncoming car: no slack")
  T.ok(v.dDiv and v.dDiv > 0, "the divider's crossing ahead of the front " .. tostring(v.dDiv))
end)

-- (0.4.7, reserveTail 1 -> 0.5 s: the oncoming cars 10 m nearer than 0.4.6's, 0.5 s at 20 m/s, keep its slacks;
-- at x 440 the slack now reaches SLACK_MAX)
T.test("watch: a comfortable margin -> pass with a positive slack; nearer -> oncoming", function()
  local v = verdictSlack({car(1, 25, -1.75, 13), car(7, 430, 1.75, -20)}, {sight = 600})
  T.eq(v.verdict, "pass", "the oncoming car meets after the pass: " .. tostring(v.verdict))
  T.ok(v.slack and v.slack > 1 and v.slack <= W.SLACK_MAX, "slack " .. tostring(v.slack))
  -- 80 m nearer at 20 m/s: the slack 4 s smaller, still a pass for the reservation
  local v2 = verdictSlack({car(1, 25, -1.75, 13), car(7, 350, 1.75, -20)}, {sight = 600})
  T.near(v.slack - v2.slack, 4, 0.1, "the slack in s of the oncoming car's arrival")
  local v3 = verdictSlack({car(1, 25, -1.75, 13), car(7, 230, 1.75, -20)}, {sight = 600})
  T.eq(v3.verdict, "oncoming", "near: " .. tostring(v3.verdict))
  T.ok(v3.slack < 0, "failed by " .. tostring(v3.slack))
end)

-- (0.4.7 pass-047, passDividerT 0.3 -> 0.15 s: the lead 20 m ahead, the crossing ~0.09 s ahead; 0.4.6's 25 m, ~0.25
-- s, now goes)
T.test("watch: closing fast with the divider near -> divider (passAccept's wait)", function()
  local v = verdict({car(1, 20, -1.75, 8)}, {sight = 600})
  T.eq(v.verdict, "divider", "15 m/s on an 8 m/s lead: " .. tostring(v.verdict))
  T.ok(v.dDiv < 15 * STYLE.passDividerT, "the crossing " .. tostring(v.dDiv))
end)

-- 0.4.7 pass-047 item 4 (d3 section 3: the customer's clean passes B and J held only by the divider gate, B at dDiv
-- 11.2 m at 38 m/s = 0.29 s): passDividerT 0.3 -> 0.15 s. The crossing 0.25 s ahead goes; under 0.15 s it waits
-- (the abort of a lead speeding up still has that long before the divider; after it the locked choice's).
T.test("watch: closing fast, the divider 0.25 s ahead -> pass at passDividerT 0.15 (0.3: divider)", function()
  T.eq(STYLE.passDividerT, 0.15, "fearless passDividerT")
  local v = verdict({car(1, 25, -1.75, 8)}, {sight = 600})
  T.ok(v.dDiv > 15 * 0.15 and v.dDiv < 15 * 0.3, "the crossing ~0.25 s ahead: " .. tostring(v.dDiv))
  T.eq(v.verdict, "pass", "goes: " .. tostring(v.verdict))
  local old = verdict({car(1, 25, -1.75, 8)}, {sight = 600, style = setmetatable({passDividerT = 0.3},
    {__index = STYLE})})
  T.eq(old.verdict, "divider", "(at 0.4.6's 0.3 s: divider)")
end)

T.test("watch: wish on a loose surface plans less grip than on asphalt on the same bend", function()
  -- a straight, then a 120 m radius bend
  local nodes = {}
  for x = -50, 100, 5 do nodes[#nodes + 1] = {x = x, y = 0, z = 0, hw = 3.5} end
  for a = 5, 120, 5 do
    local r = math.rad(a)
    nodes[#nodes + 1] = {x = 100 + 120 * math.sin(r), y = -120 + 120 * math.cos(r), z = 0, hw = 3.5}
  end
  local bend = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  local sB = 150 + 120 * math.rad(30)
  -- (0.4.8 N3: the wish takes the racing share on a loose surface, 0.8 of its own mu * g; gravel at the fake
  -- GRAVEL's mu 0.55 plans 0.44 g against asphalt's 0.7 (N5: RACE_PAVED); at the same mu gravel's racing share
  -- is the higher one)
  local asph, la = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare, {"ASPHALT"}, 1)
  local loose, ll = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare, {"GRAVEL"}, 0.55)
  local mixed, lm = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare, {"ASPHALT", "GRAVEL"}, 0.8)
  local asph8 = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare, {"ASPHALT"}, 0.8)
  local loose8 = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare, {"GRAVEL"}, 0.8)
  local vA, vL, vM = SP.at(bend, asph, sB), SP.at(bend, loose, sB), SP.at(bend, mixed, sB)
  local vA8, vL8 = SP.at(bend, asph8, sB), SP.at(bend, loose8, sB)
  T.ok(vL < vA - 0.5, "gravel " .. vL .. " under asphalt " .. vA)
  T.ok(vM < vA, "mixed contact at mu 0.8: the game's mu " .. vM)
  -- (0.4.8 N3 fix) mixed contact: the racing share per surface before the minimum, the limiting asphalt stays
  -- limiting (not gravel's racing uplift)
  T.ok(math.abs(vM - vA8) < 1e-9, "mixed at mu 0.8: asphalt's limit " .. vM .. " = " .. vA8)
  T.ok(vM < vL8, "mixed: under gravel's racing share at the same mu " .. vL8)
  T.eq(la.surf, "ASPHALT", "the asphalt limit's surface")
  T.eq(ll.surf, "GRAVEL", "the gravel limit's surface")
  T.eq(lm.surf, "ASPHALT", "mixed: the lowest racing limit (asphalt's)")
  T.ok(ll.grip < la.grip, "grip " .. ll.grip .. " < " .. la.grip)
  local _, l0 = W.wish(bend, S0, 25, nil, nil, STYLE.gripShare)
  T.eq(l0.surf, nil, "no contact known: the default")
  -- (0.4.8 N5) no racing share without a known surface: the default keeps the ordinary share (the prior on),
  -- under asphalt's racing share
  local GRIPW = env.require("fearless/grip")
  local d0 = GRIPW.limit(nil, nil, "lat", 25, 1, STYLE.gripShare)
  T.near(l0.grip, d0.fp * (d0.k / GRIPW.K0), 1e-9, "the default: the ordinary share (the prior on)")
  T.ok(l0.grip < la.grip, "the default " .. l0.grip .. " under asphalt's racing " .. la.grip)
end)

T.test("watch: the slack's search - a few checks a call, refined from the last call's state", function()
  local RSm = env.require("fearless/reserve")
  local n, orig = 0, RSm.check
  local function counted(fn)
    n = 0
    RSm.check = function(...) n = n + 1 return orig(...) end
    local ok, a, b = pcall(fn)
    RSm.check = orig
    assert(ok, a)
    return a, b
  end
  for _, x in ipairs({430, 230}) do -- (0.4.7: 0.4.6's 440 / 240, 10 m nearer for the 0.5 s shorter tail)
    local v = verdict({car(1, 25, -1.75, 13), car(7, x, 1.75, -20)}, {sight = 600})
    T.eq(v.slack, nil, "not computed with the verdict")
    T.ok(type(v.slackOf) == "function", "its search handed back")
    local ref = v.slackOf(nil, 100)
    local s, state, calls = nil, nil, 0
    for _ = 1, 12 do
      s, state = counted(function() return v.slackOf(state) end)
      T.ok(n <= W.SLACK_CHECKS, "checks a call " .. n)
      calls = calls + 1
      if math.abs(s - ref) <= W.SLACK_RES then break end
    end
    T.near(s, ref, W.SLACK_RES, "refined to the full search's " .. ref .. " in " .. calls .. " calls")
    T.ok((s > 0) == (ref > 0), "the sign")
    -- settled: a further call's state stays within the resolution at the budget
    local s2 = counted(function() return v.slackOf(state) end)
    T.near(s2, ref, W.SLACK_RES, "settled " .. s2)
  end
  local clear = verdict({car(1, 53, -1.75, 13)}, {sight = 600, v = 39, vMax = 40})
  T.eq(clear.verdict, "pass", "clear")
  T.eq(clear.slackOf and clear.slackOf() or nil, nil, "no oncoming car: no slack")
end)

-- 0.4.7 pass-047 4 (diag 3): the shadow's wish takes the live pass's acceleration (fearless_vown passAccel, the
-- car's measured envelope): the 16:05:07 geometry (own 13.1 m/s, the lead 24 m ahead at 10.8, gravel grip 0.456:
-- the grip estimate 2.55 m/s^2) with a measured 4 m/s^2 -> tOut and the need shrink; an accel that keeps today's
-- value (nothing measured) -> today's numbers exactly.
local NARROW, NARROW_C = road({1, 1}, 2.8), centre({1, 1}, 2.8)
local function gravelVerdict(list, accel, v0, narrow)
  local MU = 0.456
  local path = narrow and NARROW or ROAD
  local prof = W.wish(path, S0, v0 or 13.1, nil, nil, nil, nil, MU, accel)
  return W.verdict(traffic(list, narrow and NARROW_C, narrow and -1.4), path, prof, ego(v0 or 13.1, narrow and 1.4),
    STYLE, 0, {rhd = false, hwCar = narrow and 2.8 or 3.5, sight = 600, picAge = 0, grip = {mu = MU, accel = accel}})
end

T.test("watch: the wish's pass acceleration (accel, the live passAccel) - a measured 4 m/s^2 shrinks tOut and the "
  .. "need, none keeps today's", function()
  local lead = {car(1, 1.4 + 24, -1.75, 10.8)}
  local today = gravelVerdict(lead, nil)
  local same = gravelVerdict(lead, function(_, a) return a end)
  local four = gravelVerdict(lead, function(_, a) return math.max(a, 4) end)
  local function np(v) return type(v.np) == "table" and v.np or {} end
  io.write(string.format("watch: 16:05:07 geometry: today need %.1f needSpawn %.1f tOut %.2f tPass %.2f; 4 m/s^2 "
    .. "need %.1f needSpawn %.1f tOut %.2f tPass %.2f\n", today.need, today.needSpawn, np(today).tOut, today.tPass,
    four.need, four.needSpawn, np(four).tOut, four.tPass))
  T.near(same.need, today.need, 1e-9, "no envelope: today's need")
  T.near(np(same).tOut, np(today).tOut, 1e-9, "no envelope: today's tOut")
  T.ok(np(four).tOut < np(today).tOut - 0.5, "tOut " .. tostring(np(four).tOut) .. " < " .. tostring(np(today).tOut))
  T.ok(four.need < today.need - 10, "need " .. tostring(four.need) .. " < " .. tostring(today.need))
  T.ok(four.needSpawn < today.needSpawn - 10, "needSpawn " .. tostring(four.needSpawn))
  T.ok(four.tPass < today.tPass, "tPass")
end)

-- 0.4.7 pass-047 4 (diag 5, shadow only): the stand-in line from the human's late, close start (#2: 18 m/s, the
-- lead 14 m ahead) runs through the passed lead; the AI never starts there (its evader's line keeps passSideGap),
-- so the shadow's validate does not sweep the passed cars: the lead is never its own "validate" car.
T.test("watch: a late, close start behind the lead -> the passed lead is not validate's car", function()
  -- (the 5.6 m gravel road of the 16:03 log, the luxsedan's 1.97 m: own 13.1 m/s 24 m behind, and late, close
  -- starts at 18 m/s)
  for _, c in ipairs({{24, 13.1, 10.8}, {14, 18, 11}, {11, 18, 11}, {7, 14, 11}}) do
    local v = gravelVerdict({car(1, 1.4 + c[1], -1.4, c[3], 1.97)}, nil, c[2], true)
    T.ok(not (v.verdict == "validate" and v.onc == 1), string.format("lead %d m ahead at own %.1f: %s onc %s vt %s",
      c[1], c[2], tostring(v.verdict), tostring(v.onc), tostring(v.vt)))
  end
  -- an oncoming car is still validate's / the reservation's
  local v = gravelVerdict({car(1, 1.4 + 14, -1.75, 11), car(2, 120, 1.75, -20)}, nil, 18)
  T.ok(v.verdict ~= "pass", "an oncoming car near: " .. tostring(v.verdict))
end)
