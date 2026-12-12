-- fearless/reserve (docs/v0.4-traffic-plan.md 5, 10.4, 10.9): the oncoming
-- lane's reservation interval, its swept check against the tracked cars,
-- the sight it needs and the sight scan, pure: a straight road along +x (one
-- lane each way, hw 3.5; lat > 0 = right = y < 0), the own car in the right
-- lane at x = 0, passes built as paths with their samples' dev / hw / lf / lb
-- (fearless_vown's driving path carries them from the route), the static
-- world of fake_rays for the sight.
local T = require("testlib")
local E = require("env")
local R = require("fake_rays")

local env = E.newEnv({})
local RS = env.require("fearless/reserve")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local SP = env.require("fearless/speed")
local STY = env.require("fearless/style")

local abs, sqrt, max = math.abs, math.sqrt, math.max
local STYLE = STY.fearless
local HW = 3.5
local DIMS = {front = 3.7, rear = 0.9, halfWidth = 0.925}

local CENTRE = {}
for x = -50, 800, 5 do CENTRE[#CENTRE + 1] = {x = x, y = 0, z = 0, hw = HW, lf = 1, lb = 1} end

-- A path along the road at offset dev(x) from its centre (right-positive).
local function pathOf(devFn, lanes)
  local nodes = {}
  for x = -50, 800, 5 do nodes[#nodes + 1] = {x = x, y = -devFn(x), z = 0, hw = HW} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do
    p.dev, p.hw = -p.y, HW
    p.lf, p.lb = (lanes or {1, 1})[1], (lanes or {1, 1})[2]
  end
  return path
end

-- The own lane (dev d0), a ramp to d1 over x 70 .. 90, held to 130, back by 150.
local function pass(d0, d1)
  return function(x)
    if x <= 70 or x >= 150 then return d0 end
    if x < 90 then return d0 + (d1 - d0) * (x - 70) / 20 end
    if x <= 130 then return d1 end
    return d1 + (d0 - d1) * (x - 130) / 20
  end
end

local LEFT = pathOf(pass(1.75, -0.75)) -- the body's left side 1.875 m across the centre
local S0 = 50 -- the rear axle at x = 0

local function ego(v) return {s = S0, v = v, dims = DIMS, halfWidth = DIMS.halfWidth, front = DIMS.front} end

local function profile(path, v)
  return SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = v, v0 = v,
    sStart = S0})
end

local function car(id, x, y, vx)
  local hx = vx < 0 and -1 or 1
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = 0, z = 0}, dir = {x = hx, y = 0, z = 0},
    len = 4.5, wid = 1.9, damage = 0}
end

local function traffic(list)
  local S = TR.new(STYLE)
  TR.track(S, list, 0)
  TR.project(S, CENTRE, {x = 1.4, y = -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

-- The interval ----------------------------------------------------------------------------------

T.test("reserve: interval - the own lane is enough -> nil; across the divider -> its stretch", function()
  T.eq(RS.interval(pathOf(pass(1.75, 1.75)), ego(15)), nil, "in the own lane")
  -- 1.2 m: the body's left side 0.075 m short of the centre, RES_PAD 0.2 -> still nil? 1.2 - 0.925 = 0.275 > 0.2
  T.eq(RS.interval(pathOf(pass(1.75, 1.2)), ego(15)), nil, "0.275 m short of the divider: nil")
  local s0, s1, iv = RS.interval(LEFT, ego(15))
  T.ok(s0 and s1 and iv, "an interval")
  -- the margin dev - 0.925 - 0.2 crosses 0 at dev 1.125: x = 70 + 20 * 0.625 / 2.5 = 75 (s ~125), back at
  -- x 145 (s ~195: the ramps' arc length adds ~0.13 m each)
  T.ok(abs(s0 - 125) < 0.1 and abs(s1 - 195.3) < 0.1, string.format("s0 %.3f s1 %.3f", s0, s1))
  T.eq(iv.s0, s0) T.eq(iv.s1, s1) T.eq(iv.path, LEFT)
  T.eq(RS.interval(LEFT, ego(15), {from = 200}), nil, "from beyond it: none")
  local a = RS.interval(LEFT, ego(15), {from = 150})
  T.ok(abs(a - 150) < 1e-9, "from inside it: from the car's place")
end)

T.test("reserve: interval - one-way -> nil; rhd mirrors; no lane data -> the centre", function()
  T.eq(RS.interval(pathOf(pass(1.75, -0.75), {2, 0}), ego(15)), nil, "one-way: every lane is own")
  -- left-hand traffic: the own lane on the left (dev -1.75), the pass to the right
  local rhdPath = pathOf(pass(-1.75, 0.75))
  T.eq(RS.interval(rhdPath, ego(15)), S0, "right-hand rules: the left lane is the oncoming one, from the car")
  local s0, s1 = RS.interval(rhdPath, ego(15), {rhd = true})
  T.ok(s0 and abs(s0 - 125) < 0.1 and abs(s1 - 195.3) < 0.1, "rhd: mirrored " .. tostring(s0))
  -- two lanes forward, one back: the divider at -hw + 2 hw / 3 = -1.167
  T.eq(RS.interval(pathOf(pass(1.75, 0.2), {2, 1}), ego(15)), nil, "0.2 - 1.125 = -0.925 > -1.167")
  T.ok(RS.interval(pathOf(pass(1.75, -0.2), {2, 1}), ego(15)), "-0.2 - 1.125 < -1.167")
  T.ok(RS.interval(pathOf(pass(1.75, 0.9), {nil, nil}), ego(15)), "no lanes: the centre (0.9 - 1.125 < 0)")
  -- two stretches ~10 m apart (beyond JOIN) are two; the first one is returned
  local function twice(x)
    if x >= 90 and x <= 110 then return -0.75 end
    if x >= 130 and x <= 150 then return -0.75 end
    return 1.75
  end
  local a0, a1 = RS.interval(pathOf(twice), ego(15))
  T.ok(a0 and a1 < 170, "the first stretch only: " .. tostring(a1))
end)

T.test("reserve: interval - opts.at picks the first stretch ending at or after it, none -> nil", function()
  -- over the divider from the car's place to x 20 (the full road's line), then the pass at x 90 .. 110
  local function line(x)
    if x <= 20 then return 0 end
    if x >= 90 and x <= 110 then return -0.75 end
    return 1.75
  end
  local path = pathOf(line)
  local f0, f1 = RS.interval(path, ego(15))
  T.ok(f0 and abs(f0 - S0) < 1e-9 and f1 < 90, "without at: the stretch at the car " .. tostring(f1))
  local s0, s1 = RS.interval(path, ego(15), {at = 150})
  T.ok(s0 and s0 > 130 and s0 < 145 and s1 > 160 and s1 < 170, string.format("at the pass: %s .. %s", tostring(s0),
    tostring(s1)))
  local b0 = RS.interval(path, ego(15), {at = 60})
  T.ok(b0 and abs(b0 - S0) < 1e-9, "at within the first stretch: the first")
  T.eq(RS.interval(path, ego(15), {at = 200}), nil, "every stretch ends before at: nil")
  T.eq(RS.interval(path, ego(15), {at = 150, to = 120}), nil, "the pass beyond to: nil")
end)

-- The check -------------------------------------------------------------------------------------

T.test("reserve: check - an oncoming car reaching the interval -> oncoming; far away -> ok", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- 20 m/s towards us in its lane from x 200: we meet at t ~5.7 s, x ~86 (inside [75, 145])
  local ok, why, id = RS.check(traffic({car(3, 200, 1.75, -20)}), LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "refused") T.eq(why, "oncoming") T.eq(id, 3)
  ok = RS.check(traffic({car(3, 700, 1.75, -20)}), LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, true, "far away: free")
  -- one that passes us before we cross (we meet at x ~51 at 3.4 s, before s0)
  ok = RS.check(traffic({car(3, 120, 1.75, -20)}), LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, true, "gone before we enter")
  -- a lead in the own lane far ahead and a parked car beside the pass are no reason
  ok = RS.check(traffic({car(4, 300, -1.75, 15), {id = 5, pos = {x = 110, y = -2.4, z = 0}, vel = {x = 0, y = 0, z = 0},
    dir = {x = 1, y = 0, z = 0}, len = 4.5, wid = 1.9, parked = true}}), LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, true, "lead and parked: free")
  -- skip
  T.eq((RS.check(traffic({car(3, 200, 1.75, -20)}), LEFT, prof, ego(15), iv, STYLE, 0, {skip = {[3] = true}})), true,
    "skipped")
end)

-- Codex 5e/5f #1: a first sample at 200 m/s (a respawn's teleport frame) is rejected by fearless/traffic
-- (tr.velBad, its speed unknown); the reservation takes such a car facing us at vAssume, never as standing
T.test("reserve: check - an oncoming car with a rejected velocity (velBad) approaches at vAssume", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local S = traffic({car(3, 200, 1.75, -200)})
  T.eq(S.tracks[3].velBad, true, "the 200 m/s sample: velBad")
  T.eq(S.tracks[3].class, "oncoming", "facing us")
  local ok, why, id = RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "velBad: refused (not a standing car)") T.eq(why, "unknown") T.eq(id, 3)
  -- the same car standing there (a valid 0) is no conflict: the speed is what refuses
  local still = car(3, 200, 1.75, 0)
  still.dir = {x = -1, y = 0, z = 0}
  T.eq((RS.check(traffic({still}), LEFT, prof, ego(15), iv, STYLE, 0)), true, "a standing car there: free")
  -- a velBad car facing away stands (the following side's reading)
  local away = car(3, 200, 1.75, 200)
  T.eq((RS.check(traffic({away}), LEFT, prof, ego(15), iv, STYLE, 0)), true, "velBad facing away: stands, free")
end)

-- Codex re-review of 5e/5f #1: read at vAssume (25 m/s), a velBad car ahead let the reservation pass where its
-- slower true speed meets the pass in its zone; an unknown speed is no speed: refused until a valid sample
T.test("reserve: check - a velBad oncoming car is refused at any distance a speed up to V_MAX reaches (re-review #1)",
  function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- a place where a slower true speed conflicts though vAssume would have passed before it
  local where, slow = nil, nil
  for x = 150, 400, 10 do
    local fast = RS.check(traffic({car(3, x, 1.75, -(STYLE.vAssume or 25))}), LEFT, prof, ego(15), iv, STYLE, 0)
    for v = 2, 24, 2 do
      if fast and not where and not RS.check(traffic({car(3, x, 1.75, -v)}), LEFT, prof, ego(15), iv, STYLE, 0) then
        where, slow = x, v
      end
    end
  end
  T.ok(where ~= nil, "a place where vAssume passes and a slower speed meets the pass")
  local S = traffic({car(3, where, 1.75, -200)})
  T.eq(S.tracks[3].velBad, true, "the 200 m/s sample: velBad")
  local ok, why = RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, string.format("velBad at %d m (a true %d m/s meets the pass): refused", where, slow))
  T.eq(why, "unknown", "the reason: an unknown speed")
  -- the next valid sample decides
  TR.track(S, {car(3, where - 2, 1.75, -20)}, 0.1)
  T.eq(S.tracks[3].velBad, nil, "a valid sample")
  -- the skip list still skips it
  T.eq((RS.check(traffic({car(3, where, 1.75, -200)}), LEFT, prof, ego(15), iv, STYLE, 0, {skip = {[3] = true}})),
    true, "skipped: no refusal")
end)

-- Codex re-review 3 of 5e/5f #1: a first sample at -200 m/s without a direction vector got the tracker's default
-- heading (0, our own) and from it the class "lead": read as facing away, it stood and the reservation passed; a
-- heading never measured (tr.dirBad) is an unknown heading: refused until a valid velocity and a measured heading
T.test("reserve: check - a velBad car whose heading was never measured is refused, not read as a lead (re-review 3 #1)",
  function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local bad = car(3, 180, 1.75, -200)
  bad.dir = nil
  local S = traffic({bad})
  T.eq(S.tracks[3].velBad, true, "the 200 m/s sample: velBad")
  local ok, why, id = RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "velBad with a default heading (class " .. tostring(S.tracks[3].class) .. "): refused")
  T.eq(why, "unknown", "the reason: unknown") T.eq(id, 3)
  T.eq(S.tracks[3].dirBad, true, "no direction, no valid velocity: the heading a default")
  -- a valid -20 m/s sample at the same place keeps refusing (its heading now measured from the velocity)
  local valid = car(3, 180, 1.75, -20)
  valid.dir = nil
  local S2 = traffic({valid})
  T.eq(S2.tracks[3].dirBad, nil, "a valid velocity measures the heading")
  T.eq((RS.check(S2, LEFT, prof, ego(15), iv, STYLE, 0)), false, "a valid -20 m/s there: refused")
  -- a velBad sample on a track whose heading was measured before keeps that heading (facing away: stands)
  local S3 = traffic({car(3, 180, 1.75, 20)})
  local away = car(3, 182, 1.75, 200)
  away.dir = nil
  TR.track(S3, {away}, 0.1)
  T.eq(S3.tracks[3].velBad, true, "velBad") T.eq(S3.tracks[3].dirBad, nil, "the heading measured before")
end)

T.test("reserve: check - a conflict past guardHorizon but before t(s1) is found", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local tIn, tOut = RS.times(LEFT, prof, ego(15), iv)
  -- at most 15 m/s: the front at s0 and the rear past s1 no earlier than at 15 m/s along the path (the
  -- ramps' single node kinks are no bends since the curve mean, 0.4.3 M / 5b: the profile may hold 15 m/s)
  local tIn15, tOut15 = (iv.s0 - DIMS.front - S0) / 15, (iv.s1 + DIMS.rear - S0) / 15
  T.ok(tIn >= tIn15 - 1e-6 and tIn < 5.2 and tOut >= tOut15 - 1e-6 and tOut < 11,
    string.format("tIn %.2f (>= %.2f) tOut %.2f (>= %.2f)", tIn, tIn15, tOut, tOut15))
  -- from x 300: we meet at t 8.6 s, x 129: beyond the guard's 4 s
  local S = traffic({car(8, 300, 1.75, -20)})
  local ok, why, id = RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "found") T.eq(why, "oncoming") T.eq(id, 8)
  -- the observation's age moves it on: 1 s older -> it is 20 m nearer (still a conflict) ...
  S.tracks[8].t = -1
  T.eq((RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)), false, "older observation, still found")
end)

T.test("reserve: check - the tail keeps the lane free reserveTail s after we leave it", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- find a start that reaches the frozen box shortly after tOut: with tail 0 free, with 2 s refused
  local zero = setmetatable({reserveTail = 0}, {__index = STYLE})
  local found = nil
  -- (from x 250: a conflict at tail 0 there, the search starts refused; 2.5 m steps: 0.4.7's 0.5 s tail is 10 m
  -- at 20 m/s, the 0.4.6 search's 10 m steps could step over it)
  for x = 250, 900, 2.5 do
    local S = traffic({car(9, x, 1.75, -20)})
    if RS.check(S, LEFT, prof, ego(15), iv, zero, 0) then
      T.ok(x > 250, "the search starts refused")
      found = x
      T.eq((RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)), false, "the tail refuses it at x " .. x)
      break
    end
  end
  T.ok(found, "a start free without the tail")
  -- a profile that stops in the interval never leaves the lane
  local stop = SP.profile(LEFT, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 15, v0 = 15,
    sStart = S0, stopS = 160})
  local ok, why, id = RS.check(traffic({}), LEFT, stop, ego(15), iv, STYLE, 0)
  T.eq(ok, false) T.eq(why, "oncoming") T.eq(id, nil, "no car: the stop itself")
  -- no interval: nothing to check
  T.eq((RS.check(traffic({}), LEFT, prof, ego(15), nil, STYLE, 0)), true, "no interval")
end)

T.test("reserve: check - an oncoming car beside the body over the divider keeps oncomingGap", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- one on its lane's outer side (y 2.6: its inner face 1.65 m over) meeting us where the body has just
  -- crossed the divider (left face y 0.175 at x 80): no overlap, a side gap under 1 m (integration
  -- test at 68 fps: a parked car's swerve begun beside one, 0.65 m)
  local bare = setmetatable({oncomingGap = 0}, {__index = STYLE})
  local found = nil
  for x = 100, 400, 5 do
    local S = traffic({car(10, x, 2.6, -20)})
    if RS.check(S, LEFT, prof, ego(15), iv, bare, 0) then
      local tIn = RS.times(LEFT, prof, ego(15), iv)
      -- (only a meeting over the interval: one gone before our front reaches s0 is free either way)
      if x - 20 * tIn - 2.25 > iv.s0 - S0 then
        found = x
        local ok, why, id = RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)
        T.eq(ok, false, "refused at x " .. x) T.eq(why, "oncoming") T.eq(id, 10)
        break
      end
    end
  end
  T.ok(found, "a start that only the bare sweep accepts")
end)

-- 0.4.7 pass-047 (the customer's decision 29.11. "Sinun tasollesi", d3 section 2: the margins from his clean
-- fast-road passes): reserveTail 1 -> 0.5 s (his clean tails 2.2 s and more, A / K's 0.05 / 0.10 s kept out) and
-- oncomingGap 1.0 -> 0.6 m (his clean minimum 0.61 m; P / N's 0.24 / 0.03 m kept out).
T.test("reserve: check - 0.4.7 margins: a 2.2 s and a 0.7 s tail accepted at reserveTail 0.5, a 0.1 s tail refused",
  function()
  T.eq(STYLE.reserveTail, 0.5, "fearless reserveTail")
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local zero = setmetatable({reserveTail = 0}, {__index = STYLE})
  local one = setmetatable({reserveTail = 1}, {__index = STYLE})
  -- the nearest start (0.5 m steps) a 20 m/s oncoming car is free at without the tail: its tail 0 there
  local x0 = nil
  for x = 250, 900, 0.5 do
    if RS.check(traffic({car(9, x, 1.75, -20)}), LEFT, prof, ego(15), iv, zero, 0) then x0 = x break end
  end
  T.ok(x0 and x0 > 250, "a free start without the tail: " .. tostring(x0))
  local function at(tail, sty) return (RS.check(traffic({car(9, x0 + 20 * tail, 1.75, -20)}), LEFT, prof, ego(15), iv,
    sty, 0)) end
  T.eq(at(2.2, STYLE), true, "B's 2.2 s tail")
  T.eq(at(0.7, STYLE), true, "a 0.7 s tail at 0.5")
  T.eq(at(0.7, one), false, "(at 0.4.6's 1 s: refused)")
  T.eq(at(0.1, STYLE), false, "A / K's 0.1 s tail refused")
end)

T.test("reserve: check - 0.4.7 margins: an oncoming car 0.65 m beside the body (beyond its guardLat0) accepted at "
  .. "oncomingGap 0.6, 0.5 m refused", function()
  T.eq(STYLE.oncomingGap, 0.6, "fearless oncomingGap")
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- a car standing facing us mid-pass (x 110, the line at dev -0.75: the body's oncoming side at y 1.675), its
  -- box grown by guardLat0 (a standing car: no growth over time); g = the gap beyond that box
  local function at(g, sty)
    local c = car(11, 110, 1.675 + 0.95 + STYLE.guardLat0 + g, 0)
    c.dir = {x = -1, y = 0, z = 0} -- (facing us: class oncoming)
    return RS.check(traffic({c}), LEFT, prof, ego(15), iv, sty, 0)
  end
  T.eq((at(0.65, STYLE)), true, "0.65 m: accepted")
  local ok, why, id = at(0.5, STYLE)
  T.eq(ok, false, "0.5 m: refused") T.eq(why, "oncoming") T.eq(id, 11)
  T.eq((at(0.65, setmetatable({oncomingGap = 1.0}, {__index = STYLE}))), false, "(at 0.4.6's 1.0: refused)")
end)

-- The sight it needs ------------------------------------------------------------------------------

T.test("reserve: sightNeed = (s1 - s) + vAssume tOut + passMargin, not capped at trackRange", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local _, tOut = RS.times(LEFT, prof, ego(15), iv)
  local wide = setmetatable({trackRange = 1000}, {__index = STYLE})
  local need = RS.sightNeed(iv, ego(15), prof, wide)
  T.ok(abs(need - ((iv.s1 - S0) + 25 * tOut + 30)) < 1e-6, "by hand: " .. need)
  T.eq(RS.sightNeed(iv, ego(15), prof, STYLE), need, "the same with trackRange 400 (no cap)")
  T.ok(RS.sightNeed(iv, ego(30), profile(LEFT, 30), wide) < need, "faster: less time on its lane")
  T.ok(RS.sightNeed(iv, ego(5), profile(LEFT, 5), wide) > need, "slower: more")
end)

-- 0.4.7 pass-047 2: the need's parts for the log (needInfo, needLog).
T.test("reserve: needInfo = sightNeed's parts (tIn, tOut, tC, s1) and the profile's speeds over [tIn, tOut]",
  function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local tIn, tOut = RS.times(LEFT, prof, ego(15), iv)
  local np = RS.needInfo(iv, ego(15), prof)
  T.ok(np ~= nil, "the parts")
  T.ok(abs(np.tIn - tIn) < 1e-9 and abs(np.tOut - tOut) < 1e-9, "times' tIn / tOut")
  T.eq(np.tC, 0, "no commitment without opts.commit")
  T.ok(abs(np.s1 - (iv.s1 - S0)) < 1e-9, "s1 beyond the car")
  T.ok(abs(np.vE - 15) < 1e-6 and abs(np.vMin - 15) < 1e-6, "a flat 15 m/s profile: " .. np.vE .. " " .. np.vMin)
  T.ok(abs(RS.sightNeed(iv, ego(15), prof, STYLE) - (np.s1 + STYLE.vAssume * (np.tOut - np.tC) + 30)) < 1e-6,
    "need = s1 + vAssume (tOut - tC) + passMargin")
  local npC = RS.needInfo(iv, ego(15), prof, {commit = true})
  T.ok(npC.tC > 0 and npC.tC <= npC.tIn + 1e-9, "the commitment at most the divider's crossing: " .. npC.tC)
  T.ok(abs(RS.sightNeed(iv, ego(15), prof, STYLE, {commit = true})
    - (npC.s1 + STYLE.vAssume * (npC.tOut - npC.tC) + 30)) < 1e-6, "the same from the commitment")
  local lg = RS.needLog({tIn = 1.234, tOut = 8.1666, tC = 0, s1 = 100.005, vE = 20, vMin = 0 / 0})
  T.ok(lg.tIn == 1.23 and lg.tOut == 8.17 and lg.tC == 0 and lg.vE == 20 and lg.vMin == nil, "needLog rounds")
  T.eq(RS.needLog(nil), nil, "none")
  T.eq(RS.needInfo({s0 = 1}, ego(15), prof), nil, "no interval")
end)

-- 0.4.3 5f ("Kyllä, luota"): the respawned car's need and the shared sight check.
T.test("reserve: spawnTravel from spawnV0 at spawnA up to vAssume; sightNeedSpawn = (s1 - s) + it + spawnPad",
  function()
  -- fearless: from rest (spawnV0 0.5, spawnA 3, the customer's bold choice)
  T.eq(STYLE.spawnV0, 0.5, "fearless: the bold model")
  T.ok(abs(RS.spawnTravel(4, STYLE) - (2 + 24)) < 1e-9, "from rest: 26 m in 4 s: " .. RS.spawnTravel(4, STYLE))
  -- the cautious envelope (a style without spawnV0 falls back on it): 13 m/s at 3 m/s^2
  local env = setmetatable({spawnV0 = false}, {__index = STYLE})
  T.ok(abs(RS.spawnTravel(2, env) - (13 * 2 + 1.5 * 4)) < 1e-9, "2 s: 32 m: " .. RS.spawnTravel(2, env))
  -- vAssume 25 reached at 4 s: 76 m, then 25 m/s
  T.ok(abs(RS.spawnTravel(6, env) - (76 + 50)) < 1e-9, "6 s: 126 m: " .. RS.spawnTravel(6, env))
  local rest = STYLE
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  local _, tOut = RS.times(LEFT, prof, ego(15), iv)
  local need = RS.sightNeed(iv, ego(15), prof, STYLE)
  local spawn = RS.sightNeedSpawn(iv, ego(15), prof, env)
  -- (0.4.5 PC 2: the pad is spawnPad 10, not passMargin's 30; sightNeed keeps passMargin)
  T.eq(STYLE.spawnPad, 10, "fearless: the spawn pad 10 m")
  T.eq(RS.spawnPad(STYLE), 10, "spawnPad")
  T.eq(RS.spawnPad({passMargin = 5}), 5, "never above passMargin")
  T.eq(RS.spawnPad({}), RS.SPAWN_PAD, "the default")
  T.ok(abs(spawn - ((iv.s1 - S0) + RS.spawnTravel(tOut, env) + 10)) < 1e-6, "by hand: " .. spawn)
  T.ok(abs(need - ((iv.s1 - S0) + STYLE.vAssume * tOut + 30)) < 1e-6, "sightNeed's pad still passMargin: " .. need)
  T.ok(abs(RS.sightNeedSpawn(iv, ego(15), prof, env, {pad = 30}) - spawn - 20) < 1e-6, "opts.pad 30: 20 m more")
  T.ok(abs(RS.sightNeedSpawn(iv, ego(15), prof, env, {pad = 99}) - spawn - 20) < 1e-6, "opts.pad at most passMargin")
  T.ok(spawn < need, string.format("under the classic need: %.1f < %.1f", spawn, need))
  T.ok(RS.sightNeedSpawn(iv, ego(15), prof, rest) < spawn, "a car from rest needs less")
  T.eq(RS.sightNeedSpawn({s1 = 1}, ego(15), prof, STYLE), math.huge, "no path: huge")
end)

T.test("reserve: sightOk - seen at need - SIGHT_MOVE, trust (style.sightTrust) at needSpawn, never past needFits",
  function()
  local PIC = {picAge = 0.1} -- a valid traffic picture 0.1 s old
  local off = setmetatable({sightTrust = false}, {__index = STYLE})
  T.eq(STYLE.sightTrust, true, "fearless trusts the tracking")
  -- (Codex P3 review #2: no tolerance by default, the result is already the proved edge)
  T.eq(RS.SIGHT_TOL, 0, "no default tolerance")
  T.eq(RS.sightOk(300, 300, 200, STYLE, PIC), "seen", "at the need")
  T.eq(RS.sightOk(296, 300, 200, STYLE, PIC), "trust", "under the need: not seen, only trust")
  T.eq(RS.sightOk(100, 104, nil, STYLE, PIC), nil, "sight 100, need 104: not seen")
  T.eq(RS.sightOk(296, 300, 200, STYLE, {tol = 0, picAge = 0}), "trust", "tol 0: under the need, over the spawn need")
  T.eq(RS.sightOk(250, 300, 200, STYLE, PIC), "trust", "short sight, the spawn need met")
  T.eq(RS.sightOk(250, 300, 200, off, PIC), nil, "without sightTrust: short")
  T.eq(RS.sightOk(150, 300, 200, STYLE, PIC), nil, "under both")
  T.eq(RS.sightOk(590, STYLE.trackRange + 50, 200, STYLE, PIC), nil,
    "a need beyond trackRange: never (the tracking may not know a car)")
  T.eq(RS.sightOk(nil, 300, 200, STYLE, PIC), nil, "no sight result")
  T.eq(RS.sightOk(250, 300, nil, STYLE, PIC), nil, "no spawn need: the classic check alone")
  -- Codex 5e/5f #2: "trust" only on a valid, recent traffic picture; "seen" does not need one
  T.eq(RS.sightOk(250, 300, 200, STYLE, {picAge = RS.PIC_AGE + 0.1}), nil, "a stale picture: no trust")
  T.eq(RS.sightOk(250, 300, 200, STYLE, {picAge = 0, picBad = true}), nil, "the last read failed: no trust")
  T.eq(RS.sightOk(250, 300, 200, STYLE), nil, "no picture age: no trust")
  T.eq(RS.sightOk(300, 300, 200, STYLE, {picAge = 9, picBad = true}), "seen", "seen: the picture plays no part")
  -- 0.4.5 PC 5: a start's margin (SIGHT_HYST): need, needSpawn and needFits that much larger
  local H, TRK = RS.SIGHT_HYST, STYLE.trackRange
  T.eq(RS.sightOk(TRK - 2.6, TRK - 0.06, TRK - 120, STYLE, PIC), "trust", "PC 5's start: trusted at margin 0")
  T.eq(RS.sightOk(TRK - 2.6, TRK - 0.06, TRK - 120, STYLE, {picAge = 0.1, margin = H}), nil,
    "with the start's margin: the need does not fit")
  T.eq(RS.sightOk(300, 300 - H, 200, STYLE, {picAge = 0.1, margin = H}), "seen", "seen at need + margin")
  T.eq(RS.sightOk(300, 300 - H + 1, 200, STYLE, {picAge = 0.1, margin = H}), "trust", "under it: only trust")
  T.eq(RS.sightOk(200 + H - 1, 300, 200, STYLE, {picAge = 0.1, margin = H}), nil, "trust wants needSpawn + margin")
end)

-- 0.4.5 PC 3 (the customer's "yes, bolder"): the bold sight below needSpawn, its floor, hard minimum and the
-- oncoming-free reach.
T.test("reserve: sightOk bold - below needSpawn down to its floor, only free, on a good picture, over the hard "
  .. "minimum and past the divider", function()
  -- (0.4.6 B, the customer's decision 29.11.: fearless 40 -> 100; 0.4.8 fix I: 100 -> 160 from the customer's
  -- clean shadow passes 30.11.; the rules below on 0.4.5's 40 m)
  T.eq(STY.fearless.boldSightSlack, 160, "fearless: 160 m below needSpawn")
  T.eq(RS.boldFloor(200, STY.fearless), 20, "fearless: floor = 0.1 x 200 (less than needSpawn - 160)")
  -- (0.4.8 N1: the slack rule below with the share of needSpawn off, boldSightShare 1; the share: its own test)
  local STYLE = setmetatable({boldSightSlack = 40, boldSightShare = 1}, {__index = STY.fearless})
  T.eq(RS.boldFloor(200, STYLE), 160, "floor = needSpawn - boldSightSlack")
  T.eq(RS.boldFloor(200, {}), nil, "no slack: no floor")
  T.eq(RS.boldFloor(nil, STYLE), nil, "no needSpawn: no floor")
  local PIC = {picAge = 0.1}
  local B = {free = true, min = 100, div = 20}
  local function o(extra)
    local t = {picAge = 0.1, bold = B}
    for k, v in pairs(extra or {}) do t[k] = v end
    return t
  end
  T.eq(RS.sightOk(170, 300, 200, STYLE, o()), "bold", "between the floor and needSpawn: bold")
  T.eq(RS.sightOk(160, 300, 200, STYLE, o()), "bold", "at the floor")
  T.eq(RS.sightOk(159.9, 300, 200, STYLE, o()), nil, "under the floor")
  T.eq(RS.sightOk(250, 300, 200, STYLE, o()), "trust", "over needSpawn: trust as before")
  T.eq(RS.sightOk(300, 300, 200, STYLE, o()), "seen", "at the need: seen")
  T.eq(RS.sightOk(170, 300, 200, STYLE, PIC), nil, "no bold conditions given: nil as before")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({bold = {free = false, min = 100, div = 20}})), nil,
    "an oncoming car tracked over the reach")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({picAge = RS.PIC_AGE + 0.1})), nil, "a stale picture")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({picBad = true})), nil, "a bad picture")
  T.eq(RS.sightOk(170, 300, 200, STYLE, {bold = B}), nil, "no picture age")
  T.eq(RS.sightOk(nil, 300, 200, STYLE, o()), nil, "an unknown sight")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({bold = {free = true, min = 171, div = 20}})), nil, "under the hard minimum")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({bold = {free = true, min = 100, div = 170}})), nil,
    "not past the divider's crossing")
  T.eq(RS.sightOk(170, 300, 200, STYLE, o({bold = {free = true, min = 100}})), nil, "no divider: no bold")
  T.eq(RS.sightOk(170, 300, 200, setmetatable({sightTrust = false}, {__index = STYLE}), o()), nil,
    "without sightTrust: no bold")
  T.eq(RS.sightOk(170, 300, 200, setmetatable({boldSightSlack = false}, {__index = STYLE}), o()), nil,
    "without boldSightSlack: no bold")
  -- (0.4.7 pass-047 3, the customer's "Rohkea ohitus kaikkialle": a long platoon's classic need beyond the
  -- tracking's reach; 0.4.5-0.4.7 round 2: nil. The bold sight trusts the unseen car beyond it as one respawned
  -- out of sight; "seen" and "trust" still need needFits)
  T.eq(RS.sightOk(170, STYLE.trackRange + 1, 200, STYLE, o()), "bold", "a need beyond the tracking: bold")
  T.eq(RS.sightOk(STYLE.trackRange, STYLE.trackRange + 1, 200, STYLE, PIC), nil,
    "... not seen nor trusted without the bold conditions")
  T.eq(RS.sightOk(170, math.huge, 200, STYLE, o()), nil, "a huge need (never out of the lane): never")
  -- the start's margin (SIGHT_HYST) on the floor, the hard minimum and the divider alike
  local H = RS.SIGHT_HYST
  T.eq(RS.sightOk(160 + H, 300, 200, STYLE, o({margin = H})), "bold", "the floor + margin")
  T.eq(RS.sightOk(160 + H - 0.1, 300, 200, STYLE, o({margin = H})), nil, "under the floor + margin")
  T.eq(RS.sightOk(175, 300, 200, STYLE, o({margin = H, bold = {free = true, min = 170, div = 20}})), nil,
    "under the hard minimum + margin")
  T.eq(RS.sightOk(175, 300, 200, STYLE, o({margin = H, bold = {free = true, min = 100, div = 165}})), nil,
    "not past the divider + margin")
end)

-- 0.4.8 fix I: the fearless style's bold floor at needSpawn - 160 (was 100, the customer's clean shadow passes
-- 30.11.: #11 needed 120, #21 153); reserve boldWhy names the bold condition that fails (the log's boldWhy).
T.test("reserve: sightOk bold - fearless 160 m under needSpawn; boldWhy names the failing condition", function()
  -- (0.4.8 N1: the 160 m slack with the share of needSpawn off; fearless at needSpawn 250 asks 0.1 x 250 = 25)
  local F0 = STY.fearless
  T.eq(F0.boldSightShare, 0.1, "fearless: 0.1 of needSpawn")
  T.eq(RS.boldFloor(250, F0), 25, "fearless: 0.1 x needSpawn when less than needSpawn - 160")
  T.eq(RS.boldFloor(150, F0), -10, "fearless: needSpawn - 160 when less")
  local F = setmetatable({boldSightShare = 1}, {__index = F0})
  local B = {free = true, min = 50, div = 20}
  local function o(extra)
    local t = {picAge = 0.1, bold = B}
    for k, v in pairs(extra or {}) do t[k] = v end
    return t
  end
  T.eq(RS.sightOk(89.9, 400, 250, F0, o()), "bold", "fearless: under needSpawn - 160, over 0.1 x needSpawn: bold")
  T.eq(RS.sightOk(130, 400, 250, F, o()), "bold", "needSpawn - 120 (#11): bold now (under the old floor 150)")
  T.eq(RS.sightOk(97, 400, 250, F, o()), "bold", "needSpawn - 153 (#21): bold now")
  T.eq(RS.sightOk(90, 400, 250, F, o()), "bold", "at the floor needSpawn - 160")
  T.eq(RS.sightOk(89.9, 400, 250, F, o()), nil, "under needSpawn - 160: not bold")
  T.eq(RS.boldWhy(130, 250, F, o()), nil, "boldWhy nil when bold holds")
  local why, fl = RS.boldWhy(89.9, 250, F, o())
  T.eq(why, "floor", "under the floor: floor") T.eq(fl, 90, "its floor")
  T.eq((RS.boldWhy(130, 250, F, o({bold = {free = false, min = 50, div = 20}}))), "free", "a crossing car: free")
  T.eq((RS.boldWhy(130, 250, F, o({picBad = true}))), "pic", "a bad picture: pic")
  T.eq((RS.boldWhy(130, 250, F, o({picAge = RS.PIC_AGE + 1}))), "pic", "a stale picture: pic")
  T.eq((RS.boldWhy(130, 250, F, o({bold = {free = true, min = 140, div = 20}}))), "hardMin", "hardMin")
  T.eq((RS.boldWhy(130, 250, F, o({bold = {free = true, min = 50, div = 130}}))), "div", "div")
  T.eq((RS.boldWhy(130, 250, F, {picAge = 0.1})), "off", "no bold conditions: off")
  T.eq((RS.boldWhy(130, 250, setmetatable({sightTrust = false}, {__index = F}), o())), "off", "no sightTrust: off")
  T.eq((RS.boldWhy(nil, 250, F, o())), "off", "an unknown sight: off")
  T.eq((RS.boldWhy(90 + RS.SIGHT_HYST - 0.1, 250, F, o({margin = RS.SIGHT_HYST}))), "floor", "the margin on the floor")
end)

-- 0.4.7 pass-047 3: fearless/pass plan's bound beside needFits: the bold sight's need (floor, hard minimum,
-- divider) within trackRange.
T.test("reserve: boldFits - the bold need max(floor, hardMin, div) within trackRange, only with sightTrust", function()
  -- (0.4.8 N1: the slack's floor with the share of needSpawn off; fearless's share below)
  local F0 = STY.fearless
  local F = setmetatable({boldSightShare = 1}, {__index = F0})
  local TRK = F.trackRange
  local ok0, nb0 = RS.boldFits(TRK + 200, 50, 30, F0)
  T.eq(ok0, true, "fearless: needSpawn trackRange + 200 asks 0.1 x it") T.eq(nb0, 0.1 * (TRK + 200), "nb = 0.1 x needSpawn")
  local ok, nb = RS.boldFits(TRK + 50, 200, 30, F)
  T.eq(ok, true, "needSpawn trackRange + 50: the floor 160 m under it fits") T.eq(nb, TRK - 110, "nb = the floor")
  ok, nb = RS.boldFits(300, TRK - 10, 30, F)
  T.eq(ok, true, "the hard minimum sets it") T.eq(nb, TRK - 10, "nb = hardMin")
  ok, nb = RS.boldFits(300, TRK + 1, 30, F)
  T.eq(ok, false, "a hard minimum beyond the reach") T.eq(nb, TRK + 1, "its nb")
  T.eq((RS.boldFits(TRK + 200, 200, 30, F)), false, "a floor beyond the reach")
  T.eq((RS.boldFits(TRK + 50, 200, 30, F, true)), false, "standing: the floor 40 m under needSpawn, beyond")
  T.eq((RS.boldFits(300, 200, 30, setmetatable({sightTrust = false}, {__index = F}))), false, "no sightTrust")
  T.eq((RS.boldFits(300, 200, 30, setmetatable({boldSightSlack = false}, {__index = F}))), false, "no slack")
  T.eq((RS.boldFits(300, nil, 30, F)), false, "no hard minimum")
  T.eq((RS.boldFits(300, 200, nil, F)), false, "no divider")
end)

T.test("reserve: the sight scale shortens only the bold floor", function()
  local F = setmetatable({boldSightShare = 1}, {__index = STY.fearless})
  local hardMin = F.trackRange + 1
  local ok, nb = RS.boldFits(250, hardMin, 20, F, false, 0.6)
  T.eq(ok, false, "the hard minimum still exceeds the tracking range")
  T.eq(nb, hardMin)
  T.eq(select(2, RS.boldFits(250, 40, 20, F, false, 0.6)), 54, "the soft floor scales")
  T.eq(select(2, RS.boldFits(250, 100, 140, F, false, 0.6)), 140, "the divider stays whole")

  local opts = {sightScale = 0.6, picAge = 0, margin = 10, tol = 1, bold = {free = true, min = 100, div = 20}}
  local why, floor = RS.boldWhy(71, 250, F, opts)
  T.eq(why, "hardMin")
  T.eq(floor, 54)
  T.eq(RS.boldWhy(108.9, 250, F, opts), "hardMin")
  T.eq(RS.boldWhy(109, 250, F, opts), nil, "the unscaled minimum plus margin minus tolerance")
  opts.bold.div = 100
  T.eq(RS.boldWhy(110, 250, F, opts), "div", "sight must reach past the unscaled crossing plus margin")
end)

-- 0.4.8 N1, replay: the customer's clean sight-held pairings of his drive 30.11. 18:48-19:02 (the last shadow
-- verdict >= 1 s before his pull-out: speed, sight, needSpawn, the divider's crossing and the logged old hard
-- minimum, beamng_earth_20261130_184805_2) and of his gravel drive 19:13-19:19 (beamng_earth_20261130_191356,
-- DIRT_DUSTY, stopA 4.8-5.3). The old rule (needSpawn - 160, the stop from the peak) held all of them; the new
-- one (0.1 x needSpawn when less, the view time at his speed x BOLD_A / stopA) lets all tarmac and four of the
-- five gravel ones go (gravel 19:17:37: 82 m at 24 m/s on stopA 4.8, 4 m short of the view time).
T.test("reserve: bold sight replay - the customer's clean passes of 30.11. (tarmac, gravel) and the new rule", function()
  local F = STY.fearless
  local OLD = setmetatable({boldSightShare = 1}, {__index = F})
  local H = RS.SIGHT_HYST
  local _, _, iv = RS.interval(LEFT, ego(30))
  local cases = { -- clock, v, sight, needSpawn, div, old hardMin, the new verdict, stopA (tarmac: over BOLD_A)
    {"18:50:38", 32.3, 180.0, 393.0, 84.0, 138.0, nil},
    {"18:50:50", 42.63, 231.73, 487.16, 132.19, 161.15, nil},
    {"18:50:54", 40.87, 112.5, 179.48, 42.62, 134.66, nil},
    {"18:51:17", 34.74, 104.34, 165.71, 61.68, 127.28, nil},
    {"18:53:13", 34.76, 85.94, 148.5, 61.44, 101.7, nil},
    {"18:53:55", 24.45, 114.31, 305.92, 43.87, 119.97, nil},
    {"18:54:02", 32.72, 103.16, 239.54, 47.5, 113.34, nil},
    {"18:52:03", 30.02, 111.58, 702.85, 20.66, 150.64, nil},
    {"19:16:59", 17.91, 202.16, 359.32, 17.58, 71.22, nil, 5.2},
    {"19:17:39", 25.21, 299.06, 626.99, 31.86, 205.21, nil, 4.93},
    {"19:17:43", 24.29, 427.52, 619.3, 0, 146.87, nil, 4.94},
    {"19:18:20", 16.8, 68.75, 121.33, 23.55, 92.84, nil, 5.2},
    {"19:17:37", 24.25, 82.17, 699.83, 36.82, 189.44, "hardMin", 4.79},
  }
  for _, c in ipairs(cases) do
    local clock, v, sight, nsp, div, oldMin, want = c[1], c[2], c[3], c[4], c[5], c[6], c[7]
    local hm = RS.boldNeed(iv, ego(v), profile(LEFT, v), F, {stopA = c[8]})
    local why = RS.boldWhy(sight, nsp, F, {picAge = 0, margin = H, bold = {free = true, min = hm, div = div}})
    local old = RS.boldWhy(sight, nsp, OLD, {picAge = 0, margin = H, bold = {free = true, min = oldMin, div = div}})
    io.write(string.format("reserve: replay %s v %.1f sight %.0f needSpawn %.0f: hardMin %.1f (old %.1f), "
      .. "floor %.0f (old %.0f): %s (old %s)\n", clock, v, sight, nsp, hm, oldMin, RS.boldFloor(nsp, F),
      RS.boldFloor(nsp, OLD), tostring(why or "bold"), tostring(old)))
    T.eq(why, want, clock .. ": the new rule")
    T.ok(old ~= nil, clock .. ": the old rule held it (" .. tostring(old) .. ")")
  end
end)

-- 0.4.6 B review: an overtake of a standing lead (fearless/pass plan.standing, opts.bold.still) keeps 0.4.5's
-- floor (style.boldSightSlackStill 40, at most boldSightSlack): a queue standing before a blind bend may stand for
-- what is round it.
T.test("reserve: sightOk bold - a standing lead's floor at boldSightSlackStill", function()
  local F = STY.fearless
  T.eq(F.boldSightSlackStill, 40, "fearless: 40 m for a standing lead")
  T.eq(RS.boldFloor(200, F, true), 160, "standing: needSpawn - 40")
  T.eq(RS.boldFloor(200, F, false), 20, "moving: 0.1 x needSpawn (0.4.8 N1; less than needSpawn - 160)")
  T.eq(RS.boldFloor(200, setmetatable({boldSightSlack = 30}, {__index = F}), true), 170, "at most boldSightSlack")
  T.eq(RS.boldFloor(200, setmetatable({boldSightSlackStill = false}, {__index = F}), true), 20,
    "without boldSightSlackStill: the moving lead's floor (0.4.8 N1: 0.1 x needSpawn; was needSpawn - 160)")
  local function o(still) return {picAge = 0.1, bold = {free = true, min = 100, div = 20, still = still}} end
  T.eq(RS.sightOk(150, 300, 200, F, o()), "bold", "a moving lead: bold over needSpawn - 160")
  T.eq(RS.sightOk(150, 300, 200, F, o(true)), nil, "a standing lead: not under needSpawn - 40")
  T.eq(RS.sightOk(160, 300, 200, F, o(true)), "bold", "a standing lead: bold at needSpawn - 40")
  T.eq(RS.sightOk(169.9, 300, 200, F, {picAge = 0.1, margin = RS.SIGHT_HYST, bold = o(true).bold}), nil,
    "a standing lead's start: the floor + margin")
end)

-- 0.4.8 N1: the hard minimum is the view time (style.boldViewT 1.6 s) at the speed the pass commits at, + the
-- reaction and minGap, lengthened by BOLD_A / the braking left (a weaker stopCap, a descent); before: the stop
-- from the profile's peak speed (vMax still the third result, for the log).
T.test("reserve: boldNeed - the view time at the committing speed + reaction + minGap; oncFree", function()
  local _, _, iv = RS.interval(LEFT, ego(15))
  local prof = profile(LEFT, 15)
  local hm, div, vMax = RS.boldNeed(iv, ego(15), prof, STYLE, {stopA = 8})
  local GD = env.require("fearless/guard")
  T.eq(STYLE.boldViewT, 1.6, "fearless: 1.6 s")
  local function byHand(v, a)
    return DIMS.front + v * (GD.REACT + STYLE.obsDelay) + STYLE.minGap + v * STYLE.boldViewT * RS.BOLD_A / a
  end
  T.ok(vMax and abs(vMax - 15) < 0.05, "the planned speed 15: " .. tostring(vMax))
  T.ok(abs(hm - byHand(15, RS.BOLD_A)) < 0.05, string.format("by hand at BOLD_A (stopA 8 above it): %.2f", hm))
  T.ok(abs(div - (iv.s0 - S0)) < 1e-9, "div = the interval's start from the rear axle")
  local hw = RS.boldNeed(iv, ego(15), prof, STYLE, {stopA = 3})
  T.ok(abs(hw - byHand(15, 3)) < 0.05, "a weaker stopCap lengthens the view time: " .. hw)
  local h30 = RS.boldNeed(iv, ego(30), profile(LEFT, 30), STYLE)
  T.ok(abs(h30 - byHand(30, RS.BOLD_A)) < 0.05, string.format("30 m/s: %.1f m (15 m/s: %.1f m)", h30, hm))
  -- the customer's boldest clean pass (30.11. 18:53:13): 86 m of sight at 34.8 m/s, a pass's start (SIGHT_HYST)
  local h35 = RS.boldNeed(iv, ego(34.8), profile(LEFT, 34.8), STYLE)
  T.ok(h35 + RS.SIGHT_HYST <= 86.5, string.format("34.8 m/s: %.1f m + the start's margin within 86 m", h35))
  -- the current speed: a profile speeding up to 30 asks 15 m/s's now (every round before the divider asks again)
  local hF, _, vF = RS.boldNeed(iv, ego(15), profile(LEFT, 30), STYLE)
  T.ok(abs(hF - hm) < 1e-6 and vF > 15.5, string.format("now 15 m/s, speeding up (peak %.1f): %.1f m", vF, hF))
  T.eq(RS.boldNeed({s1 = 1}, ego(15), prof, STYLE), nil, "no interval: nil")
  -- 0.4.5 PC fix 2 (Codex on a83173f): 30 m/s down a 20 % slope stops in ~100 m, not the level 78.6 m; the
  -- braking less g x the steepest descent over the stopping stretch, so a 92 m sight is not bold there
  local function sloped(gr)
    local nodes = {}
    for x = -50, 800, 5 do nodes[#nodes + 1] = {x = x, y = -pass(1.75, -0.75)(x), z = gr(x), hw = HW} end
    local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
    for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
    return path
  end
  local down = sloped(function(x) return -0.2 * x end)
  local _, _, ivD = RS.interval(down, ego(30))
  local hD, divD, vD, grD = RS.boldNeed(ivD, ego(30), profile(down, 30), STYLE)
  local sin20 = 0.2 / sqrt(1.04)
  io.write(string.format("reserve: boldNeed 30 m/s down 20 %%: %.1f m (level %.1f m), grade %.3f, div %.1f\n",
    hD, h30, grD or 0, divD))
  T.ok(grD and abs(grD + sin20) < 1e-3, "the descent's grade (sine) " .. tostring(grD))
  T.ok(abs(hD - byHand(30, RS.BOLD_A - RS.GRAVITY * sin20)) < 0.05, "by hand at BOLD_A - g sin: " .. hD)
  T.ok(hD > h30 + 15, string.format("down 20 %%: %.1f m, the level %.1f m", hD, h30))
  -- (0.4.5 PC fix 2's 92 m between the level and the descent's stop; 0.4.8 N1's view times: 80 m, past the
  -- divider at 77.5)
  local function boldWith(hm0)
    return RS.sightOk(80, 300, 120, STYLE, {picAge = 0, bold = {free = true, min = hm0, div = divD}})
  end
  T.eq(boldWith(h30), "bold", "80 m on the level minimum: bold")
  T.eq(boldWith(hD), nil, "80 m down the 20 % slope: no bold")
  -- a climb gives no credit; a descent only beyond the stopping stretch none either
  local up = sloped(function(x) return 0.2 * x end)
  local _, _, ivU = RS.interval(up, ego(30))
  local hU = RS.boldNeed(ivU, ego(30), profile(up, 30), STYLE)
  T.ok(abs(hU - byHand(30, RS.BOLD_A)) < 0.05, "uphill: the level braking " .. hU)
  local late = sloped(function(x) return x > 300 and -0.2 * (x - 300) or 0 end)
  local _, _, ivL = RS.interval(late, ego(30))
  local hL = RS.boldNeed(ivL, ego(30), profile(late, 30), STYLE)
  T.ok(abs(hL - h30) < 0.05, "a descent 250 m on: the level " .. hL)
  -- one the brakes cannot hold: never bold
  local steep = sloped(function(x) return -0.9 * x end)
  local _, _, ivS = RS.interval(steep, ego(30))
  T.eq(RS.boldNeed(ivS, ego(30), profile(steep, 30), STYLE, {stopA = 3}), math.huge, "no stop downhill: huge")
  -- oncFree: the cars the reservation sweeps as coming our way, over the need
  local function tr(cls, ds, extra)
    local t = {class = cls, ds = ds}
    for k, v in pairs(extra or {}) do t[k] = v end
    return t
  end
  T.eq(RS.oncFree({tracks = {}}, 300), true, "no car: free")
  -- (0.4.7 pass-047, the customer's "Rohkea ohitus kaikkialle": a tracked oncoming car is RS.check's and validate's,
  -- no longer a reason against the bold sight; 0.4.6: false)
  T.eq(RS.oncFree({tracks = {[1] = tr("oncoming", 250)}}, 300), true, "an oncoming car within the need: checked")
  T.eq(RS.oncFree({tracks = {[1] = tr("oncoming", 350)}}, 300), true, "beyond the need")
  T.eq(RS.oncFree({tracks = {[1] = tr("crossing", 100)}}, 300), false, "a crossing car")
  T.eq(RS.oncFree({tracks = {[1] = tr(nil, 100)}}, 300), false, "an unknown class")
  T.eq(RS.oncFree({tracks = {[1] = tr("lead", 100, {velBad = true})}}, 300), false, "an unknown speed")
  T.eq(RS.oncFree({tracks = {[1] = tr("oncoming", nil)}}, 300), false, "no place along the road: not free")
  T.eq(RS.oncFree({tracks = {[1] = tr("lead", 40), [2] = tr("behind", -30), [3] = tr("off", 50)}}, 300), true,
    "a lead, a car behind, one off the road")
  T.eq(RS.oncFree({tracks = {[1] = tr("oncoming", 100)}}, 300, {[1] = true}), true, "skipped (a passed car)")
  T.eq(RS.oncFree(nil, 300), false, "no picture: not free")
end)

-- 0.4.7 pass-047 item 2 (the customer, 29.11.: "Rohkea ohitus kaikkialle!"; diag.md candidate 6): bold held only
-- while no oncoming car was tracked over the need, so an oncoming stream (one car per 20-25 s on the fast road)
-- kept it off. Now a tracked oncoming car the reservation clears leaves the bold sight on; RS.check (reserveTail,
-- oncomingGap) and validate still judge it, and a bad picture (an unknown class, speed or heading) is no empty road.
T.test("reserve: bold everywhere - a tracked oncoming car RS.check clears keeps the bold sight; one it refuses "
  .. "refuses the pass", function()
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- a slow oncoming car ~250 m on (within a 400 m need): met long after the pass
  local S = traffic({car(9, 300, 1.75, -3)})
  T.eq(S.tracks[9].class, "oncoming")
  T.ok(S.tracks[9].ds < 400, "within the need: " .. tostring(S.tracks[9].ds))
  T.eq((RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)), true, "the reservation clears it")
  local free = RS.oncFree(S, 400, nil, STYLE)
  T.eq(free, true, "oncFree: it does not void the bold sight")
  T.eq(RS.sightOk(170, 300, 200, STYLE, {picAge = 0, bold = {free = free, min = 100, div = 20}}), "bold", "bold")
  -- one meeting the pass: the reservation refuses it (the pass, not the sight)
  local S2 = traffic({car(3, 200, 1.75, -20)})
  T.eq(RS.oncFree(S2, 400, nil, STYLE), true, "oncFree: free")
  local ok, why, id = RS.check(S2, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "RS.check refuses it") T.eq(why, "oncoming") T.eq(id, 3)
  -- a bad picture is still no empty road
  local bad = traffic({car(9, 300, 1.75, -3)})
  bad.tracks[9].velBad = true
  T.eq(RS.oncFree(bad, 400, nil, STYLE), false, "an unknown speed")
  bad.tracks[9].velBad, bad.tracks[9].dirBad = nil, true
  T.eq(RS.oncFree(bad, 400, nil, STYLE), false, "an unknown heading")
  bad.tracks[9].dirBad, bad.tracks[9].class = nil, nil
  T.eq(RS.oncFree(bad, 400, nil, STYLE), false, "an unknown class")
end)

-- 0.4.7 pass-047 item 3 (diag.md candidate 2, Earth 16:08: 25508 / 25942 / 26052 at 0.0-2.0 m/s, some beside the
-- road at d -2.4 .. -2.96, read as coming our way): a car slower than traffic's SLOW_V for STOPPED_S stands
-- (reserve stopped). It does not void the bold sight, RS.check names it "stopped", and it is still swept as a box
-- with oncomingGap; one that moves off is coming our way again at once.
T.test("reserve: a still car beside the road (< SLOW_V for STOPPED_S) does not void bold, is still swept as "
  .. "\"stopped\" with oncomingGap; moving off it counts again", function()
  T.eq(TR.SLOW_V, 2.5) T.eq(RS.STOPPED_S, 1)
  local prof = profile(LEFT, 15)
  local _, _, iv = RS.interval(LEFT, ego(15))
  -- a car x, y at speed v along heading h (rad), tracked at 10 Hz for dur s
  local function slow(id, x, y, v, h, dur)
    local S = TR.new(STYLE)
    local cx, cy = math.cos(h), math.sin(h)
    for i = 0, math.floor(dur * 10 + 0.5) do
      local t = i * 0.1
      TR.track(S, {{id = id, pos = {x = x + cx * v * (t - dur), y = y + cy * v * (t - dur), z = 0},
        vel = {x = cx * v, y = cy * v, z = 0}, dir = {x = cx, y = cy, z = 0}, len = 4.5, wid = 1.9, damage = 0}}, t)
    end
    TR.project(S, CENTRE, {x = 1.4, y = -1.75, z = 0, halfLen = 2.3})
    TR.classify(S)
    return S, S.tracks[id]
  end
  -- askew on the road's far edge (d ~ -2.9) at 1.5 m/s, 1.2 s: crossing, stopped
  local S, tr = slow(21, 220, 2.9, 1.5, math.rad(60), 1.2)
  T.eq(tr.class, "crossing", "askew: class crossing")
  T.eq(RS.stopped(tr), true, "stopped")
  T.eq(RS.oncFree(S, 400, nil, STYLE), true, "it does not void the bold sight (0.4.6: false)")
  T.eq((RS.check(S, LEFT, prof, ego(15), iv, STYLE, 0)), true, "far from the line: the reservation clears it")
  -- for 0.5 s only: not yet stopped
  local S1, tr1 = slow(21, 220, 2.9, 1.5, math.rad(60), 0.5)
  T.eq(RS.stopped(tr1), false, "0.5 s slow: not stopped")
  T.eq(RS.oncFree(S1, 400, nil, STYLE), false, "a crossing car within the need")
  -- moving off: the first sample over SLOW_V
  TR.track(S, {{id = 21, pos = {x = 220 + 0.2, y = 2.9 + 0.35, z = 0}, vel = {x = 2, y = 3.5, z = 0},
    dir = {x = 0.5, y = 0.87, z = 0}, len = 4.5, wid = 1.9, damage = 0}}, 1.3)
  TR.project(S, CENTRE, {x = 1.4, y = -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(RS.stopped(S.tracks[21]), false, "moved off: not stopped")
  T.eq(RS.oncFree(S, 400, nil, STYLE), false, "moved off: it counts again")
  -- facing us beside the pass line at 1 m/s (oncoming), 0.65 m / 0.5 m beyond its guardLat0 box: still swept
  -- with oncomingGap, named "stopped"
  local function beside(g)
    return slow(22, 110, 1.675 + 0.95 + STYLE.guardLat0 + g, 0.01, math.pi, 1.5)
  end
  local Sb, trb = beside(0.5)
  T.eq(trb.class, "oncoming") T.eq(RS.stopped(trb), true, "facing us, still: stopped")
  local ok, why, id = RS.check(Sb, LEFT, prof, ego(15), iv, STYLE, 0)
  T.eq(ok, false, "0.5 m: refused") T.eq(why, "stopped") T.eq(id, 22)
  T.eq((RS.check((beside(0.65)), LEFT, prof, ego(15), iv, STYLE, 0)), true, "0.65 m: accepted")
  -- askew beside the line: swept with oncomingGap too (0.4.6: no pad for a crossing car)
  -- (turned across: its near face hl 2.25 m below its centre, 0.5 m beside the body's side at y 1.675)
  local Sa = slow(23, 110, 1.675 + 0.5 + 2.25, 0.01, math.rad(90), 1.5)
  T.eq(Sa.tracks[23].class, "crossing")
  local bare = setmetatable({oncomingGap = 0}, {__index = STYLE})
  local okA = RS.check(Sa, LEFT, prof, ego(15), iv, STYLE, 0)
  local okB = RS.check(Sa, LEFT, prof, ego(15), iv, bare, 0)
  io.write(string.format("reserve: stopped askew beside the line: oncomingGap %s, bare %s\n", tostring(okA),
    tostring(okB)))
  T.eq(okA, false, "askew 0.5 m beside the line, under oncomingGap: refused")
  T.eq(okB, true, "(without the pad: free)")
end)

-- 0.4.6 D1 (Earth 10:23:44, 147.45: two "crossing" cars on side roads 41-102 m beside the road held the bold
-- sight): a crossing car far off the road is not oncoming; one near the road or about to reach it is.
T.test("reserve: oncFree - a crossing car 60 m off the road does not count; near it or reaching it, it does",
  function()
  local function cross(d, speed, dpsi, extra)
    local t = {class = "crossing", onRoad = false, ds = 150, pr = {d = d, hw = 3.8}, wid = 1.9, speed = speed,
      dpsi = dpsi}
    for k, v in pairs(extra or {}) do t[k] = v end
    return {tracks = {[1] = t}}
  end
  T.eq(RS.oncFree(cross(60, 12, 0.3), 300), true, "60 m off, 3.5 m/s sideways: free (on the pad in 12.8 s: 150 + 25 x 12.8 > 300)")
  T.eq(RS.oncFree(cross(-60, 12, 0.3), 300), true, "the other side of the road the same")
  T.eq(RS.oncFree(cross(60, 25, math.pi / 2), 300), false, "60 m off heading at the road at 25 m/s: counts "
    .. "(on the pad in 1.81 s: 150 + 25 x 1.81 < 300)")
  T.eq(RS.oncFree(cross(15, 2, 0.3), 300), false, "15 m off: counts (on the pad in 0.42 s)")
  T.eq(RS.oncFree(cross(60, 12, 0.3, {onRoad = true}), 300), false, "a crossing car on the road counts")
  T.eq(RS.oncFree(cross(60, 12, nil), 300), false, "no heading against the road: counts")
  T.eq(RS.oncFree(cross(60, 12, 0.3, {dirBad = true}), 300), false, "a heading not measured: counts")
  T.eq(RS.oncFree(cross(60, 12, 0.3, {ds = 350}), 300), true, "beyond the need as before")
end)

-- Codex review B of 0.4.6: the fixed ONC_JOIN_T (2 s) exempted a crossing car 60 m off the road heading at it
-- at 15 m/s (pad 10 + 15 x 2 = 40 m): on the road in ~3 s, an oncoming car met mid-pass if it turns our way. It
-- counts as an oncoming car at ds + max(its speed, vAssume) x its time to the pad: near the pass it holds it, far
-- along the road it does not. The Earth 10:23:44 case (147.45) stays exempt: 27974 at ds 195, 41 m off, and 27878
-- at ds 198, 102 m off (the report does not log their speeds or the need: the refusal shows oncFree's need
-- (need + SIGHT_HYST) >= 198; 210 used, each car heading straight at the road at its later speed, 14 / 11 m/s).
T.test("reserve: oncFree - a crossing car off the road counts at its ds + vAssume x its time to reach the road "
  .. "(Codex review B of 0.4.6)", function()
  local function cross(gap, ds, speed, dpsi, extra)
    -- (gap: its body's from the road's edge, hw 3.8, wid 1.9)
    local t = {class = "crossing", onRoad = false, ds = ds, pr = {d = gap + 3.8 + 0.95, hw = 3.8}, wid = 1.9,
      speed = speed, dpsi = dpsi}
    for k, v in pairs(extra or {}) do t[k] = v end
    return {tracks = {[1] = t}}
  end
  local h = math.pi / 2
  -- (60 m off at 15 m/s: on the pad in 50 / 15 = 3.33 s, at ds 150 + 25 x 3.33 = 233)
  T.eq(RS.oncFree(cross(60, 150, 15, h), 300, nil, STYLE), false, "60 m off, 15 m/s at the road, ds 150: counts")
  T.eq(RS.oncFree(cross(60, 150, 15, -h), 300, nil, STYLE), false, "heading at it from the other side the same")
  T.eq(RS.oncFree(cross(60, 220, 15, h), 300, nil, STYLE), true, "the same car at ds 220 (303 > 300): free")
  T.eq(RS.oncFree(cross(60, 150, 15, h), 300), false, "no style: vAssume's default 25")
  -- (a fast one: its own speed over vAssume, 40 m/s x 1.25 s)
  T.eq(RS.oncFree(cross(60, 245, 40, h), 300, nil, STYLE), false, "40 m/s at the road, ds 245 (295): counts")
  -- (driving along a side road parallel to ours: never on it)
  T.eq(RS.oncFree(cross(60, 150, 15, 0), 300, nil, STYLE), true, "parallel to the road: free")
  T.eq(RS.oncFree(cross(5, 320, 15, 0), 300, nil, STYLE), true, "5 m off, beyond the need: free (as any car)")
  T.eq(RS.oncFree(cross(5, 150, 15, 0), 300, nil, STYLE), false, "5 m off (within the pad): counts")
  T.eq(RS.oncFree(cross(60, 150, nil, h), 300, nil, STYLE), false, "no speed: counts")
  -- the Earth 10:23:44 case
  local T2 = cross(41, 195, 14, h)
  local b = cross(102, 198, 11, h).tracks[1]
  T2.tracks[2] = b
  T.eq(RS.oncFree(T2, 210, nil, STYLE), true, "27974 / 27878: free (195 + 25 x 2.21, 198 + 25 x 8.36 > 210)")
end)

-- Codex re-check of 0.4.6, B2': a car 45 m off the road at 25 m/s approaching it diagonally (45 deg, our way along
-- the road too) passed the bold gate and M.check, turned into the oncoming lane and touched mid-pass at 5.84 s. While
-- it reaches the pad (35 m at 17.68 m/s sideways: 1.98 s) it also comes 17.68 x 1.98 = 35 m nearer along the road:
-- an oncoming car at ds + (25 - 17.68) x 1.98 = ds + 14.5 (the formula before: ds + 49.5).
T.test("reserve: oncFree - a crossing car off the road approaching diagonally our way counts its progress along the "
  .. "road while it reaches it (Codex re-check B2' of 0.4.6)", function()
  local function cross(gap, ds, speed, dpsi)
    return {tracks = {[1] = {class = "crossing", onRoad = false, ds = ds, pr = {d = gap + 3.8 + 0.95, hw = 3.8},
      wid = 1.9, speed = speed, dpsi = dpsi}}}
  end
  local q = math.pi / 4
  T.eq(RS.oncFree(cross(45, 270, 25, 3 * q), 300, nil, STYLE), false, "45 m off, 25 m/s at 45 deg our way, ds 270: "
    .. "counts (284.5 < 300; before 319.5)")
  T.eq(RS.oncFree(cross(45, 270, 25, -3 * q), 300, nil, STYLE), false, "from the other side the same")
  T.eq(RS.oncFree(cross(45, 290, 25, 3 * q), 300, nil, STYLE), true, "the same car at ds 290 (304.5 > 300): free")
  -- (heading away along the road: no credit, as before)
  T.eq(RS.oncFree(cross(45, 270, 25, q), 300, nil, STYLE), true, "45 deg away from us, ds 270 (319.5): free")
  T.eq(RS.oncFree(cross(45, 270, 25, -q), 300, nil, STYLE), true, "the other side, away: free")
  -- (straight at the road: vAlong 0, unchanged)
  T.eq(RS.oncFree(cross(45, 270, 25, math.pi / 2), 300, nil, STYLE), true, "straight at the road, ds 270: free "
    .. "(270 + 25 x 1.4 = 305)")
  T.eq(RS.oncFree(cross(45, 260, 25, math.pi / 2), 300, nil, STYLE), false, "straight at the road, ds 260: counts (295)")
end)

-- 0.4.6 D2: SIGHT_HYST stays the start's margin (the anti-loop rule, 0.4.5 PC 5: the committed rounds check at
-- margin 0, so a start at the edge is not given up the next round). The 10:24 case: sight 135.0 for a trust
-- need needSpawn 125.8 + 10 -> no "trust" start, the committed check would hold it ("trust" at margin 0); the
-- bold rule (style.boldSightSlack) is what starts it.
T.test("reserve: sightOk - the start's SIGHT_HYST: 0.8 m short of needSpawn + SIGHT_HYST is no trust start",
  function()
  local o = {picAge = 0, margin = RS.SIGHT_HYST}
  T.eq(RS.sightOk(135.0, 400, 125.8, STYLE, o), nil, "start: no trust")
  T.eq(RS.sightOk(135.0, 400, 125.8, STYLE, {picAge = 0}), "trust", "committed round (margin 0): trust")
  T.eq(RS.SIGHT_HYST, 10, "the hysteresis kept")
end)

-- The sight scan ----------------------------------------------------------------------------------

local function rays(world)
  local cast = R.caster(world)
  local n = 0
  local fn = function(ax, ay, az, bx, by, bz)
    n = n + 1
    local dx, dy, dz = bx - ax, by - ay, bz - az
    local len = sqrt(dx * dx + dy * dy + dz * dz)
    if len < 1e-6 then return false end
    local hit = cast({x = ax, y = ay, z = az}, {x = dx / len, y = dy / len, z = dz / len}, len)
    return hit < len - 1e-3, hit
  end
  return fn, function() return n end
end

local function scan(S, path, e, need, fn, now, frames, style)
  local d
  for _ = 1, frames or 40 do
    d = RS.sightStep(S, path, e, need, fn, style or STYLE, now)
    -- (a scan's provisional edge, published while it bisects, is not its result)
    if d and not S.scan then return d end
  end
  return d
end

-- Codex 0.4.0 #5: s0 125, s1 195.3 (LEFT), the own car at 10 m/s: the need
-- 145.3 + 25 * 14.62 + 30 = 540.8 m. It used to come back as 400, and an
-- empty tracking with a clear 400 m scan accepted the reservation although
-- an oncoming car could be beyond the tracking's 400 m.
T.test("reserve: a need beyond trackRange is never met - the 400 m sight does not accept it", function()
  local S400 = setmetatable({trackRange = 400}, {__index = STYLE}) -- the tracking of Codex's case
  local prof = profile(LEFT, 10)
  local _, _, iv = RS.interval(LEFT, ego(10))
  T.ok(abs(iv.s0 - 125) < 1 and abs(iv.s1 - 195.3) < 1, string.format("the interval %.1f .. %.1f", iv.s0, iv.s1))
  local need = RS.sightNeed(iv, ego(10), prof, S400)
  T.ok(abs(need - 540.8) < 1, "the need uncapped: " .. need)
  T.eq((RS.check(traffic({}), LEFT, prof, ego(10), iv, S400, 0)), true, "no car tracked")
  local fn, count = rays(R.newWorld())
  local sight = scan(RS.sightNew(), LEFT, ego(10), need, fn, 0, 80, S400)
  T.ok(sight and abs(sight - 400) < 1e-9, "the rays reach trackRange only: " .. tostring(sight))
  T.eq(count(), RS.SIGHT_SAMPLES, "the scan over 400 m, not the need")
  T.eq(sight >= need, false, "not accepted: the sight short of the need")
  -- from the commitment (the front over the divider at 125 m from 53.7 m, 7.13 s): 145.3 + 25 * 7.49 + 30
  local needC = RS.sightNeed(iv, ego(10), prof, S400, {commit = true})
  T.ok(abs(needC - (145.3 + 25 * (14.62 - 7.13) + 30)) < 1, "from the crossing on: " .. needC)
end)

-- Senior decision 3 (24.11.): the unseen oncoming car's time counts from
-- the commitment - the divider's crossing, or earlier the point where the
-- stop before the parked car (opts.stopS) no longer fits.
T.test("reserve: sightNeed opts.commit - from the crossing, earlier from the point of no return", function()
  local prof = profile(LEFT, 10)
  local e = ego(10)
  local _, _, iv = RS.interval(LEFT, e)
  local tIn, tOut = RS.times(LEFT, prof, e, iv)
  local base = max(0, iv.s1 - e.s) + STYLE.passMargin
  local full = RS.sightNeed(iv, e, prof, STYLE)
  T.near(full, base + STYLE.vAssume * tOut, 1e-6, "no opts: the whole time")
  T.near(RS.sightNeed(iv, e, prof, STYLE, {commit = true}), base + STYLE.vAssume * (tOut - tIn), 1e-6,
    "commit: from tIn")
  -- a stop line 5 m past the divider at 7 m/s^2 after 0.5 s: no return
  -- once 10^2 > 14 (room - 5), i.e. the front 12.14 m before the line,
  -- 7.14 m before the divider (before tIn)
  local stopS = iv.s0 + 5
  local sNo = stopS - 5 - 100 / 14 -- the front where the stop stops fitting
  local tNo = (sNo - (e.s + DIMS.front)) / 10
  local c = RS.sightNeed(iv, e, prof, STYLE, {commit = true, stopS = stopS, stopA = 7, delay = 0.5})
  T.ok(tNo < tIn, "the point of no return before the crossing")
  T.near(c, base + STYLE.vAssume * (tOut - tNo), STYLE.vAssume * RS.COMMIT_DT + 1e-6, "from the point of no return")
  T.ok(c >= base + STYLE.vAssume * (tOut - tNo) - 1e-6, "never later than it (conservative)")
  -- already past it: the whole time
  local cNow = RS.sightNeed(iv, e, prof, STYLE, {commit = true, stopS = e.s + DIMS.front + 5, stopA = 7, delay = 0.5})
  T.near(cNow, full, 1e-6, "past the point of no return: the whole time")
end)

-- No deadlock: a parked car close ahead, the own car standing (the pass
-- starts from rest on an accelerating profile): the need fits in the
-- tracking's range, so a clear road accepts the pass.
T.test("reserve: from standstill behind a parked car the need fits trackRange", function()
  -- out over x 20 .. 30 past a car parked at x 30 .. 35, back by x 45
  local short = pathOf(function(x)
    if x <= 20 or x >= 45 then return 1.75 end
    if x < 25 then return 1.75 - 2.5 * (x - 20) / 5 end
    if x <= 40 then return -0.75 end
    return -0.75 + 2.5 * (x - 40) / 5
  end)
  local e = ego(0)
  local prof = SP.profile(short, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 15, v0 = 0,
    sStart = S0})
  local _, _, iv = RS.interval(short, e)
  T.ok(iv, "the pass reaches over the divider")
  local need = RS.sightNeed(iv, e, prof, STYLE)
  T.ok(need < STYLE.trackRange - RS.SIGHT_MOVE, "the need " .. need .. " < trackRange")
  local sight = scan(RS.sightNew(), short, e, STYLE.trackRange, rays(R.newWorld()), 0, 80)
  T.ok(sight and sight >= need, "accepted: sight " .. tostring(sight))
end)

T.test("reserve: sightStep - a straight road sees the whole need; unknown until the scan is done", function()
  local fn, count = rays(R.newWorld())
  local S = RS.sightNew()
  T.eq(RS.sightStep(S, LEFT, ego(15), 200, fn, STYLE, 0), nil, "one frame: unknown = no sight")
  T.eq(count(), STYLE.sightRays, "sightRays rays a call")
  local d = scan(S, LEFT, ego(15), 200, fn, 0)
  T.ok(d and abs(d - 200) < 1e-9, "all clear: the need " .. tostring(d))
  T.eq(count(), 40, "200 m at 5 m: 40 rays")
end)

-- Codex 0.4.2 review: the targets clamp to the path's end, and the scan
-- used to report the whole need as seen (a 300 m path, a 600 m need: 600 m
-- of sight, a 421 m pass need accepted over the unseen stretch beyond it).
local function straightTo(xEnd)
  local nodes = {}
  for x = -50, xEnd, 5 do nodes[#nodes + 1] = {x = x, y = -1.75, z = 0, hw = HW} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
  return path
end

T.test("reserve: sightStep - the sight never reaches past the path's end", function()
  local fn, count = rays(R.newWorld())
  local short = straightTo(250) -- 300 m, the car at 50 m: 250 m ahead
  T.ok(abs(short.length - 300) < 1e-6, "300 m: " .. short.length)
  local S = RS.sightNew()
  local d = scan(S, short, ego(17.5), 600, fn, 0, 80)
  T.ok(d and d <= short.length - S0 + 1e-6, "no more than the path ahead: " .. tostring(d))
  T.eq(d >= 421, false, "a 421 m need is not met")
  T.ok(count() <= RS.SIGHT_SAMPLES, "the rays over the path ahead only")
  -- the short path's result is not reused for the longer path's need
  local long = straightTo(650) -- 700 m
  T.eq(RS.sightStep(S, long, ego(17.5), 600, fn, STYLE, 0.05), d, "the old result meanwhile")
  local d2
  for _ = 1, 80 do
    d2 = RS.sightStep(S, long, ego(17.5), 600, fn, STYLE, 0.05)
    if not S.scan then break end
  end
  T.ok(d2 and abs(d2 - 600) < 1e-9, "then the long path's 600 m: " .. tostring(d2))
  -- a 421 m need on the 700 m path: as before
  d = scan(RS.sightNew(), long, ego(17.5), 421, fn, 0, 80)
  T.ok(d and abs(d - 421) < 1e-9, "the whole 421 m: " .. tostring(d))
  -- the car past the end: nothing ahead to see
  local e = ego(17.5)
  e.s = short.length + 5
  T.eq(scan(RS.sightNew(), short, e, 600, fn, 0, 2), 0, "past the end: 0")
end)

-- 0.4.5 PC 1 (PB Q1: the evening drive at 41 fps): a clear 600 m scan takes 48 rays, 6 frames at 8 rays a frame,
-- 4.9 m at 40 m/s; with a 5 m SIGHT_MOVE its result was dropped the frame after it was done and the next scan began
-- from scratch, so the sight was unknown about 5 frames in 6 (no pass above about 34 m/s). Now every frame after the
-- first scan has a result, never past what a scan saw (less the travel).
T.test("reserve: sightStep - a 600 m scan at 40 m/s and 41 fps keeps a result every frame", function()
  local fn, count = rays(R.newWorld())
  local path = straightTo(900)
  local style = setmetatable({trackRange = 600}, {__index = STYLE})
  local S, dt, v = RS.sightNew(), 1 / 41, 40
  local first, gaps, worst, low = nil, 0, -math.huge, math.huge
  for f = 0, 123 do -- 3 s
    local e = ego(v)
    e.s = S0 + v * dt * f
    local d = RS.sightStep(S, path, e, 600, fn, style, dt * f)
    if d then
      first = first or f
      worst, low = max(worst, d - (path.length - e.s)), math.min(low, d)
    elseif first then
      gaps = gaps + 1
    end
  end
  io.write(string.format("reserve: 600 m at 40 m/s, 41 fps: first result at frame %s, %d unknown frames after it, "
    .. "the least sight %.1f m, %.2f rays a frame\n", tostring(first), gaps, low, count() / 124))
  T.ok(first ~= nil and first <= 6, "a result after the first scan: frame " .. tostring(first))
  T.eq(gaps, 0, "no unknown frame after it")
  T.ok(low >= 600 - RS.SIGHT_MOVE - 1e-6, "the sight at least the need less SIGHT_MOVE: " .. low)
  T.ok(worst <= 1e-6, "never past the path's end")
  -- (PC fix 1: SIGHT_MOVE back to 5 m, the scan done in time with more rays at speed: 16 a frame here, 3 frames)
  T.ok(count() <= 2 * style.sightRays * 124, "at most twice sightRays a frame")
end)

-- 0.4.5 PC fix 1 (Codex on a83173f): SIGHT_MOVE 15 kept a result 7 m on (108.6 m) where a fresh scan gave 46.9 m
-- behind a crest that rose into the view, and a bold start was accepted on the old result. The car comes down a
-- 6 m drop (x 0 .. 10) at 40 m/s and 41 fps towards a 2 m hump at x 40: clear 300 m from the top, cut at ~58 m from
-- x 7 on. Every frame's sight is at most what a scan begun within SIGHT_MOVE m back saw (less the travel), so no
-- frame past the cut is bold on the top's clear result; a result kept 7 m on is never returned.
T.test("reserve: sightStep - a crest rising into the view: no bold sight on a result from 7 m back", function()
  local fn = rays(R.newWorld())
  local nodes = {}
  for x = -50, 800, 2 do
    local z = x < 0 and 6 or x < 10 and 6 * (1 - x / 10) or 0
    local u = (x - 40) / 25
    if abs(u) < 1 then z = z + 2 * (1 - u * u) end
    nodes[#nodes + 1] = {x = x, y = -1.75, z = z, hw = HW}
  end
  local hill = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(hill.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
  local function at(s)
    local e = ego(40)
    e.s = s
    return e
  end
  -- (a start's test: need 350, needSpawn 320, floor 280, nothing oncoming; the margin SIGHT_HYST)
  local style = setmetatable({trackRange = 400, sightTrust = true, boldSightSlack = 40}, {__index = STYLE})
  local function boldAt(d)
    return RS.sightOk(d, 350, 320, style, {picAge = 0, margin = RS.SIGHT_HYST,
      bold = {free = true, min = 100, div = 30}}) == "bold"
  end
  local top = scan(RS.sightNew(), hill, at(S0), 300, fn, 0, 80)
  local cut = scan(RS.sightNew(), hill, at(S0 + 7), 300, fn, 0, 80)
  T.ok(top and top >= 300 - 1e-6 and boldAt(top), "clear and bold from the top: " .. tostring(top))
  T.ok(cut and cut < 60 and not boldAt(cut), "a fresh scan 7 m on is cut by the crest: " .. tostring(cut))
  -- the top's result, 7 m on in one call: never the old 293 m
  local S1 = RS.sightNew()
  scan(S1, hill, at(S0), 300, fn, 0, 80)
  local d7 = RS.sightStep(S1, hill, at(S0 + 7), 300, fn, style, 0.17)
  T.ok(d7 == nil or d7 <= cut + 1e-6, "7 m on: unknown or the new scan's: " .. tostring(d7))
  T.ok(not boldAt(d7), "no bold start on it")
  -- streamed frames from x -4 to 20
  local S, dt, v = RS.sightNew(), 1 / 41, 40
  local fresh, bad, boldCut = {}, nil, 0
  for f = 0, 25 do
    local s = S0 - 4 + v * dt * f
    fresh[f] = scan(RS.sightNew(), hill, at(s), 300, fn, 0, 80)
    local d = RS.sightStep(S, hill, at(s), 300, fn, style, dt * f)
    -- the most a scan begun within SIGHT_MOVE m back saw, less the travel since
    local most = -math.huge
    for j = 0, f do
      local sj = S0 - 4 + v * dt * j
      if s - sj <= RS.SIGHT_MOVE + 1e-9 then most = max(most, fresh[j] - (s - sj)) end
    end
    if d and d > most + 1e-6 and not bad then bad = string.format("x %.1f: %.1f > %.1f", s - S0, d, most) end
    if d and most < 280 and boldAt(d) then boldCut = boldCut + 1 end
  end
  T.eq(bad, nil, "every frame within what a scan SIGHT_MOVE m back saw")
  T.eq(boldCut, 0, "no bold frame past the cut")
end)

-- Codex 0.4.2 review: the result was kept for the car's place only, so at
-- the same place a changed route's path was answered with the old route's
-- sight (400 m on the straight for a route turning off behind a wall, a
-- fresh scan 79 m) without a ray cast. Its geometry is compared now.
T.test("reserve: sightStep - a result holds for another path only while its geometry is the same", function()
  local world = R.newWorld()
  -- a wall left of the straight, across the turning route (x 130-135, y 15-60)
  R.addBox(world, {min = {x = 130, y = 15, z = 0}, max = {x = 135, y = 60, z = 3}})
  local fn, count = rays(world)
  local straight = straightTo(650)
  local S = RS.sightNew()
  local d = scan(S, straight, ego(17.5), 400, fn, 0, 80)
  T.ok(d and abs(d - 400) < 1e-9, "the straight seen 400 m: " .. tostring(d))
  -- the same road built again (a new window): the result holds, no ray
  local n = count()
  T.eq(RS.sightStep(S, straightTo(650), ego(17.5), 400, fn, STYLE, 0.05), d, "the same geometry: the result")
  T.eq(count(), n, "no ray cast")
  -- at the same place a route turning left at x 100 (45 degrees, behind the wall)
  local nodes = {}
  for x = -50, 100, 5 do nodes[#nodes + 1] = {x = x, y = -1.75, z = 0, hw = HW} end
  for i = 1, 120 do nodes[#nodes + 1] = {x = 100 + 5 * i, y = -1.75 + 5 * i, z = 0, hw = HW} end
  local turn = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(turn.pts) do p.dev, p.hw, p.lf, p.lb = 1.75, HW, 1, 1 end
  local first = RS.sightStep(S, turn, ego(17.5), 400, fn, STYLE, 0.05)
  T.ok(first == nil or first < 150, "not the straight's 400 m: " .. tostring(first))
  T.ok(count() > n, "rays cast for the new route")
  local d2 = first
  for _ = 1, 80 do
    if d2 then break end
    d2 = RS.sightStep(S, turn, ego(17.5), 400, fn, STYLE, 0.05)
  end
  local fresh = scan(RS.sightNew(), turn, ego(17.5), 400, fn, 0.05, 80)
  T.ok(fresh and fresh < 150, "a fresh scan of the turn is short: " .. tostring(fresh))
  T.ok(d2 and abs(d2 - fresh) < 1e-9, "the new route's own sight: " .. tostring(d2) .. " vs " .. tostring(fresh))
end)

-- Codex P3 review #1: a new scan that finds a blocked sample makes the
-- result in force at most its last clear sample at once (the old result,
-- 200 m, was returned until the bisection had finished).
T.test("reserve: sightStep - a new scan's first blocked sample caps the old result at once", function()
  local S = RS.sightNew()
  local e = ego(15)
  local d0 = scan(S, straightTo(650), e, 200, rays(R.newWorld()), 0)
  T.ok(d0 and abs(d0 - 200) < 1e-9, "all clear first: " .. tostring(d0))
  local world = R.newWorld()
  R.addBox(world, {min = {x = 38, y = 0, z = 0}, max = {x = 39, y = 4, z = 3}})
  local fn = rays(world)
  -- (half SIGHT_AGE later: a new scan; its 8 rays reach the blocked 40 m sample. PC fix 1: a frame 20 ms
  -- before, so the call's time is a frame's, not a 0.26 s jump that casts SIGHT_RAYS_MAX times the rays)
  RS.sightStep(S, straightTo(650), e, 200, fn, STYLE, RS.SIGHT_AGE / 2 - 0.01)
  local d = RS.sightStep(S, straightTo(650), e, 200, fn, STYLE, RS.SIGHT_AGE / 2 + 0.01)
  T.ok(S.scan and S.scan.hi, "the bisection is still to come")
  T.ok(d and d <= 38, "at once no more than the new scan proved: " .. tostring(d))
  local d2 = scan(S, straightTo(650), e, 200, fn, RS.SIGHT_AGE / 2 + 0.02)
  T.ok(d2 and d2 >= d and d2 <= 38, "refined by the bisection, below the wall: " .. tostring(d2))
end)

-- Codex P3 review #3: at 24 m/s and 40 ms frames a 600 m scan (48 samples,
-- 8 rays a frame) hits on its 48th sample in its 6th frame; in the 7th the
-- car is 5.76 m on and the scan is dropped before its bisection. It used to
-- start again and never return; its provisional edge is the result now.
T.test("reserve: sightStep - a scan dropped while it bisects leaves its provisional edge", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = 599, y = 0, z = 0}, max = {x = 600, y = 4, z = 3}})
  local fn = rays(world)
  local path = straightTo(700)
  local style = setmetatable({trackRange = 600}, {__index = STYLE})
  local S, got, worst = RS.sightNew(), 0, -math.huge
  for f = 0, 40 do
    local e = ego(24)
    e.s = S0 + 24 * 0.04 * f
    local d = RS.sightStep(S, path, e, 600, fn, style, 0.04 * f)
    if d then
      got = got + 1
      worst = math.max(worst, d - (599 - (e.s - S0)))
    end
  end
  T.ok(got > 0, "a result at all: " .. got)
  T.ok(worst <= 1e-6, "never past the obstacle: " .. worst)
end)

-- Codex P3 review #4 (no change: already so): two obstacles, a target
-- hidden between two probes stays unseen, as between two grid samples; the
-- bisection moves the result only to a target probed clear below every
-- blocked one probed. Targets hidden at x 63 .. 64 and from 70 on.
T.test("reserve: sightStep - bisection with two obstacles: only probed clear targets below every blocked one", function()
  local probes = {}
  local fn = function(_, _, _, bx)
    local blocked = (bx >= 63 and bx < 64) or bx >= 70
    probes[#probes + 1] = {x = bx, blocked = blocked}
    return blocked, nil
  end
  local d = scan(RS.sightNew(), straightTo(650), ego(15), 200, fn, 0)
  local minBlocked, clearAt = math.huge, false
  for _, p in ipairs(probes) do
    if p.blocked then minBlocked = math.min(minBlocked, p.x) end
  end
  for _, p in ipairs(probes) do
    if not p.blocked and abs(p.x - d) < 1e-6 then clearAt = true end
  end
  T.ok(d and d >= 65 and d < minBlocked, "the grid's last clear (65) or more, under the nearest blocked probe: "
    .. tostring(d) .. " < " .. minBlocked)
  T.ok(clearAt, "the result is a target probed clear: " .. tostring(d))
end)

-- Codex P3 review #5: the car's travel along a hill is its 3D arc (the XY
-- chord left 96.4 m of a 100 m result after 4 m up a 1:2 slope); a result
-- for the other side's lane is unknown.
T.test("reserve: sightStep - the travel is the 3D arc on a hill; another rhd's result is unknown", function()
  local nodes = {}
  for x = -50, 400, 5 do nodes[#nodes + 1] = {x = x, y = -1.75, z = 0.5 * x, hw = HW} end
  local hill = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(hill.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
  local S, fn = RS.sightNew(), rays(R.newWorld())
  local e = ego(10)
  e.s = 60
  local d0 = scan(S, hill, e, 100, fn, 0)
  T.ok(d0 and abs(d0 - 100) < 1e-6, "all clear: " .. tostring(d0))
  -- (PC fix 1: 2 m on, the result still fresh; 4 m on began a new scan that the 4 m call's rays finish at once)
  local e2 = ego(10)
  e2.s = 62
  local d = RS.sightStep(S, hill, e2, 100, fn, STYLE, 0.01)
  T.ok(d and d <= 98 + 1e-6, "less the 2 m along the path (the XY chord 1.79 m): " .. tostring(d))
  local flat = straightTo(650)
  local S2 = RS.sightNew()
  T.ok(scan(S2, flat, ego(15), 200, fn, 0), "a result for rhd false")
  T.eq(RS.sightStep(S2, flat, ego(15), 200, fn, STYLE, 0.01, {rhd = true}), nil, "for rhd true: unknown")
end)

-- Codex P3 review #6: ceil(need / step - 1e-9) may end the grid a hair
-- short of the need; the last target is the need itself.
T.test("reserve: sightStep - the last target is the need itself", function()
  local far = 0
  local fn = function(_, _, _, bx)
    far = math.max(far, bx)
    return false, nil
  end
  local need = 50.000000001
  local d = scan(RS.sightNew(), straightTo(650), ego(15), need, fn, 0)
  T.ok(d and d <= far + 1e-11, "never past the farthest target: " .. tostring(d) .. " vs " .. far)
  T.ok(abs(d - need) < 1e-12, "the whole need: " .. tostring(d))
end)

T.test("reserve: sightStep - a wall beside the oncoming lane cuts the sight short", function()
  local world = R.newWorld()
  -- a wall at x 60 .. 61 over y 0 .. 4 (the left lane and its edge), 3 m high
  R.addBox(world, {min = {x = 60, y = 0, z = 0}, max = {x = 61, y = 4, z = 3}})
  local fn = rays(world)
  local d = scan(RS.sightNew(), LEFT, ego(15), 200, fn, 0)
  T.ok(d and d > 55 and d < 70, "blocked past the wall: " .. tostring(d))
end)

-- 0.4.4 play test 28.11. (66 pass skips "sight"): the first blocked sample
-- on the 5-12.5 m grid used to give d - 0.5 step, past a wall just beyond
-- the last clear sample and well short of one just before the blocked one.
-- The bisection gives the farthest target seen clear, and the result keeps
-- its blocker. A wall across the oncoming lane at x w .. w + 1 (y 0 .. 4)
-- blocks exactly the targets at x >= w (the straight, the car at x 0).
T.test("reserve: sightStep - the first blocked sample is bisected; the result names its blocker", function()
  for _, w in ipairs({60.2, 64.9}) do
    local world = R.newWorld()
    R.addBox(world, {min = {x = w, y = 0, z = 0}, max = {x = w + 1, y = 4, z = 3}})
    local fn, count = rays(world)
    local S = RS.sightNew()
    local d = scan(S, straightTo(650), ego(15), 200, fn, 0)
    local tag = string.format("wall at %.1f: ", w)
    -- samples every 5 m: 60 clear, 65 blocked, then 3 halves
    T.ok(d and d <= w, tag .. "never past a target seen clear " .. tostring(d))
    T.ok(d >= (w < 61 and 60 or 65) - 1, tag .. "within 1 m of the edge " .. tostring(d))
    T.eq(count(), 13 + RS.SIGHT_BISECT, tag .. "13 samples and the halves")
    local b = RS.sightBlock(S)
    T.ok(b and b.why == "ray", tag .. "a ray's blocker")
    T.ok(b.d > d and b.d <= 65, tag .. "the nearest blocked target " .. tostring(b.d))
    T.ok(abs(b.at - w) < 0.1, tag .. "the hit's foot at the wall " .. tostring(b.at))
    T.ok(b.lat < -3 and b.lat > -3.6, tag .. "left of the path, over the oncoming lane " .. tostring(b.lat))
    T.ok(b.h > 1.2 and b.h < 1.31, tag .. "at the sight's height " .. tostring(b.h))
  end
  local S = RS.sightNew()
  T.ok(scan(S, straightTo(650), ego(15), 200, rays(R.newWorld()), 0), "all clear")
  T.eq(RS.sightBlock(S), nil, "all clear: no blocker")
end)

-- A narrow ridge in the path's z at x 100 (a crest): the line of sight to
-- the target at x 105 runs 0.1 m under its top; the castRayStatic of the
-- fake world (its ground flat at 0) does not hit it.
T.test("reserve: sightStep - a crest's blocker is the path's surface (\"crest\")", function()
  -- (the path is resampled along its slopes: the ridge's top found in a
  -- few rounds, from the steepest sample seen from the eye)
  local se, ez = S0 + DIMS.front / 2, RS.SIGHT_EYE -- the eye
  local top, ridge = 1.4, nil
  for _ = 1, 12 do
    local nodes = {}
    for x = -50, 650, 5 do nodes[#nodes + 1] = {x = x, y = -1.75, z = x == 100 and top or 0, hw = HW} end
    ridge = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
    local de, bz = S0 + 105 - se, P.pointAt(ridge, S0 + 105).z + RS.SIGHT_TARGET
    local best, h = -math.huge, 0
    for _, p in ipairs(ridge.pts) do
      local dp = p.s - se
      if dp > RS.CREST_MIN and p.s < S0 + 105 and (p.z - ez) / dp > best then
        best, h = (p.z - ez) / dp, ez + (bz - ez) * dp / de - p.z
      end
    end
    top = top + (h + 0.1)
  end
  for _, p in ipairs(ridge.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
  local fn, count = rays(R.newWorld())
  local S = RS.sightNew()
  local d = scan(S, ridge, ego(15), 200, fn, 0)
  T.ok(d and d < 105 and d >= 104, "cut at the ridge, within 1 m of the blocked sample " .. tostring(d))
  local b = RS.sightBlock(S)
  T.ok(b and b.why == "crest", "the path's surface: " .. tostring(b and b.why))
  T.ok(abs(b.d - 105) < 1e-6, "the sample at 105 m " .. tostring(b.d))
  T.ok(abs(b.at - 100) < 0.5, "the ridge at ~100 m " .. tostring(b.at))
  T.ok(abs(b.h + 0.1) < 1e-3, "0.1 m under it " .. tostring(b.h))
  T.eq(b.lat, nil, "no ray hit")
  T.ok(count() > 0, "rays cast for the clear samples")
end)

-- Customer decision 28.11.: the target is a car's roof (1.3 m). A bank
-- 1.1 m high beside the inside edge of a left-hand bend (R 60 m, the
-- oncoming lane inside it) hid a 1.0 m target from the 1.2 m eye; a roof
-- shows over it.
T.test("reserve: sightStep - a 1.1 m roadside bank does not hide the 1.3 m target", function()
  local RC, OWN = 60, 61.75 -- the road's centre radius, the own lane's
  local nodes = {}
  for x = -50, 0, 5 do nodes[#nodes + 1] = {x = x, y = -1.75, z = 0, hw = HW} end
  for i = 1, 40 do
    local a = i * 5 / OWN
    nodes[#nodes + 1] = {x = OWN * math.sin(a), y = RC - OWN * math.cos(a), z = 0, hw = HW}
  end
  local bend = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(bend.pts) do p.dev, p.hw, p.lf, p.lb = 1.75, HW, 1, 1 end
  -- the bank from 0.5 m beyond the inside edge (radius 56.5)
  local world = R.newWorld({ground = function(x, y)
    return x > 5 and sqrt(x * x + (y - RC) ^ 2) < RC - HW - 0.5 and 1.1 or 0
  end})
  local fn = rays(world)
  T.eq(RS.SIGHT_TARGET, 1.3, "a car's roof")
  local d = scan(RS.sightNew(), bend, ego(15), 150, fn, 0, 80)
  T.ok(d and abs(d - 150) < 1e-9, "1.3 m: the whole need over the bank " .. tostring(d))
  RS.SIGHT_TARGET = 1.0
  local S = RS.sightNew()
  local low = scan(S, bend, ego(15), 150, fn, 0, 80)
  RS.SIGHT_TARGET = 1.3
  T.ok(low and low < 100, "1.0 m (before): hidden by the bank " .. tostring(low))
  local b = RS.sightBlock(S)
  T.ok(b and b.why == "ray" and b.lat < -HW - 1.75, "a ray hit beyond the inside edge " .. tostring(b and b.lat))
  T.ok(b.h > 1 and b.h <= 1.1 + 1e-3, "on the bank's top " .. tostring(b.h))
end)

-- LEFT's line over a height profile z(x) (no rays hit: the fake world is empty).
local function hillOf(zFn)
  local nodes = {}
  for x = -50, 800, 5 do nodes[#nodes + 1] = {x = x, y = -pass(1.75, -0.75)(x), z = zFn(x), hw = HW} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = -p.y, HW, 1, 1 end
  return path
end

T.test("reserve: sightStep - a crest in the path's z hides what lies beyond it; an even slope does not", function()
  local fn = rays(R.newWorld())
  -- 8 m up over x 100 .. 150, down again by x 200
  local hill = hillOf(function(x)
    if x <= 100 or x >= 200 then return 0 end
    return 4 * (1 - math.cos(math.pi * (x - 100) / 50))
  end)
  local d = scan(RS.sightNew(), hill, ego(15), 300, fn, 0, 80)
  T.ok(d and d > 150 and d < 185, "cut just beyond the crest at 150 m: " .. tostring(d))
  local slope = hillOf(function(x) return 0.05 * math.max(0, x) end)
  d = scan(RS.sightNew(), slope, ego(15), 300, fn, 0, 80)
  T.ok(d and abs(d - 300) < 1e-9, "an even 5 % slope: the whole need " .. tostring(d))
end)

T.test("reserve: sightStep - the result holds SIGHT_AGE s and SIGHT_MOVE m, then it is unknown", function()
  local fn, count = rays(R.newWorld())
  local S = RS.sightNew()
  T.ok(scan(S, LEFT, ego(15), 100, fn, 0), "measured")
  local n = count()
  T.eq(RS.sightStep(S, LEFT, ego(15), 100, fn, STYLE, 0.2), 100, "0.2 s later: kept")
  T.eq(count(), n, "no rays for a fresh result")
  -- 3 m on: kept, less the travel
  local e = ego(15)
  e.s = S0 + 3
  local d = RS.sightStep(S, LEFT, e, 100, fn, STYLE, 0.2)
  T.ok(d and abs(d - 97) < 1e-6, "3 m on: 97 " .. tostring(d))
  -- older than 0.5 s with no new scan done: unknown
  local S2 = RS.sightNew()
  scan(S2, LEFT, ego(15), 200, fn, 0)
  T.eq(RS.sightStep(S2, LEFT, ego(15), 200, fn, STYLE, 0.6), nil, "0.6 s: stale, the new scan not done")
  T.ok(scan(S2, LEFT, ego(15), 200, fn, 0.6), "and measured again")
  -- SIGHT_MOVE + 1 m on: unknown
  local S3 = RS.sightNew()
  scan(S3, LEFT, ego(15), 200, fn, 0)
  e = ego(15)
  e.s = S0 + RS.SIGHT_MOVE + 1
  T.eq(RS.sightStep(S3, LEFT, e, 200, fn, STYLE, 0.1), nil, (RS.SIGHT_MOVE + 1) .. " m on: stale")
  -- a larger need than measured: the old (smaller) result until the new scan is done
  local S4 = RS.sightNew()
  scan(S4, LEFT, ego(15), 100, fn, 0)
  T.eq(RS.sightStep(S4, LEFT, ego(15), 200, fn, STYLE, 0.05), 100, "the measured 100 m meanwhile")
  T.eq(scan(S4, LEFT, ego(15), 200, fn, 0.05, 40) >= 100, true, "then")
  T.eq(#E.leaks(env), 0, "no leaked globals")
end)
