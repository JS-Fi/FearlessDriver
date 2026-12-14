-- fearless/cross (docs/v0.4-traffic-plan.md 3.9, 10.10, 10.12): the crossing
-- cars' conflict zones on the own path and the go / yield / late decision with
-- its release and lock, pure: a straight road north along x = 0 (one lane each
-- way, hw 3.5), the own driving path in the right lane (x = 1.75, s = y + 100),
-- the own rear axle at y = 0 (s 100), traffic state built with fearless/traffic
-- track / project / classify as fearless_vtraffic does. A crossing car drives
-- east at 15 m/s unless told otherwise: its box is across the path, so the
-- corridor's half-width is 0.95 (own) + hl(t) + crossPad 1 with hl(t) = 2.25 +
-- UNC_LON v t, and its s-extent hw(t) + 1 with hw(t) = 0.95 + 0.5 + 0.15 t.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local CR = env.require("fearless/cross")
local GD = env.require("fearless/guard")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local SP = env.require("fearless/speed")
local STY = env.require("fearless/style")

local abs, sqrt, sin, cos, asin, acos = math.abs, math.sqrt, math.sin, math.cos, math.asin, math.acos
local STYLE = STY.fearless

local function near(a, b, tol, msg)
  T.ok(type(a) == "number" and abs(a - b) <= tol, string.format("%s: %s vs %.4f", msg, tostring(a), b))
end

local CENTRE = {}
for y = -100, 600, 5 do CENTRE[#CENTRE + 1] = {x = 0, y = y, z = 0, hw = 3.5, lf = 1, lb = 1} end
local PATH
do
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = 3.5} end
  PATH = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end
local S0 = 100
local DIMS = {front = 3.6, rear = 1.0, halfWidth = 0.95}
local STOP_A = 8
local DELAY = GD.REACT + STYLE.obsDelay -- 0.35 s

local function profile(v, s0, v0)
  return SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3), vMax = v,
    v0 = v0 or v, sStart = s0 or S0})
end

local function car(id, x, y, vx, vy, o)
  o = o or {}
  local v = sqrt(vx * vx + vy * vy)
  local hx, hy = 1, 0
  if v > 0 then hx, hy = vx / v, vy / v end
  if o.hx then hx, hy = o.hx, o.hy end
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = vy, z = 0}, dir = {x = hx, y = hy, z = 0},
    len = 4.5, wid = 1.9, damage = 0}
end

-- Traffic state from one or more observations ({list, now}).
local function traffic(...)
  local S = TR.new(STYLE)
  for _, obs in ipairs({...}) do TR.track(S, obs[1], obs[2]) end
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

local function ego(v, s, v0)
  s = s or S0
  return {path = PATH, prof = profile(v, s, v0), s = s, v = v0 or v, dims = DIMS, stopA = STOP_A}
end

local function zonesOf(S, e, opts) return CR.zones(S, PATH, e, STYLE, opts) end

local function tOfFor(e)
  local _, info = GD.egoTrack(PATH, e.prof, e.s, e.v, DIMS, TR.CROSS_T)
  return info.tOf
end

-- The analytic stay of a car driving east from x0 at v across x = 1.75.
local function stay(x0, v)
  local k = TR.UNC_LON * v
  return (-2.45 - x0) / (v + k), (5.95 - x0) / (v - k)
end

-- Zones ------------------------------------------------------------------------------------------

T.test("cross: a car crossing at 90 degrees gives its corridor stay and the path's s it covers", function()
  local S = traffic({{car("c", -40, 43, 15, 0)}, 0})
  T.eq(S.tracks.c.class, "crossing", "classified crossing")
  local zs = zonesOf(S, ego(15))
  T.eq(#zs, 1, "one zone")
  local z = zs[1]
  local tin, tout = stay(-40, 15)
  near(z.tAin, tin, 0.01, "tAin")
  near(z.tAout, tout, 0.01, "tAout")
  local ext = 0.95 + TR.UNC_LAT0 + TR.UNC_LAT_RATE * tout + STYLE.crossPad
  near(z.sIn, 143 - ext, 0.05, "sIn")
  near(z.sOut, 143 + ext, 0.05, "sOut")
  T.eq(z.id, "c", "id")
end)

T.test("cross: no zone behind the own rear end, beyond the horizon or for a car already gone", function()
  T.eq(#zonesOf(traffic({{car("b", -30, -10, 15, 0)}, 0}), ego(15)), 0, "crossing behind the own car")
  local S = traffic({{car("f", -60, 80, 15, 0)}, 0})
  T.eq(#zonesOf(S, ego(15)), 1, "within CROSS_T")
  T.eq(#zonesOf(S, ego(15), {horizon = 3}), 0, "entering after a 3 s horizon")
  local G = traffic({{car("g", 12, 43, 15, 0)}, 0})
  T.eq(#zonesOf(G, ego(15)), 0, "already across and driving away")
end)

-- (vii) a fast car between two 0.5 s samples
T.test("cross: a 30 m/s car between two 0.5 s samples is found", function()
  local S = traffic({{car("f", -21, 50, 30, 0)}, 0})
  local tr = S.tracks.f
  T.eq(tr.class, "crossing", "classified crossing")
  -- at 0.5 s and 1.0 s its box is out of the corridor on either side
  for _, t in ipairs({0.5, 1.0}) do
    local b = TR.predict(S, tr, t)
    T.ok(abs(b.x - 1.75) > 0.95 + b.hl + STYLE.crossPad, "out at " .. t .. " s: x " .. b.x)
  end
  local zs = zonesOf(S, ego(15))
  T.eq(#zs, 1, "found")
  local tin, tout = stay(-21, 30)
  near(zs[1].tAin, tin, 0.01, "tAin")
  near(zs[1].tAout, tout, 0.01, "tAout")
end)

-- (viii) a turning car: the zone from its arc, not from its straight line
T.test("cross: a car turning at 0.4 rad/s gives its zone on the arc", function()
  local v, w = 15, 0.4
  local h = w * 0.1
  local S = traffic({{car("t", -30, 30, v, 0)}, 0},
    {{car("t", -28.5, 30, v * cos(h), v * sin(h))}, 0.1})
  local tr = S.tracks.t
  T.eq(tr.class, "crossing", "classified crossing")
  near(tr.omega, w, 1e-6, "omega")
  -- the arc's centre crosses x = 1.75 at y = yArc (radius v / w)
  local r = v / w
  local a = asin(sin(h) + (1.75 - tr.x) / r)
  T.ok(a - h < w * TR.OMEGA_T, "crossing within the turn's 3 s")
  local yArc = tr.y - r * (cos(a) - cos(h))
  local yLine = tr.y + (1.75 - tr.x) * math.tan(h)
  local zs = zonesOf(S, ego(15))
  T.eq(#zs, 1, "one zone")
  local z = zs[1]
  T.ok(z.sIn < yArc + 100 and z.sOut > yArc + 100, string.format("the arc's crossing %.1f in [%.1f, %.1f]",
    yArc + 100, z.sIn, z.sOut))
  T.ok(z.sIn > yLine + 100 + 5, string.format("not the straight line's %.1f: sIn %.1f", yLine + 100, z.sIn))
  T.ok(acos(cos(a)) > 0.9, "it crosses at an angle") -- the box's extent along the path grows with it
end)

-- Decisions --------------------------------------------------------------------------------------

local function planOf(S, e, prev) return CR.plan(S, e, STYLE, prev) end

-- (i)
T.test("cross: the own car clearly passes first -> go before", function()
  local S = traffic({{car("c", -80, 40, 15, 0)}, 0})
  local e = ego(15)
  local res = planOf(S, e)
  local d = res.byId.c
  T.ok(d, "decided")
  T.eq(d.action, "go", "go")
  T.eq(d.why, "before", "before")
  T.ok(d.tOut + STYLE.crossGap <= d.tAin, "the own rear end leaves crossGap before it enters")
  T.eq(res.stopS, nil, "no stop")
end)

-- (ii)
T.test("cross: the crossing car gets there first -> yield, stopS before the zone", function()
  local S = traffic({{car("c", -40, 43, 15, 0)}, 0})
  local e = ego(15)
  local res = planOf(S, e)
  local d = res.byId.c
  T.eq(d.action, "yield", "yield")
  near(d.stopS, d.sIn - DIMS.front - 1 - 15 * 0.35, 0.1, "stopS = sIn - front - 1 - v 0.35")
  near(DELAY, 0.35, 1e-9, "the delay")
  T.ok(d.stopS - S0 >= 15 * 15 / (2 * STOP_A), "the stop fits")
  T.eq(res.stopS, d.stopS, "binding")
  T.eq(res.id, "c", "binding id")
  -- the same through decide with the departure profile's tOf
  local z = zonesOf(S, e)[1]
  local dd = CR.decide(z, tOfFor(e), e, STYLE, nil)
  T.eq(dd.action, "yield", "decide: yield")
  near(dd.stopS, d.stopS, 1e-9, "decide: the same stop")
end)

-- (iii)
T.test("cross: the own car arrives after it -> go after without a stop", function()
  local S = traffic({{car("c", -15, 60, 15, 0)}, 0})
  local res = planOf(S, ego(15))
  local d = res.byId.c
  T.eq(d.action, "go", "go")
  T.eq(d.why, "after", "after")
  T.ok(d.tIn >= d.tAout + STYLE.crossGap, "the front arrives crossGap after it leaves")
  T.eq(res.stopS, nil, "no stop")
end)

-- (iv)
T.test("cross: near and fast, the stop does not fit -> late, no stop", function()
  local S = traffic({{car("c", -20, 20, 15, 0)}, 0})
  local res = planOf(S, ego(25))
  local d = res.byId.c
  T.eq(d.action, "late", "late")
  T.eq(d.why, "late", "why late")
  T.eq(d.stopS, nil, "no stop")
  T.eq(res.stopS, nil, "nothing binds")
end)

-- (v)
T.test("cross: yield -> the crossing car leaves the corridor -> release", function()
  local prev = planOf(traffic({{car("c", -40, 43, 15, 0)}, 0}), ego(15)).byId
  T.eq(prev.c.action, "yield", "yielding")
  local stopS = prev.c.stopS
  -- standing at the stop: the car is half out of the corridor and leaving
  local S = traffic({{car("c", 3, 43, 15, 0)}, 0})
  local e = ego(15, stopS, 0)
  local res = planOf(S, e, prev)
  local d = res.byId.c
  T.eq(d.action, "go", "go")
  T.eq(d.why, "release", "release")
  T.eq(res.stopS, nil, "no stop")
  -- out of the corridor and off the road: no zone, the yield is released once
  local G = traffic({{car("c", 12, 43, 15, 0)}, 0})
  local r2 = planOf(G, e, prev)
  T.eq(r2.n, 0, "no zone")
  T.eq(r2.byId.c and r2.byId.c.action, "go", "released")
  T.eq(r2.byId.c.why, "release", "why release")
  local r3 = planOf(G, e, r2.byId)
  T.eq(r3.byId.c, nil, "released only once")
  -- dropped from tracking
  local r4 = planOf(traffic({{}, 0}), e, prev)
  T.eq(r4.byId.c and r4.byId.c.why, "release", "out of tracking: released")
end)

-- (q157) The 0.4.33 drive, 1424 s: a car crossing at ~1 m/s flickered out of the
-- corridor's prediction for a round; the release lasted one round and the zone's
-- return was a fresh "late" decision (no stop) -> a crash at 24 m/s.
T.test("cross q157: a slow car's yield holds through its zone's brief loss, then releases", function()
  local prev = CR.plan(traffic({{car("c", -8, 60, 2, 0)}, 0}), ego(15), STYLE, nil, {t = 10}).byId
  T.eq(prev.c and prev.c.action, "yield", "yielding to the slow car")
  T.eq(prev.c.yT, 10, "the yield's time")
  local stopS = prev.c.stopS
  local G = traffic({{car("c", 12, 60, 2, 0)}, 0}) -- out of the corridor: no zone
  local r1 = CR.plan(G, ego(15), STYLE, prev, {t = 10.4})
  T.eq(r1.n, 0, "no zone")
  T.eq(r1.byId.c.action, "yield", "held")
  T.eq(r1.byId.c.held, true, "marked held")
  T.eq(r1.stopS, stopS, "the last stop binds")
  T.eq(r1.id, "c", "binding id")
  local r2 = CR.plan(G, ego(15), STYLE, r1.byId, {t = 10.9})
  T.eq(r2.byId.c.action, "yield", "still held within GONE_HOLD_S of the last decided yield")
  local r3 = CR.plan(G, ego(15), STYLE, r2.byId, {t = 10 + CR.GONE_HOLD_S + 0.05})
  T.eq(r3.byId.c.action, "go", "released after GONE_HOLD_S")
  T.eq(r3.byId.c.why, "release", "why release")
  T.eq(r3.stopS, nil, "no stop")
  -- the zone's return within the hold, closer: a fresh decision is "late", the held yield stays a yield
  local B = traffic({{car("c", -4, 60, 2, 0)}, 0})
  local fresh = CR.plan(B, ego(15, 140), STYLE, nil, {t = 10.5})
  T.eq(fresh.byId.c and fresh.byId.c.action, "late", "control: no history -> late")
  local back = CR.plan(B, ego(15, 140), STYLE, r1.byId, {t = 10.5})
  T.eq(back.byId.c.action, "yield", "the returning zone is still yielded to")
end)

T.test("cross q157: a fast car's or a clockless yield releases at once when its zone goes", function()
  local prev = CR.plan(traffic({{car("c", -40, 43, 15, 0)}, 0}), ego(15), STYLE, nil, {t = 10}).byId
  T.eq(prev.c.action, "yield", "yielding to the fast car")
  local G = traffic({{car("c", 12, 43, 15, 0)}, 0})
  local r1 = CR.plan(G, ego(15), STYLE, prev, {t = 10.2})
  T.eq(r1.byId.c.why, "release", "a fast car is released at once")
  local slow = CR.plan(traffic({{car("c", -8, 60, 2, 0)}, 0}), ego(15), STYLE, nil, nil).byId
  T.eq(slow.c.action, "yield", "yielding (no clock)")
  local r2 = CR.plan(traffic({{car("c", 12, 60, 2, 0)}, 0}), ego(15), STYLE, slow, {t = 10.2})
  T.eq(r2.byId.c.why, "release", "no yield time: released at once")
end)

-- (vi)
T.test("cross: a crossing car stopped in the corridor keeps the yield (tAout = inf)", function()
  local prev = planOf(traffic({{car("c", -40, 43, 15, 0)}, 0}), ego(15)).byId
  T.eq(prev.c.action, "yield", "yielding")
  -- it stopped across the own lane: classified stopped (the own half), kept as it was yielded to
  local S = traffic({{car("c", 1.75, 43, 0, 0, {hx = 1, hy = 0})}, 0})
  T.eq(S.tracks.c.class, "stopped", "classified stopped")
  T.eq(#zonesOf(S, ego(10)), 0, "a stopped car not yielded to is the following bound's (leadStop)")
  local e = ego(10, 120)
  local res = planOf(S, e, prev)
  local d = res.byId.c
  T.eq(d.tAin, 0, "in the corridor now")
  T.eq(d.tAout, math.huge, "unreachable")
  T.eq(d.action, "yield", "the yield holds")
  T.eq(res.stopS, d.stopS, "binding")
  -- standing at the stop it still holds
  local r2 = planOf(S, ego(10, d.stopS, 0), res.byId)
  T.eq(r2.byId.c.action, "yield", "still yielding standing")
  -- the departure profile stops before the zone too (the car ahead's stop binds): tIn = inf, still no "after"
  local never = function() return math.huge end
  local r3 = CR.decide(d, never, ego(10, 120), STYLE, {action = "yield", why = "yield"})
  T.eq(r3.action, "yield", "no release while it stands in the way and the own car never gets there")
  local r4 = CR.decide({id = "c", sIn = d.sIn, sOut = d.sOut, tAin = 0, tAout = 2}, never, ego(10, 120), STYLE,
    {action = "yield", why = "yield"})
  T.eq(r4.why, "release", "a car leaving is released")
  -- stopped across the other half: a crossing car standing still, a zone without a previous yield
  local O = traffic({{car("o", -1.75, 43, 0, 0, {hx = 1, hy = 0})}, 0})
  T.eq(O.tracks.o.class, "crossing", "classified crossing")
  local ro = planOf(O, ego(15))
  T.eq(ro.byId.o and ro.byId.o.tAout, math.huge, "tAout = inf")
  T.eq(ro.byId.o.action, "yield", "yield")
end)

T.test("cross: a zone the own car reaches only beyond the horizon is not decided yet", function()
  -- standing across the other half 150 m ahead, the own car at 10 m/s: in the corridor now, reached after > 6 s
  local F = traffic({{car("f", -1.75, 150, 0, 0, {hx = 1, hy = 0})}, 0})
  local e = ego(10)
  T.eq(#zonesOf(F, e), 1, "a zone")
  local res = planOf(F, e)
  T.eq(res.byId.f, nil, "not decided")
  T.eq(res.stopS, nil, "no stop")
  -- a yield in progress holds there
  local held = planOf(F, e, {f = {action = "yield", why = "yield"}})
  T.eq(held.byId.f and held.byId.f.action, "yield", "a yield in progress holds")
  -- within the horizon it is decided
  local near40 = planOf(traffic({{car("f", -1.75, 40, 0, 0, {hx = 1, hy = 0})}, 0}), e)
  T.eq(near40.byId.f and near40.byId.f.action, "yield", "decided within the horizon")
end)

-- Review finding 3 (0.4.0 10.7): at 50 m/s with stopA 4 the stop takes 312.5 m (6.25 s); a
-- car standing across the lane 350 m ahead (its centre on the other half: crossing, no lead)
-- is reached after ~6.9 s, beyond the fixed 6 s. The horizon follows the stop: yield in time.
T.test("cross: fast with weak brakes, a car standing across 350 m ahead -> yield while the stop fits", function()
  local F = traffic({{car("f", -1.2, 3.6 + 350 + 0.95, 0, 0, {hx = 1, hy = 0})}, 0})
  T.eq(F.tracks.f.class, "crossing", "class: crossing (leadStop does not see it)")
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(4), aAccel = SP.const(3), vMax = 50,
    v0 = 50, sStart = S0})
  local e = {path = PATH, prof = prof, s = S0, v = 50, dims = DIMS, stopA = 4}
  local res = planOf(F, e)
  local d = res.byId.f
  T.ok(d ~= nil, "decided")
  T.ok(d and d.tIn > TR.CROSS_T, "reached beyond the fixed 6 s: " .. tostring(d and d.tIn))
  T.eq(d and d.action, "yield", "yield")
  T.ok(d and d.stopS - S0 >= 50 * 50 / (2 * 4), "the stop fits: " .. tostring(d and d.stopS - S0))
  T.eq(res.stopS, d and d.stopS, "binding")
  -- at 10 m/s with stopA 8 the horizon stays 6 s: the 150 m case is still undecided
  local slow = {path = PATH, prof = profile(10), s = S0, v = 10, dims = DIMS, stopA = 8}
  F = traffic({{car("f", -1.75, 150, 0, 0, {hx = 1, hy = 0})}, 0})
  T.eq(planOf(F, slow).byId.f, nil, "slow: not decided")
end)

-- (ix)
T.test("cross: two crossing cars -> each decided, the least stopS binds", function()
  local S = traffic({{car("a", -40, 43, 15, 0), car("b", -64.25, 70, 15, 0)}, 0})
  local res = planOf(S, ego(15))
  T.eq(res.n, 2, "two zones")
  T.eq(res.byId.a.action, "yield", "a: yield")
  T.eq(res.byId.b.action, "yield", "b: yield")
  T.ok(res.byId.a.stopS < res.byId.b.stopS, "a stops nearer")
  T.eq(res.id, "a", "a binds")
  T.eq(res.stopS, res.byId.a.stopS, "the least stopS")
  -- with b alone the stop is b's
  local Sb = traffic({{car("b", -64.25, 70, 15, 0)}, 0})
  local rb = planOf(Sb, ego(15))
  near(rb.stopS, res.byId.b.stopS, 1e-6, "b's own stop")
end)

-- (x)
T.test("cross: a go within the stopping distance stays go (locked), a yield in progress holds", function()
  local z = {id = "z", sIn = 120, sOut = 126, tAin = 1.0, tAout = 2.0}
  local function tOf(v) return function(s) return s <= 100 and 0 or (s - 100) / v end end
  local fast = {s = 100, v = 25, dims = DIMS, stopA = STOP_A}
  -- neither before (1.08 + 0.8 > 1.0) nor after (0.66 < 2.8), the stop needs 39 m, has 6.65
  local d = CR.decide(z, tOf(25), fast, STYLE, nil)
  T.eq(d.action, "late", "no previous decision: late")
  local g = CR.decide(z, tOf(25), fast, STYLE, {action = "go", why = "before"})
  T.eq(g.action, "go", "a previous go stays go")
  T.eq(g.why, "before", "with its reason")
  T.eq(g.locked, true, "locked")
  T.eq(g.stopS, nil, "no stop")
  local y = CR.decide(z, tOf(25), fast, STYLE, {action = "yield", why = "yield"})
  T.eq(y.action, "yield", "a stop in progress holds")
  near(y.stopS, 120 - 3.6 - 1 - 25 * DELAY, 1e-9, "its stopS")
  -- while the stop still fits a go turns into a yield
  local slow = {s = 100, v = 10, dims = DIMS, stopA = STOP_A}
  local s2 = CR.decide(z, tOf(10), slow, STYLE, {action = "go", why = "before"})
  T.eq(s2.action, "yield", "the stop fits: yield")
  -- a yield whose condition clears is released
  local r = CR.decide({id = "z", sIn = 120, sOut = 126, tAin = 4, tAout = 5}, tOf(25), fast, STYLE,
    {action = "yield"})
  T.eq(r.action, "go", "go")
  T.eq(r.why, "release", "release")
end)

T.test("cross: zones and plan with bad input return nothing", function()
  T.eq(#CR.zones(nil, PATH, {s = S0}, STYLE), 0, "no state")
  T.eq(#CR.zones(TR.new(STYLE), PATH, {s = S0}, STYLE), 0, "no tracks")
  local res = CR.plan(TR.new(STYLE), {}, STYLE)
  T.eq(res.n, 0, "no path")
  T.eq(res.stopS, nil, "no stop")
end)

T.test("cross: plan with 5 crossing cars within 1 ms", function()
  local list = {}
  for i = 1, 5 do list[#list + 1] = car(i, -20 - 10 * i, 30 + 25 * i, 15, 0) end
  local S = traffic({list, 0})
  local e = ego(15)
  local N = 200
  local t0 = os.clock()
  for _ = 1, N do CR.plan(S, e, STYLE) end
  local ms = (os.clock() - t0) * 1000 / N
  io.write(string.format("cross: 5 crossing cars, plan %.3f ms per round\n", ms))
  T.ok(ms < 1, "under 1 ms per round: " .. ms)
end)
