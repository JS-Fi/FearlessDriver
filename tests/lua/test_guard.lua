-- fearless/guard (docs/v0.4-traffic-plan.md 3.4, 3.6, 10.2, 10.3, 10.11):
-- the vehicle guard's swept check against the planned profile and the
-- braking curtains, the following bound (leadStop) and the comfort target,
-- pure: a straight road north along x = 0 (one lane each way, hw 3.5), the
-- own driving path in the right lane (x = 1.75), traffic state built with
-- fearless/traffic track / project / classify as fearless_vtraffic does.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local GD = env.require("fearless/guard")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local SP = env.require("fearless/speed")
local STY = env.require("fearless/style")

local abs, sqrt = math.abs, math.sqrt
local STYLE = STY.fearless

local function near(a, b, tol, msg)
  T.ok(type(a) == "number" and abs(a - b) <= tol, string.format("%s: %s vs %.4f", msg, tostring(a), b))
end

-- The road centre (x = 0, y -100 .. 600) and the own path in the right lane.
local function centre()
  local pts = {}
  for y = -100, 600, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = 3.5, lf = 1, lb = 1} end
  return pts
end
local CENTRE = centre()
local PATH
do
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = 3.5} end
  PATH = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end
local S0 = 100 -- the rear axle at y = 0
local DIMS = {front = 3.6, rear = 1.0, halfWidth = 0.95}
local STOP_A = 8

-- A planned profile at a steady v (no stop ahead: it does not see the cars).
local function profile(v)
  return SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3), vMax = v, v0 = v,
    sStart = S0})
end

local function car(id, x, y, vx, vy, o)
  o = o or {}
  local v = sqrt(vx * vx + vy * vy)
  local hx, hy = 0, 1
  if v > 0 then hx, hy = vx / v, vy / v end
  if o.hy then hx, hy = o.hx, o.hy end
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = vy, z = 0}, dir = {x = hx, y = hy, z = 0},
    len = o.len or 4.5, wid = o.wid or 1.9, parked = o.parked, damage = 0}
end

-- The cars of list dt s earlier (moved back along their velocity).
local function priorFrame(list, dt)
  local out = {}
  for i, c in ipairs(list) do
    local v = c.vel or {x = 0, y = 0, z = 0}
    out[i] = setmetatable({pos = {x = c.pos.x - v.x * dt, y = c.pos.y - v.y * dt, z = (c.pos.z or 0) - (v.z or 0) * dt}},
      {__index = c})
  end
  return out
end

local function traffic(list)
  local S = TR.new(STYLE)
  -- (seen a frame before too: harmless, the omega / stillFor of a running track)
  TR.track(S, priorFrame(list, 0.1), -0.1)
  TR.track(S, list, 0)
  -- the own body's centre: 1.3 m ahead of the rear axle ((front - rear) / 2)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

local function check(S, v, o)
  return GD.check(S, {path = PATH, prof = profile(v), s = S0, v = v, dims = DIMS, stopA = STOP_A}, STYLE, o)
end

-- The guard ------------------------------------------------------------------------------------

-- At 20 m/s with stopA 8 the delayed curtain (0.25 + 0.1 + 0.1 s) needs 9 + 25 = 34 m from the
-- own front, the curtain starting now (0.25 s) 5 + 25 = 30 m.
T.test("guard: a stopped car 60 m ahead conflicts on the planned profile but the delayed curtain stops -> none",
  function()
    -- rear bumper 60 m ahead of the own front (front at y = 3.6)
    local S = traffic({car(1, 1.75, 3.6 + 60 + 2.25, 0, 0)})
    T.eq(S.tracks[1].class, "stopped", "class")
    local r = check(S, 20)
    T.eq(r.action, "none", "action")
    T.ok(r.tc and r.tc > 2.5 and r.tc < 3.5, "the planned conflict at ~3 s: " .. tostring(r.tc))
    T.eq(r.id, 1, "the car")
    T.eq(r.n, 1, "one car swept")
  end)

T.test("guard: a stopped car 32 m ahead -> brake (the delayed curtain no longer stops), not best", function()
  local S = traffic({car(1, 1.75, 3.6 + 32 + 2.25, 0, 0)})
  local r = check(S, 20)
  T.eq(r.action, "brake", "action")
  T.eq(r.best, false, "the curtain starting now still stops: no best effort")
  T.ok(r.tc and r.tc > 1.4 and r.tc < 1.8, "tc ~1.6 s: " .. tostring(r.tc))
end)

-- (Codex re-review of 327028d, 3) opts.skip leaves out only the cars it
-- names: two stopped cars in the own lane, 51 at 29 m and 77 at 32 m (beside
-- it, off the lane's centre), both braking conflicts; without 51 the guard
-- names 77, without both none.
T.test("guard: opts.skip leaves out only the named car; the next conflict still brakes", function()
  local S = traffic({car(51, 1.75, 3.6 + 29 + 2.25, 0, 0), car(77, 1.0, 3.6 + 32 + 2.25, 0, 0)})
  local r = check(S, 20)
  T.eq(r.action, "brake", "both: brake")
  T.eq(r.id, 51, "both: the nearer car 51")
  r = check(S, 20, {skip = {[51] = true}})
  T.eq(r.action, "brake", "51 skipped: still a braking conflict")
  T.eq(r.id, 77, "51 skipped: car 77")
  r = check(S, 20, {skip = {[51] = true, [77] = true}})
  T.ok(r.action ~= "brake" and r.action ~= "wait", "both skipped: no conflict: " .. tostring(r.action))
end)

-- Review finding 6 (0.4.0 10.7): a profile that stops short of the car more steeply than stopA
-- allows (here the leadStop bound itself) must not hide the conflict: the planned track
-- brakes no harder than stopA and holds its speed for the delay (REACT + obsDelay).
T.test("guard: a stopped car 32 m ahead with the leadStop bound in the profile -> still brake", function()
  local S = traffic({car(1, 1.75, 3.6 + 32 + 2.25, 0, 0)})
  local stopS = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.ok(stopS and stopS - S0 < 25, "the bound is nearer than stopA's 25 m: " .. tostring(stopS))
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(12), aAccel = SP.const(3), vMax = 20,
    v0 = 20, sStart = S0, stopS = stopS})
  local r = GD.check(S, {path = PATH, prof = prof, s = S0, v = 20, dims = DIMS, stopA = STOP_A}, STYLE)
  T.eq(r.action, "brake", "action")
  T.ok(r.tc ~= nil, "the planned track reaches the car: " .. tostring(r.tc))
  -- the same bound 60 m ahead fits stopA with the delay: no conflict on the planned track
  S = traffic({car(1, 1.75, 3.6 + 60 + 2.25, 0, 0)})
  stopS = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3), vMax = 20,
    v0 = 20, sStart = S0, stopS = stopS})
  r = GD.check(S, {path = PATH, prof = prof, s = S0, v = 20, dims = DIMS, stopA = STOP_A}, STYLE)
  T.eq(r.action, "none", "60 m: none")
  T.eq(r.tc, nil, "60 m: the planned track stops behind it: " .. tostring(r.tc))
end)

-- 0.4.5 PD review (Codex, Critical): a slowing lead carried as prof.lead (a moving car's stop) must never weaken
-- the guard against ea147eb's fixed stop: own 25 m/s, a lead at 2 m/s with its rear 39 m ahead of the own front.
-- The fixed stop in the profile brakes; the moving-lead track starts at the own speed, holds it for the delay
-- and follows a lead much slower than the own car by its fixed stop: brake too.
T.test("guard: a slow lead 39 m ahead as prof.lead -> brake as with its fixed stop in the profile", function()
  local S = traffic({car(1, 1.75, 3.6 + 39 + 2.25, 0, 2)})
  T.eq(S.tracks[1].class, "lead", "class")
  local stopS, id, vL, gap = GD.leadStop(S, PATH, {s = S0, v = 25, dims = DIMS}, STYLE)
  T.eq(id, 1, "the lead")
  local fixed = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3), vMax = 25,
    v0 = 25, sStart = S0, stopS = stopS})
  local rF = GD.check(S, {path = PATH, prof = fixed, s = S0, v = 25, dims = DIMS, stopA = STOP_A}, STYLE)
  T.eq(rF.action, "brake", "the fixed stop: brake")
  local moving = profile(25)
  moving.lead = {s = stopS, v = vL, a = STOP_A, r = S0 + DIMS.front + gap, ca = STOP_A, style = STYLE}
  local rL = GD.check(S, {path = PATH, prof = moving, s = S0, v = 25, dims = DIMS, stopA = STOP_A}, STYLE)
  T.eq(rL.action, "brake", "prof.lead: brake as the fixed stop")
  -- the moving-lead track itself: the own speed now, held for the delay
  local _, info = GD.egoTrack(PATH, moving, S0, 25, DIMS, 4, STOP_A, 0.35)
  near(info.vOf(0), 25, 1e-6, "the track starts at the own speed")
  near(info.vOf(0.3), 25, 1e-6, "held for the delay")
  -- a lead slowing at 4 m/s^2 (prof.lead.aL) at 20 m/s, 30 m ahead: its track never closer than the fixed stop
  -- at that rate (its rear + v^2 / 8 less minGap and the front; LEAD_DT steps: within 0.25 m)
  local ld = {s = S0 + 40, v = 20, aL = 4, a = STOP_A}
  local p2 = profile(20)
  p2.lead = ld
  _, info = GD.egoTrack(PATH, p2, S0, 20, DIMS, 8)
  local rear = S0 + 40 - 400 / 20 + 400 / 8
  T.ok(info.sOf(8) <= rear + 0.25, string.format("stops by the braking lead's stop: %.2f <= %.2f", info.sOf(8), rear))
end)

T.test("guard: egoTrack with a braking limit: no harder than a, the speed held for the delay", function()
  -- a profile stopping 10 m ahead from 20 m/s (20 m/s^2): limited to 8 m/s^2 after 0.35 s
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(20), aAccel = SP.const(3), vMax = 20,
    v0 = 20, sStart = S0, stopS = S0 + 10})
  local _, raw = GD.egoTrack(PATH, prof, S0, 20, DIMS, 6)
  T.ok(raw.reach < 10.5, "unlimited: stops within 10 m: " .. raw.reach)
  local _, lim = GD.egoTrack(PATH, prof, S0, 20, DIMS, 6, 8, 0.35)
  near(lim.reach, 7 + 25, 0.3, "limited: 0.35 s at 20 m/s, then 25 m at 8 m/s^2")
  near(lim.sOf(0.35) - S0, 7, 0.05, "the delay at 20 m/s")
  near(lim.tOf(S0 + 7 + 25 - 1e-6), 0.35 + 2.5, 0.05, "stands after 0.35 + 2.5 s")
  -- a profile braking gently (2 m/s^2) is followed (only the delay's few cm)
  prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(2), aAccel = SP.const(3), vMax = 20,
    v0 = 20, sStart = S0, stopS = S0 + 100})
  local _, g0 = GD.egoTrack(PATH, prof, S0, 20, DIMS, 4)
  local _, g1 = GD.egoTrack(PATH, prof, S0, 20, DIMS, 4, 8, 0.35)
  T.ok(g1.reach >= g0.reach and g1.reach - g0.reach < 1.5, "gentle: about the profile: "
    .. g0.reach .. " / " .. g1.reach)
end)

-- 0.4.2 9b: the car standing at its profile's end with s0 a rounding error before endS looped
-- forever (a step too short to time never advanced s; the vown lane test A'1 hung).
T.test("guard: egoTrack standing a rounding error before the profile's end -> returns, stands there", function()
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 20,
    v0 = 0, sStart = S0, stopS = S0 + 5})
  prof.endS = S0 + 5
  local s0 = prof.endS - 9e-15
  local _, tr = GD.egoTrack(PATH, prof, s0, 0, DIMS, 4, 7.5, 0.35)
  T.ok(tr ~= nil and tr.reach - s0 < 1e-6, "stands: " .. tostring(tr and tr.reach))
end)

-- Review finding 1 (0.4.0 10.7): a crossing car leaving our lane just as our front arrives, a
-- brief corner touch (~0.325 s with the guard's uncertainty) that the vRel jump stepped over.
T.test("guard: a crossing car's rear corner leaving our lane as we arrive -> brake", function()
  -- its centre 10 m ahead of ours and 1.5 m left, its length across the lane, leaving at 5 m/s
  local S = traffic({car(1, 1.75 - 1.5, 1.3 + 10, -5, 0)})
  T.eq(S.tracks[1].class, "crossing", "class")
  local r = check(S, 20)
  T.eq(r.action, "brake", "action")
  near(r.tc, 0.325, 0.01, "tc")
end)

T.test("guard: standing still with a conflict -> wait, never brake", function()
  local S = traffic({car(1, 1.75, 3.6 + 5 + 2.25, 0, -8)}) -- oncoming in our lane, 5 m ahead
  local r = GD.check(S, {path = PATH, prof = profile(0.1), s = S0, v = 0.1, dims = DIMS, stopA = STOP_A}, STYLE)
  T.eq(r.action, "wait", "action")
end)

T.test("guard: an oncoming car in our lane on a straight -> brake + best", function()
  local S = traffic({car(7, 1.75, 80, 0, -20)})
  T.eq(S.tracks[7].class, "oncoming", "class")
  local r = check(S, 20)
  T.eq(r.action, "brake", "action")
  T.eq(r.best, true, "even braking now does not avoid it: best effort")
  T.ok(r.tc and r.tc < 2, "tc: " .. tostring(r.tc))
end)

T.test("guard: an oncoming car in its own lane, a parked car beside it and a lead far ahead -> none", function()
  local S = traffic({car(1, -1.75, 80, 0, -20), car(2, 1.75, 150, 0, 20), car(3, 6.0, 40, 0, 0, {parked = true})})
  local r = check(S, 20)
  T.eq(r.action, "none", "action")
  T.eq(r.tc, nil, "no conflict at all: " .. tostring(r.tc))
end)

T.test("guard: a faster car from behind -> nothing (behind is skipped; as a lead the hit comes from behind)", function()
  local S = traffic({car(4, 1.75, -12, 0, 35)})
  T.eq(S.tracks[4].class, "behind", "class")
  local r = check(S, 20)
  T.eq(r.action, "none", "action")
  T.eq(r.n, 0, "not swept")
  -- the same car classified ahead: its predicted body overlaps ours from behind -> still nothing
  S.tracks[4].class = "lead"
  r = check(S, 20)
  T.eq(r.action, "none", "a conflict from behind is no reason to brake")
  T.eq(r.tc, nil, "no tc kept")
  T.eq(r.n, 1, "swept")
end)

T.test("guard: a parked car on the driving path is a conflict; leadStop stops behind it", function()
  -- parked at the lane's outer side (|d| 2.6 + 0.95 > hw 3.5 - 0.6) but its body reaches our path
  local S = traffic({car(5, 2.6, 3.6 + 40 + 2.25, 0, 0, {parked = true})})
  T.eq(S.tracks[5].class, "parked", "class")
  local r = check(S, 20)
  T.eq(r.id, 5, "the parked car")
  T.ok(r.tc ~= nil, "conflict found: " .. tostring(r.tc))
  T.eq(r.action, "none", "40 m: the delayed curtain stops")
  local stopS, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 5, "leadStop: the parked car")
  near(stopS, S0 + 3.6 + 40 - 4 - 3.6 - 20 * 0.35, 0.05, "leadStop behind the parked car")
end)

T.test("guard: a parked car beside the path (0.6 m side gap) is no conflict", function()
  -- our body x 0.8 .. 2.7; its body 3.3 .. 5.2, with the 0.2 m uncertainty 3.1 .. 5.4
  local S = traffic({car(6, 4.25, 30, 0, 0, {parked = true})})
  local r = check(S, 20)
  T.eq(r.tc, nil, "no conflict: " .. tostring(r.tc))
end)

-- The following bound ---------------------------------------------------------------------------

-- (0.4.4 P7) A followed car held (vown's hold): the line drifted 2.7 m off it
-- (over the corridor (1.9 + 1.9) / 2 + 0.5 = 2.4 m) keeps it a lead; without
-- the hold it is none; a skip (a plan owning the move past it) still wins.
T.test("guard: leadStop's hold keeps a followed car whatever the line's offset past it, a skip still wins", function()
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 1.75 - 2.7, y = y, z = 0, hw = 3.5} end
  local drift = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  local S = traffic({car(1, 1.75, 80, 0, 0)})
  T.eq(S.tracks[1].class, "stopped", "class")
  local stopS, id, _, _, hg = GD.leadStop(S, drift, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, nil, "no hold: beyond the corridor, no lead")
  T.eq(stopS, nil, "no hold: no stop")
  T.eq(hg, nil, "no hold: no holdGap")
  stopS, id, _, _, hg = GD.leadStop(S, drift, {s = S0, v = 20, dims = DIMS}, STYLE, nil, {[1] = true})
  T.eq(id, 1, "held: still the lead")
  near(stopS, 177.75 - 4 - 3.6 - 7, 1e-6, "held: its stopping point")
  near(hg and hg[1], 2.7 - 1.9, 1e-6, "holdGap: the clearance (offset less both half widths)")
  T.ok(hg[1] < GD.LEAD_FREE_GAP, "below the free clearance")
  stopS, id, _, _, hg = GD.leadStop(S, drift, {s = S0, v = 20, dims = DIMS}, STYLE, {[1] = "pass"}, {[1] = true})
  T.eq(id, nil, "skipped (a committed pass): no lead though held")
  T.eq(hg[1], nil, "skipped: no holdGap")
  -- a held car behind the own front is no lead
  S = traffic({car(1, 1.75, 2, 0, 0)})
  id, hg = select(2, GD.leadStop(S, drift, {s = S0, v = 20, dims = DIMS}, STYLE, nil, {[1] = true}))
  T.eq(id, nil, "behind: no lead")
end)

T.test("guard: leadStop's stopping point by hand, vL 0 and 20 m/s", function()
  -- the car's centre at y = 80, rear at 77.75 = s 177.75; own front s 103.6; delay 0.35 s at 20 m/s = 7 m
  local S = traffic({car(1, 1.75, 80, 0, 0)})
  local stopS, id, vL, gap = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 1, "id")
  near(vL, 0, 1e-9, "vL")
  near(gap, 177.75 - 103.6, 1e-6, "gap")
  near(stopS, 177.75 - 4 - 3.6 - 7, 1e-6, "stopS, vL 0")
  S = traffic({car(1, 1.75, 80, 0, 20)})
  T.eq(S.tracks[1].class, "lead", "class")
  stopS, id, vL = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  near(vL, 20, 1e-9, "vL")
  near(stopS, 177.75 + 400 / 20 - 4 - 3.6 - 7, 1e-6, "stopS, vL 20: + vL^2 / (2 * 10)")
  -- 0.4.3 5e / Codex 5e/5f #4: a rejected velocity (a respawn's teleport frame, tr.velBad) is a standing
  -- lead: its stopping point at vL 0, never skipped
  S = TR.new(STYLE)
  TR.track(S, {car(1, 1.75, 80, 0, 26471)}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[1].velBad, true, "velBad")
  stopS, id, vL = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 1, "velBad: still a lead")
  T.eq(vL, 0, "velBad: standing")
  near(stopS, 177.75 - 4 - 3.6 - 7, 1e-6, "velBad: a standing car's stopS")
  -- a plausible first sample is a lead at once with its speed
  S = TR.new(STYLE)
  TR.track(S, {car(1, 1.75, 80, 0, 20)}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  stopS, id, vL = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 1, "first sample: a lead")
  near(vL, 20, 1e-9, "first sample: its vL")
end)

-- (0.4.8 fix B, F4) 29.11. 396.07: 26192 respawned 202 m ahead on the pass line, its first sample v 0
-- (fearless/traffic tr.vUnk): it was a standing lead, the committed profile stopped for it and (a) was refused.
-- Beyond the own stop's reach plus VUNK_S it is skipped until its next samples tell; nearer it stands.
T.test("guard: leadStop skips a respawn's unknown speed beyond the stop's reach, stops for it nearer", function()
  local function resp(y)
    local S = TR.new(STYLE)
    TR.track(S, {car(1, 1.75, -60, 0, 20)}, -0.3)
    TR.track(S, {car(1, 1.75, y, 0, 0)}, 0)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
    TR.classify(S)
    return S
  end
  local S = resp(180)
  T.eq(S.tracks[1].vUnk, true, "the respawn's first sample: speed unknown")
  T.eq(S.tracks[1].class, "lead", "not stopped")
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS}, STYLE), nil, "~180 m ahead at 30 m/s: no stop yet")
  S = resp(80)
  local stopS, id, vL = GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS}, STYLE)
  T.eq(id, 1, "~74 m ahead at 30 m/s (within the reach): a lead")
  T.eq(vL, 0, "standing")
  T.ok(stopS ~= nil, "its stop")
end)

-- (0.4.8 fix D, M4) Codex: at 30 m/s with a 3 m/s^2 braking capability a standing respawn 150 m ahead is within
-- the own stop's reach (UNK_A 6 skipped it); and the skip ends VUNK_S after the first fix by the traffic clock.
T.test("guard: leadStop's vUnk skip at the own stopA to the car's rear, and only until VUNK_S", function()
  local function resp(y)
    local S = TR.new(STYLE)
    TR.track(S, {car(1, 1.75, -60, 0, 20)}, -0.3)
    TR.track(S, {car(1, 1.75, y, 0, 0)}, 0)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
    TR.classify(S)
    return S
  end
  local S = resp(150)
  T.eq(S.tracks[1].vUnk, true, "speed unknown")
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS}, STYLE), nil, "UNK_A (no stopA): skipped")
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS, stopA = 3}, STYLE), nil,
    "stopA 3, ~144 m ahead: a young respawn (q133a LEAD_CONFIRM_S)")
  S.clock = GD.LEAD_CONFIRM_S
  local _, id = GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS, stopA = 3}, STYLE)
  T.eq(id, 1, "stopA 3: within the reach, its stop kept")
  S.clock = 0
  S = resp(180)
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS, stopA = 9}, STYLE), nil, "a strong brake: skipped")
  -- (q133a, Codex) past LEAD_CONFIRM_S the reach rule alone still skips it
  S.clock = GD.LEAD_CONFIRM_S
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS, stopA = 9}, STYLE), nil,
    "past LEAD_CONFIRM_S, a strong brake: still skipped by the reach")
  S.clock = TR.VUNK_S
  _, id = GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS, stopA = 9}, STYLE)
  T.eq(id, 1, "VUNK_S later by the traffic clock: no skip")
end)

-- (q133a) The owner's drives 11.12. (A 222755 738.29, C 233319_2 383.46): a car respawned ~200 m ahead was a lead on
-- its first sample (its old velocity and heading, q126), the car braked at full from 72-73 m/s and the lead was gone
-- 0.1 s later (an oncoming car). A respawn farther than TR.SPAWN_MIN is no lead for LEAD_CONFIRM_S unless its
-- velocity is settled; a car that drove into view (no respawn) is a lead on its first sample, and the guard's swept
-- check still brakes for a slow respawn at once (crash A 462.72: the guard braked on the first frame).
local function respawnAt(y, vy, dy)
  local S = TR.new(STYLE)
  TR.track(S, {car(1, 1.75, -60, 0, 20)}, -0.3)
  TR.track(S, {car(1, 1.75, y, 0, vy, {hx = 0, hy = dy or 1})}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

T.test("guard: leadStop - a respawn read as a lead on its old velocity ~214 m ahead, oncoming 0.1 s later -> "
  .. "never a lead", function()
  local S = respawnAt(220, 20)
  T.ok(S.tracks[1].spawn ~= nil, "a respawn (jumped track)")
  T.eq(S.tracks[1].class, "lead", "its first sample: a lead on the old velocity")
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 72, dims = DIMS, stopA = 7}, STYLE), nil, "first sample: no lead yet")
  TR.track(S, {car(1, -1.75, 218, 0, -20)}, 0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3 + 7.2, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[1].class, "oncoming", "next sample: oncoming")
  T.eq(GD.leadStop(S, PATH, {s = S0 + 7.2, v = 72, dims = DIMS, stopA = 7}, STYLE), nil, "next sample: no lead")
end)

T.test("guard: leadStop - a slow car 185 m ahead from 76 m/s: driven into view a lead at once; respawned a lead once "
  .. "confirmed, the guard brakes for it at once", function()
  local rearY = 3.6 + 185 + 2.25
  local S = traffic({car(1, 1.75, rearY, 0, 15)})
  T.eq(S.tracks[1].spawn, nil, "driven into view: no respawn")
  local stopS, id, vL = GD.leadStop(S, PATH, {s = S0, v = 76, dims = DIMS, stopA = 7}, STYLE)
  T.eq(id, 1, "driven into view: a lead on its first observation")
  near(vL, 15, 1e-6, "its speed")
  T.ok(stopS ~= nil, "its stop")
  S = respawnAt(rearY, 15)
  T.eq(S.tracks[1].vUnk, nil, "a respawn on a measured 15 m/s (no guess)")
  T.eq(GD.leadStop(S, PATH, {s = S0, v = 76, dims = DIMS, stopA = 7}, STYLE), nil, "respawned: not yet a lead")
  local r = check(S, 76)
  T.eq(r.action, "brake", "the guard's swept check brakes for it on the first sample")
  T.eq(r.id, 1, "the guard: the respawn")
  S.clock = GD.LEAD_CONFIRM_S
  _, id = GD.leadStop(S, PATH, {s = S0, v = 76, dims = DIMS, stopA = 7}, STYLE)
  T.eq(id, 1, "respawned: a lead after LEAD_CONFIRM_S")
  S = respawnAt(rearY, 15)
  for i = 1, 2 do TR.track(S, {car(1, 1.75, rearY + 1.5 * i, 0, 15)}, 0.1 * i) end
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[1].spawn.known, true, "two samples later its velocity is settled")
  T.ok(S.clock < GD.LEAD_CONFIRM_S, "before LEAD_CONFIRM_S")
  _, id = GD.leadStop(S, PATH, {s = S0, v = 76, dims = DIMS, stopA = 7}, STYLE)
  T.eq(id, 1, "a settled velocity: a lead before LEAD_CONFIRM_S")
end)

T.test("guard: leadStop takes the nearest in the corridor, not the oncoming, a car behind or one in the next lane",
  function()
    local S = traffic({car(1, 1.75, 120, 0, 15), car(2, 1.75, 60, 0, 15), car(3, -1.75, 30, 0, -15),
      car(4, -1.75, 20, 0, 15), car(5, 1.75, -20, 0, 15)})
    local _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
    T.eq(id, 2, "the nearer lead")
    S = traffic({car(4, -1.75, 20, 0, 15)})
    T.eq((GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)), nil, "the next lane's car is no lead")
  end)

T.test("guard: leadStop skips a committed parked car (skip), the next one ahead still binds", function()
  local S = traffic({car(5, 2.6, 3.6 + 40 + 2.25, 0, 0, {parked = true}),
    car(6, 2.6, 3.6 + 90 + 2.25, 0, 0, {parked = true})})
  local ego = {s = S0, v = 20, dims = DIMS}
  T.eq(select(2, GD.leadStop(S, PATH, ego, STYLE)), 5, "without skip: the nearer parked car")
  local stopS, id = GD.leadStop(S, PATH, ego, STYLE, {[5] = true})
  T.eq(id, 6, "with 5 skipped: the next parked car")
  near(stopS, S0 + 3.6 + 90 - 4 - 3.6 - 20 * 0.35, 0.05, "behind the next one")
  T.eq((GD.leadStop(S, PATH, ego, STYLE, {[5] = true, [6] = true})), nil, "both skipped: no bound")
  -- a skipped id of another class (a lead) is no parked car: it still binds
  S = traffic({car(1, 1.75, 80, 0, 0)})
  T.eq(S.tracks[1].class, "stopped", "class")
  T.eq(select(2, GD.leadStop(S, PATH, ego, STYLE, {[1] = true})), 1, "a stopped car is never skipped")
end)

T.test("guard: egoTrack's tOf inverts s(t) (steady, braking to a stop, before the start)", function()
  local box, info = GD.egoTrack(PATH, profile(20), S0, 20, DIMS, 4)
  near(info.tOf(S0 + 40), 2, 1e-6, "steady 20 m/s: 40 m in 2 s")
  near(info.tOf(S0 + 200), 10, 1e-6, "beyond the horizon at the last speed")
  near(info.tOf(S0 - 5), 0, 1e-12, "behind the start: 0")
  T.ok(box(0) ~= nil, "the box")
  -- a profile braking at 4 m/s^2 to a stop 50 m ahead: s = 20 t - 2 t^2, at 10 m t = 0.5635
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(4), aAccel = SP.const(3), vMax = 20,
    v0 = 20, sStart = S0, stopS = S0 + 50})
  local _, inf2 = GD.egoTrack(PATH, prof, S0, 20, DIMS, 30)
  local t10 = inf2.tOf(S0 + 10)
  T.ok(t10 > 0.5 and t10 < 0.62, "braking: ~0.56 s to 10 m: " .. tostring(t10))
  T.eq(inf2.tOf(S0 + 80), math.huge, "never reached past the stop")
end)

-- The comfort target ----------------------------------------------------------------------------

T.test("guard: comfort g* and target", function()
  -- v 20, vL 15, stopA 8: boundGap = 4 + 20 * 0.35 + 25 - 11.25 = 24.75 (leadStop's bound as a
  -- bumper gap); g* = max(4, 10, 24.75 + 0.25 * 20) = 29.75
  local tv, g = GD.comfort(20, 20, 15, 8, STYLE)
  near(g, 29.75, 1e-9, "g*")
  near(tv, 15 - 0.3 * 9.75, 1e-9, "target below vL when nearer than g*")
  near((GD.comfort(35, 20, 15, 8, STYLE)), 15 + 0.3 * 5.25, 1e-9, "above vL when farther")
  T.eq((GD.comfort(59.5, 20, 15, 8, STYLE)), nil, "nil at 2 g*")
  near((GD.comfort(0, 20, 0, 8, STYLE)), 0, 1e-9, "never below 0")
  local _, g2 = GD.comfort(1, 0, 0, 8, STYLE)
  near(g2, 4, 1e-9, "standing: minGap")
  local _, g3 = GD.comfort(100, 30, 30, 8, STYLE)
  near(g3, 4 + 30 * 0.35 + 900 / 16 - 45 + 30 * 0.25, 1e-9, "fast equal speeds: the bound plus the slack")
  -- g* is above leadStop's bound at the same speeds: the hard stop does not bind at g*
  local stopS, _, _, gap = GD.leadStop(traffic({car(1, 1.75, 80, 0, 15)}), PATH, {s = S0, v = 20, dims = DIMS},
    {minGap = 4, leadDecelMax = 10, obsDelay = 0.1})
  local _, gB = GD.comfort(gap, 20, 15, 8, {minGap = 4, leadDecelMax = 10, obsDelay = 0.1, headway = 0})
  near(gB, gap - (stopS - S0) + 400 / 16, 1e-6, "no slack: g* is leadStop's bound as a gap")
end)

T.test("guard leadDecel (q116): only a moving lead that is not braking brakes about as the own car", function()
  local function D(o, a)
    local tr = {class = "lead", accel = 0}
    for k, x in pairs(o) do tr[k] = x end
    return GD.leadDecel(tr, a, STYLE)
  end
  near(D({}, 4), 4, 1e-9, "leadA")
  near(D({}, 12), 10, 1e-9, "at most leadDecelMax")
  near(D({accel = -1.3}, 4), 4, 1e-9, "lifting off")
  near(D({accel = -3}, 9), 9, 1e-9, "a car with ABS: a lead braking softly")
  local mid = D({accel = -2}, 4)
  T.ok(mid > 4 and mid < 10, "between: " .. mid)
  for _, o in ipairs({{accel = -2.9}, {class = "stopped"}, {class = "parked"}, {vUnk = true}, {velBad = true},
    {accel = 0 / 0}}) do
    near(D(o, 4), 10, 1e-9, "braking, standing, unknown: as before")
  end
  T.eq(D({}, nil), 10, "without leadA")
  local T1 = traffic({car(1, 1.75, 80, 0, 15)})
  T1.tracks[1].accel = 0
  local s0 = GD.leadStop(T1, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  local s1, _, _, gap, _, d1 = GD.leadStop(T1, PATH, {s = S0, v = 20, dims = DIMS, leadA = 4}, STYLE)
  near(d1, 4, 1e-9, "leadStop's D")
  near(s1 - s0, 225 / 8 - 225 / 20, 1e-6, "the stopping point further on")
  local _, g0 = GD.comfort(gap, 20, 15, 4, STYLE)
  local _, g1 = GD.comfort(gap, 20, 15, 4, STYLE, nil, d1)
  near(g0 - g1, s1 - s0, 1e-6, "the comfort gap moves with it")
end)

T.test("guard followGap (q117): one time gap sizes the stop and the comfort gap behind a lead not braking hard", function()
  near(GD.followGap(20, 0.5), 10, 1e-9, "0.5 s")
  near(GD.followGap(6, 0.5), 5, 1e-9, "at least FOLLOW_MIN")
  near(GD.followGap(20, 0.1), 6, 1e-9, "clamped")
  near(GD.followGap(20, 9), 40, 1e-9, "clamped (FOLLOW_T_MAX 2.0 s: the calm side asks up to 1.8 s)")
  near(GD.followGap(20, 1.8), 36, 1e-9, "the 30 % level's headway")
  local T1 = traffic({car(1, 1.75, 80, 0, 20)})
  local function at(accel, followT)
    T1.tracks[1].accel = accel
    local s, _, vL, gap, _, D, f = GD.leadStop(T1, PATH, {s = S0, v = 20, dims = DIMS, leadA = 9, followT = followT}, STYLE)
    return s, f, select(2, GD.comfort(gap, 20, vL, 9, STYLE, nil, D, followT, f))
  end
  local s0, _, gOld = at(-8, nil)
  local s1, f1, g1 = at(0, 0.5)
  T.eq(f1, 0, "not braking")
  near(g1, 10, 1e-6, "the comfort gap")
  near(s1 - s0, (4 + 20 * 0.35 - GD.WALL_K * 10) + 400 / 18 - 20, 1e-6, "the stop keeps WALL_K of it")
  local s2, f2, g2 = at(-8, 0.5)
  T.eq(f2, 1, "braking hard")
  near(s2, s0, 1e-9, "the stop as without followT")
  near(g2, gOld, 1e-9, "the gap as without followT")
end)

-- The load --------------------------------------------------------------------------------------

T.test("guard: check + leadStop with 10 cars within 1 ms", function()
  local list = {}
  for i = 1, 5 do list[#list + 1] = car(i, -1.75, 40 + 30 * i, 0, -15) end   -- oncoming in their lane
  for i = 1, 3 do list[#list + 1] = car(10 + i, 1.75, 60 + 40 * i, 0, 15) end -- leads ahead
  list[#list + 1] = car(20, 2.6, 90, 0, 0, {parked = true})
  list[#list + 1] = car(21, -30, 70, 12, 0)                                    -- crossing
  local S = traffic(list)
  local prof = profile(20)
  local ego = {path = PATH, prof = prof, s = S0, v = 20, dims = DIMS, stopA = STOP_A}
  local N = 200
  local t0 = os.clock()
  for _ = 1, N do
    GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
    GD.check(S, ego, STYLE)
  end
  local ms = (os.clock() - t0) * 1000 / N
  io.write(string.format("guard: 10 cars, check + leadStop %.3f ms per round\n", ms))
  T.ok(ms < 1, "under 1 ms per round: " .. ms)
end)

-- 0.4.3 L1: an oncoming car holding its lane (fearless/meet holdsLane, style.meetLat0 / meetLatRate /
-- meetLatV) is predicted with a narrower sideways uncertainty: the game's traffic meets at ~1 m between
-- the bodies without slowing. Here the own line runs at x 1.2 (its body x 0.25 .. 2.15, close to the
-- divider at x 0) so that a 0.4 m gap still leaves the oncoming 1.94 m car's near side (0.25 - gap) on its
-- own side of the divider (holding its lane). A style without the keys keeps guardLat0 + UNC_LAT_RATE for
-- it (0.2 + 0.15 t: ~0.5 m at the meeting ~2 s ahead > 0.4 m).
local MEET_X = 1.2
local MEET_PATH
do
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = MEET_X, y = y, z = 0, hw = 3.5} end
  MEET_PATH = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end

local function meetCheck(gap, vx, sty)
  local S = TR.new(STYLE)
  local list = {car(9, MEET_X - 0.95 - gap - 0.97, 60, vx or 0, -11.6, {wid = 1.94, hx = 0, hy = -1})}
  -- (a running track: its d settled over GD.SETTLE_FIXES fixes, 0.4.4 P2)
  for i = GD.SETTLE_FIXES - 1, 0, -1 do
    TR.track(S, priorFrame(list, 0.1 * i), -0.1 * i)
    TR.project(S, CENTRE, {x = MEET_X, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  T.eq(S.tracks[9].class, "oncoming", "class")
  local prof = SP.profile(MEET_PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3),
    vMax = 15, v0 = 15, sStart = S0})
  return GD.check(S, {path = MEET_PATH, prof = prof, s = S0, v = 15, dims = DIMS, stopA = STOP_A}, sty)
end

local function withoutMeetKeys()
  local sty = {}
  for k, x in pairs(STYLE) do sty[k] = x end
  sty.meetLat0, sty.meetLatRate, sty.meetLatV = nil, nil, nil
  return sty
end

T.test("guard: an oncoming car holding its lane 1.0 m and 0.4 m from the own body -> none, no conflict "
  .. "(fearless); without the meet keys the 0.4 m one conflicts as before", function()
  local r = meetCheck(1.0, 0, STYLE)
  T.eq(r.action, "none", "1.0 m: action")
  T.eq(r.tc, nil, "1.0 m: no conflict")
  r = meetCheck(0.4, 0, STYLE)
  T.eq(r.action, "none", "0.4 m: action")
  T.eq(r.tc, nil, "0.4 m: no conflict (0.1 + 0.03 t < 0.4 within the horizon)")
  local old = meetCheck(0.4, 0, withoutMeetKeys())
  T.ok(old.tc ~= nil, "0.4 m, no meet keys: the guard's envelope (0.2 + 0.15 t) conflicts: "
    .. tostring(old.tc) .. " " .. tostring(old.action))
  local old1 = meetCheck(1.0, 0, withoutMeetKeys())
  T.eq(old1.tc, nil, "1.0 m, no meet keys: no conflict within 4 s either (as before)")
end)

-- (q129) A slower car the own one is passing (opts.passing), 0.5 m beside the own body on the line at MEET_X:
-- the growing box (0.2 + 0.15 t) conflicts as the own car comes alongside ~2.5 s ahead; passed, it keeps
-- the narrow envelope (0.1 + 0.03 t) while its sideways speed is under meetLatV, not when it drifts.
local function passCheck(gap, vx, passing)
  local S = TR.new(STYLE)
  local list = {car(9, MEET_X + 0.95 + gap + 0.97, S0 + 40, vx or 0, 10, {wid = 1.94, hx = 0, hy = 1})}
  for i = GD.SETTLE_FIXES - 1, 0, -1 do
    TR.track(S, priorFrame(list, 0.1 * i), -0.1 * i)
    TR.project(S, CENTRE, {x = MEET_X, y = S0 + 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  local prof = SP.profile(MEET_PATH, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3),
    vMax = 25, v0 = 25, sStart = S0 + 100})
  return GD.check(S, {path = MEET_PATH, prof = prof, s = S0 + 100, v = 25, dims = DIMS, stopA = STOP_A}, STYLE,
    {passing = passing and {[9] = true} or nil})
end

T.test("guard: a car being passed 0.5 m beside the own body -> the narrow envelope, no conflict; "
  .. "not passed or drifting -> the growing box conflicts (q129)", function()
  local plain = passCheck(0.5, 0, false)
  T.ok(plain.tc ~= nil, "not passed: a conflict " .. tostring(plain.tc) .. " " .. tostring(plain.action))
  local passed = passCheck(0.5, 0, true)
  T.eq(passed.tc, nil, "passed: no conflict")
  T.eq(passed.action, "none", "passed: action")
  local drift = passCheck(0.5, -0.8, true)
  T.ok(drift.tc ~= nil, "passed but drifting 0.8 m/s: a conflict " .. tostring(drift.tc))
end)

T.test("guard: an oncoming car drifting towards us at 1 m/s 0.4 m off -> the guard's full envelope (a conflict)",
  function()
  -- vx 1 towards the own side (+x): not holding its lane
  local r = meetCheck(0.4, 1, STYLE)
  T.ok(r.tc ~= nil, "drifting: a conflict " .. tostring(r.tc) .. " " .. tostring(r.action))
end)

-- (q142) A wide oncoming car (2.28 x 5.41 m) in its own lane of a 7 m road: its body lies 0.2 m over the divider
-- (near side x 0.14) and keeps 0.46 m to the own body (near side x 0.6 on the line at WIDE_X), the log case of the 0.4.29 drive (own d
-- 1.2, car d -1.3, 69 brakes). Its near side over the divider took it out of holdsLane, so the guard swept
-- the full box (0.2 + 0.15 t, 0.55 m at the meeting) over a 0.46 m gap. A settled, measured, moving, not
-- drifting track keeps the narrow envelope (GD.LANE_TOL); the line's own prediction (the meeting point on the
-- predicted line, the lane entry's measured offset) stays the judge of every real overlap.
local WIDE_X = 1.55 -- the own line (body x 0.6 .. 2.5): a 0.46 m gap puts the car's near side at x 0.14, over the divider
local function lineAt(f)
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = f(y), y = y, z = 0, hw = 3.5} end
  return P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end
local WIDE_PATH = lineAt(function() return WIDE_X end)
local function wideCheck(o)
  local S = TR.new(STYLE)
  local list = {car(9, WIDE_X - 0.95 - (o.gap or 0.46) - 1.14, o.y or 60, o.vx or 0, -(o.v or 11.6),
    {wid = 2.28, len = 5.41, hx = 0, hy = -1})}
  -- (the calm run: GD.LANE_CALM_S of fixes at 0.1 s, o.frames overrides the count)
  -- (o.gapLo..o.gapHi: the frames i (0.1 i s before the last) not observed; o.unseen: the check that long after
  -- the last observation)
  for i = (o.frames or math.ceil(GD.LANE_CALM_S / 0.1) + 1) - 1, 0, -1 do
    if not (o.gapLo and i >= o.gapLo and i <= o.gapHi) then
      TR.track(S, priorFrame(list, 0.1 * i), -0.1 * i)
      TR.project(S, CENTRE, {x = WIDE_X, y = 1.3, z = 0, halfLen = 2.3})
    end
  end
  if o.unseen then S.clock = S.clock + o.unseen end
  TR.classify(S)
  T.eq(S.tracks[9].class, "oncoming", "class")
  if o.dimsKnown == false then S.tracks[9].dimsKnown = false end
  local path = o.path or WIDE_PATH
  local prof = SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(STOP_A), aAccel = SP.const(3),
    vMax = 15, v0 = 15, sStart = S0})
  local ego = {path = path, prof = prof, s = S0, v = 15, dims = DIMS, stopA = STOP_A}
  if o.entryD then ego.oncomingOffset = function() return o.entryD end end
  local tol = GD.LANE_TOL
  if o.oldEnvelope then GD.LANE_TOL = 0 end
  local r = GD.check(S, ego, STYLE)
  GD.LANE_TOL = tol
  return r
end

T.test("guard (q142): a wide oncoming car in its lane 0.46 m off the own body, 0.14 m over the divider -> no "
  .. "conflict; the old envelope conflicted", function()
  local r = wideCheck({})
  T.eq(r.tc, nil, "no conflict")
  T.eq(r.action, "none", "action")
  local old = wideCheck({oldEnvelope = true})
  T.ok(old.tc ~= nil, "without LANE_TOL the full box conflicted: " .. tostring(old.tc))
  T.eq(wideCheck({y = 30}).tc, nil, "30 m: no conflict either")
end)

T.test("guard (q142): unknown dimensions or a car drifting at 0.45 m/s towards the own side keep the full "
  .. "envelope (a conflict)", function()
  local unk = wideCheck({dimsKnown = false})
  T.ok(unk.tc ~= nil, "unknown dims: a conflict " .. tostring(unk.tc))
  local drift = wideCheck({vx = 0.45})
  T.ok(drift.tc ~= nil, "drifting 0.45 m/s: a conflict " .. tostring(drift.tc))
  local away = wideCheck({vx = -0.45})
  T.eq(away.tc, nil, "drifting away: none")
  -- a fast car (over LANE_TOL_MAX_V): the full envelope
  local fast = wideCheck({v = GD.LANE_TOL_MAX_V + 3})
  T.ok(fast.tc ~= nil, "a fast car: a conflict " .. tostring(fast.tc))
  -- a car that has been calm for under LANE_CALM_S (it has just stopped drifting): the full envelope
  local fresh = wideCheck({frames = math.floor(GD.LANE_CALM_S / 0.1) - 3})
  T.ok(fresh.tc ~= nil, "calm for under LANE_CALM_S: a conflict " .. tostring(fresh.tc))
end)

-- (Codex re-review of q142, 3) the line closer to the centre only AFTER the car's current place: the bodies keep
-- 0.46 m there and the line itself brings them closer at the meeting
T.test("guard (q142): the own line closer to the centre at the meeting point -> a conflict, brake at 30 m and "
  .. "60 m", function()
  local function f(y) return WIDE_X - 0.65 * math.max(0, math.min(1, (50 - y) / 10)) end
  local path = lineAt(f)
  -- the start-time body gap: 0.46 m at the car's current place (the own body 2.5 wide at x 0.6 .. 2.5 less 1.9)
  local own = {x = f(60), y = 60, yaw = math.pi / 2, hl = 2.3, hw = 0.95}
  local car = {x = WIDE_X - 0.95 - 0.46 - 1.14, y = 60, yaw = math.pi / 2, hl = 2.7, hw = 1.14}
  T.ok(not TR.overlap(own, car, 0.4), "the start gap is over 0.4 m")
  T.ok(TR.overlap(own, car, 0.5), "and under 0.5 m")
  T.ok(wideCheck({path = path}).tc ~= nil, "a conflict at the meeting point")
  T.eq(wideCheck({path = path, y = 30}).action, "brake", "brake at 30 m")
  T.eq(wideCheck({path = path}).action, "brake", "brake at 60 m")
end)

-- (Codex re-review of q142, 1) a gap in the observations restarts the calm run: the tolerance needs a fresh
-- LANE_CALM_S of observations, and a track not observed within the fresh time (its real age) has none
T.test("guard (q142): an observation gap or an unseen track -> the full envelope until a fresh calm run", function()
  local base = wideCheck({})
  T.eq(base.tc, nil, "the steady car: no conflict")
  -- seen 3.1 s, unseen 0.8 s (frames 39..30 missing), seen again 3 s: the calm run restarted at the gap's end
  local gap = wideCheck({frames = 40, gapLo = 1, gapHi = 8})
  T.ok(gap.tc ~= nil, "re-seen after a 0.9 s gap: a conflict " .. tostring(gap.tc))
  local gapLong = wideCheck({frames = 70, gapLo = 31, gapHi = 38})
  T.eq(gapLong.tc, nil, "3 s of calm after the gap: no conflict")
  local gapShort = wideCheck({frames = 60, gapLo = 21, gapHi = 28})
  T.ok(gapShort.tc ~= nil, "2 s of calm after the gap: a conflict " .. tostring(gapShort.tc))
  -- a gap of one missed round keeps the run
  T.eq(wideCheck({frames = 40, gapLo = 5, gapHi = 5}).tc, nil, "one missed round: no conflict")
  -- the check 0.7 s after the last observation (the age clamp stays at the fresh limit)
  local unseen = wideCheck({unseen = 0.7})
  T.ok(unseen.tc ~= nil, "unseen 0.7 s: a conflict " .. tostring(unseen.tc))
  T.ok(wideCheck({unseen = 0.7, y = 45}).action ~= "none", "unseen 0.7 s at 45 m: braking")
end)

-- (Codex re-review of q142, 2) a car that starts to drift towards the own line gets the full envelope at once,
-- and the tolerance needs a body gap of LANE_TOL_GAP in the guard's own prediction
T.test("guard (q142): a drift of 0.10 m/s, or a predicted body gap of 0.25 m -> the full envelope at once", function()
  local steady = wideCheck({vx = 0.05})
  T.eq(steady.tc, nil, "0.05 m/s: no conflict")
  local drift = wideCheck({vx = 0.12})
  local full = wideCheck({vx = 0.12, oldEnvelope = true})
  T.ok(drift.tc ~= nil, "0.12 m/s: a conflict " .. tostring(drift.tc))
  T.eq(drift.action, full.action, "the same action as the full margin: " .. tostring(full.action))
  -- the own line 0.21 m closer to the centre: bodies 0.25 m apart
  local near = lineAt(function() return WIDE_X - 0.21 end)
  local r = wideCheck({path = near})
  T.ok(r.tc ~= nil, "0.25 m body gap: a conflict " .. tostring(r.tc))
  T.eq(r.action, wideCheck({path = near, oldEnvelope = true}).action, "the full margin's action")
  local g = GD.LANE_TOL_GAP
  GD.LANE_TOL_GAP = 0
  local open = wideCheck({path = near})
  GD.LANE_TOL_GAP = g
  T.eq(open.tc, nil, "(without LANE_TOL_GAP the narrow envelope passed it)")
end)

T.test("guard (q142): the own car 1.4 m off its line towards the centre in a lane entry -> brake at 30 m "
  .. "(the measured offset; test_vown_swerve checks production's offset at 30 and 60 m)", function()
  local r = wideCheck({entryD = -1.4, y = 30})
  T.eq(r.action, "brake", "brake: " .. tostring(r.tc))
  T.ok(wideCheck({entryD = -1.4}).tc ~= nil, "a conflict at 60 m")
end)

-- A respawned oncoming car (0.4.4 P2, the 28.11. play test's 31191): behind
-- the own car, then under the same id far ahead in our lane, its first fixes'
-- d jumping. fixes = {{x, y}, ...} at -0.1 (n - i) s, each projected.
local function respawned(fixes)
  local S = TR.new(STYLE)
  local n = #fixes
  TR.track(S, {car(9, -1.75, -60, 0, -20)}, -0.1 * n - 0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  for i, f in ipairs(fixes) do
    TR.track(S, {car(9, f[1], f[2], 0, -20)}, -0.1 * (n - i))
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  return S
end

-- Codex re-review of P1c, finding 1: a fresh oncoming track at vy (fixes as
-- respawned's), the own car at v with a weak brake (stopA).
local function respawnedV(fixes, vy)
  local S = TR.new(STYLE)
  local n = #fixes
  TR.track(S, {car(9, -1.75, -60, 0, vy)}, -0.1 * n - 0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  for i, f in ipairs(fixes) do
    TR.track(S, {car(9, f[1], f[2], 0, vy)}, -0.1 * (n - i))
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  return S
end
-- (P1g) an ordinary respawned car that the hold still holds: own 20 m/s,
-- stopA 8, the car at 12 m/s 124 m ahead
local SLOW = {{-1.0, 126.4}, {1.75, 125.2}, {1.75, 124}}

T.test("guard: a respawned oncoming track whose first fixes' d jumps -> no brake while its conflict is beyond "
  .. "SETTLE_TC; braked once its d agrees over SETTLE_FIXES fixes (0.4.4 P2)", function()
  local S = respawned({{-1.0, 126}, {1.75, 124}, {1.75, 122}})
  local tr = S.tracks[9]
  T.eq(tr.gen, 2, "a new generation")
  T.eq(tr.fresh, true, "fresh")
  T.eq(tr.class, "oncoming", "class")
  T.eq(tr.dFix, 2, "two agreeing fixes after the jump")
  -- (Codex review of P2: at 122 m the delayed curtain already meets it, so
  -- braking after the hold would come too late: no hold, it brakes)
  local r = check(S, 20)
  T.eq(r.action, "brake", "not held where the hold would make the brake late")
  T.eq(r.settle, nil, "no hold")
  -- (P1g) at 144 m braking at 0.8 x stopA a round after each check no longer
  -- stops clear of a 20 m/s car: not held, but its 4 s curtain is clear (none
  -- either way, no brake)
  S = respawned({{-1.0, 148}, {1.75, 146}, {1.75, 144}})
  T.eq(S.tracks[9].fresh, true, "fresh")
  r = check(S, 20)
  T.eq(r.action, "none", "144 m: none")
  T.eq(r.settle, nil, "144 m: not held")
  -- a 12 m/s car 124 m ahead: braking at every round of the hold still stops: held
  S = respawnedV(SLOW, -12)
  T.eq(S.tracks[9].fresh, true, "fresh")
  r = check(S, 20)
  T.eq(r.action, "none", "held")
  T.eq(r.settle, 9, "res.settle")
  T.ok(r.settleTc and r.settleTc > GD.SETTLE_TC, "its conflict beyond SETTLE_TC: " .. tostring(r.settleTc))
  -- the same place with a settled d: the guard brakes as before
  S = respawned({{-1.0, 126}, {1.75, 124}, {1.75, 122}, {1.75, 120}})
  T.eq(S.tracks[9].dFix, 3, "three agreeing fixes")
  r = check(S, 20)
  T.eq(r.action, "brake", "settled: brake")
  T.eq(r.settle, nil, "no hold")
  -- a long-tracked car (not fresh) is never held
  S = traffic({car(9, 1.75, 122, 0, -20)})
  S.tracks[9].fresh = nil
  T.eq(check(S, 20).action, "brake", "not fresh: brake")
end)

T.test("guard: a respawned oncoming track with a jittering d but its conflict within SETTLE_TC -> brakes "
  .. "(safety first, 0.4.4 P2)", function()
  local S = respawned({{-1.0, 74}, {1.75, 72}})
  T.eq(S.tracks[9].fresh, true, "fresh")
  T.ok(S.tracks[9].dFix < GD.SETTLE_FIXES, "not settled")
  local r = check(S, 20)
  T.eq(r.action, "brake", "brake")
  T.ok(r.tc and r.tc <= GD.SETTLE_TC, "tc within SETTLE_TC: " .. tostring(r.tc))
end)

-- Codex review of P2, finding 1: own 30 m/s, a new oncoming car at 10 m/s in
-- our lane. fixes(y, jitter, n) builds a respawned track whose last fix is
-- at y, n fixes 0.1 s apart, d alternating by jitter (0: agreeing).
local function respawnedAt(y, jitter, n)
  local fixes = {{-1.0, y + 1 * n + 2}}
  for i = n - 1, 0, -1 do
    local x = 1.75 + ((jitter > 0 and i % 2 == 1) and jitter or 0)
    fixes[#fixes + 1] = {x, y + 1 * i}
  end
  local S = TR.new(STYLE)
  local m = #fixes
  TR.track(S, {car(9, -1.75, -60, 0, -10)}, -0.1 * m - 0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  for i, f in ipairs(fixes) do
    TR.track(S, {car(9, f[1], f[2], 0, -10)}, -0.1 * (m - i))
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  return S
end

T.test("guard: a fresh oncoming track (own 30, it 10 m/s) brakes no later than a settled one, with two stable "
  .. "fixes or a jittering d (Codex review of P2, finding 1)", function()
  -- the settled guard's first brake, scanning in from far
  local yB
  for y = 220, 60, -1 do
    local S = traffic({car(9, 1.75, y, 0, -10)})
    S.tracks[9].fresh = nil
    local r = check(S, 30)
    if r.action == "brake" then
      yB = y
      T.eq(r.best, false, "the settled guard brakes in time (braking now avoids it)")
      T.ok(r.tc and r.tc > GD.SETTLE_TC, "its tc beyond SETTLE_TC: " .. tostring(r.tc))
      break
    end
  end
  T.ok(yB ~= nil, "a first brake found")
  for _, jit in ipairs({0, 0.43}) do
    local S = respawnedAt(yB, jit, 2)
    local tr = S.tracks[9]
    T.eq(tr.fresh, true, "fresh " .. jit)
    T.ok(tr.dFix < GD.SETTLE_FIXES, "not settled " .. jit)
    local r = check(S, 30)
    T.eq(r.action, "brake", "brakes at the settled guard's first brake, jitter " .. jit)
    T.eq(r.best, false, "in time, jitter " .. jit)
    T.eq(r.settle, nil, "not held, jitter " .. jit)
  end
end)

T.test("traffic: fresh is bounded: it ends at FRESH_FIXES agreeing fixes and never re-arms on a later d jump; "
  .. "it ends after FRESH_S whatever d does (Codex review of P2, finding 3)", function()
  local S = respawned({{-1.0, 160}, {1.75, 158}, {1.75, 156}, {1.75, 154}})
  local tr = S.tracks[9]
  T.eq(tr.dFix, 3, "settled")
  T.eq(tr.fresh, nil, "fresh ended")
  -- a real swerve 0.5 m on the next fix: dFix restarts, fresh stays off
  TR.track(S, {car(9, 1.25, 152, 0, -20)}, 0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  T.eq(tr.dFix, 1, "dFix restarted")
  T.eq(tr.fresh, nil, "not re-armed")
  -- a d jittering on every fix: fresh ends after FRESH_S
  local fixes = {{-1.0, 170}}
  for i = 1, 6 do fixes[#fixes + 1] = {1.75 + (i % 2) * 0.5, 170 - 2 * i} end
  S = respawned(fixes)
  T.eq(S.tracks[9].dFix, 1, "never settled")
  T.eq(S.tracks[9].fresh, nil, "fresh ended after FRESH_S")
end)

T.test("traffic: a car returning after more than LOST_S far ahead (gen + 1) passes the distance test: not fresh "
  .. "(Codex review of P2, finding 3)", function()
  local S = TR.new(STYLE)
  TR.track(S, {car(9, -1.75, 300, 0, -20)}, -3)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.track(S, {}, -1.5) -- (not listed for more than LOST_S: dropped)
  T.eq(S.tracks[9], nil, "dropped")
  TR.track(S, {car(9, -1.75, 260, 0, -20)}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  local tr = S.tracks[9]
  T.eq(tr.gen, 2, "a new generation")
  T.eq(tr.fresh, nil, "not fresh beyond FRESH_DS")
end)


local function checkA(S, v, stopA, o)
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(stopA), aAccel = SP.const(3), vMax = v,
    v0 = v, sStart = S0})
  return GD.check(S, {path = PATH, prof = prof, s = S0, v = v, dims = DIMS, stopA = stopA}, STYLE, o)
end

T.test("guard: the settle hold's curtain is swept until the own car stops: own 20 m/s with stopA 1.85, a fresh "
  .. "oncoming car 132 m ahead at 12 m/s -> not held (Codex re-review of P1c, finding 1)", function()
  local S = respawnedV({{-1.0, 136}, {1.75, 134}, {1.75, 132}}, -12)
  local tr = S.tracks[9]
  T.eq(tr.fresh, true, "fresh")
  T.ok(tr.dFix < GD.SETTLE_FIXES, "not settled")
  T.eq(tr.class, "oncoming", "class")
  local r = checkA(S, 20, 1.85)
  T.eq(r.settle, nil, "not held (the post-hold curtain meets it past the guard's horizon)")
  -- (the normal curtain keeps the guard's horizon: the same action as for the
  -- car settled, whatever it is - no hold changes it)
  S.tracks[9].fresh = nil
  local r2 = checkA(S, 20, 1.85)
  T.eq(r.action, r2.action, "the action of the settled car: " .. tostring(r2.action))
  T.eq(r.tc, r2.tc, "its tc")
  -- 20 m farther (152 m) the stop still meets it after the horizon: never held
  S = respawnedV({{-1.0, 156}, {1.75, 154}, {1.75, 152}}, -12)
  T.eq(checkA(S, 20, 1.85).settle, nil, "152 m: not held")
end)

T.test("guard: an invalid hz (0, NaN, negative) never holds: the 122 m case brakes and the 144 m case that "
  .. "settles at 10 Hz is not held (Codex re-review of P1c, finding 1)", function()
  for _, hz in ipairs({0, 0 / 0, -10}) do
    local S = respawned({{-1.0, 126}, {1.75, 124}, {1.75, 122}})
    local r = check(S, 20, {hz = hz})
    T.eq(r.settle, nil, "122 m: no hold, hz " .. tostring(hz))
    T.eq(r.action, "brake", "122 m: brake, hz " .. tostring(hz))
    S = respawnedV(SLOW, -12)
    r = check(S, 20, {hz = hz})
    T.eq(r.settle, nil, "12 m/s at 124 m: no hold, hz " .. tostring(hz))
  end
  -- (and at the default rate that case settles: an ordinary brake; P1g: the
  -- 20 m/s car at 144 m no longer settles at all, see above)
  local S = respawnedV(SLOW, -12)
  T.eq(check(S, 20).settle, 9, "12 m/s at 124 m, 10 Hz: held")
  T.eq(check(S, 20, {hz = 10}).settle, 9, "12 m/s at 124 m, hz 10: held")
end)

T.test("traffic + guard: a fresh track missing from the picture for 0.5 s is no longer fresh and holds no brake "
  .. "(Codex re-review of P1c, finding 2)", function()
  local S = respawnedV(SLOW, -12)
  T.eq(check(S, 20).settle, 9, "observed now: held")
  -- 0.5 s on, only another car (far behind) observed: the clock moves, tr.t stays
  TR.track(S, {car(7, -1.75, -80, 0, -20)}, 0.5)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  local tr = S.tracks[9]
  T.ok(tr ~= nil and tr.t == 0, "the track kept, not observed since 0")
  T.eq(S.clock, 0.5, "the clock")
  T.eq(tr.fresh, nil, "not fresh once unobserved beyond SEEN_S")
  local r = check(S, 20)
  T.eq(r.settle, nil, "no hold")
  -- the guard alone (fresh forced back on) holds nothing for an unobserved track
  tr.fresh = true
  local r2 = check(S, 20)
  T.eq(r2.settle, nil, "guard: no hold for an unobserved track")
  T.eq(r2.action, r.action, "the same action as without the hold")
  -- observed again within SEEN_S of the clock: the guard may hold once more (bounded by FRESH_S)
  S = respawned({{-1.0, 148}, {1.75, 146}, {1.75, 144}})
  TR.track(S, {car(7, -1.75, -80, 0, -20)}, 0.15)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[9].fresh, true, "0.15 s unobserved: still fresh")
end)

-- Codex's second re-review (P1g), finding 1: own 20.44 m/s, stopA 7.92, a
-- line swinging 1.6 m towards the centre line around y = 30 (a raised
-- cosine 30 m long); a fresh oncoming car 52 m ahead at 5 m/s, 0.75 m off
-- its lane's middle. Braking at late (now) stops inside the swing, in its
-- way; braking at the hold's end (0.95 s) passes the swing first.
local SWING
do
  local nodes = {}
  for y = -100, 600, 2.5 do
    local u = (y - 30) / 15
    local x = 1.75 - (abs(u) < 1 and 1.6 * 0.5 * (1 + math.cos(math.pi * u)) or 0)
    nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = 3.5}
  end
  SWING = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end

T.test("guard: the settle hold needs braking at every round of the hold to clear, not just at its end: a "
  .. "curving line where braking now hits and at the hold's end clears -> brake, not held (P1g, finding 1)",
  function()
  local S = respawnedV({{-1.75, 53}, {-1.0, 52.5}, {-1.0, 52}}, -5)
  local tr = S.tracks[9]
  T.eq(tr.fresh, true, "fresh")
  T.ok(tr.dFix < GD.SETTLE_FIXES, "not settled")
  T.eq(tr.class, "oncoming", "class")
  local v, a = 20.44, 7.92
  local prof = SP.profile(SWING, {aLat = SP.const(8), aBrake = SP.const(a), aAccel = SP.const(3), vMax = v,
    v0 = v, sStart = S0})
  local r = GD.check(S, {path = SWING, prof = prof, s = S0, v = v, dims = DIMS, stopA = a}, STYLE)
  T.eq(r.settle, nil, "not held")
  T.eq(r.action, "brake", "brake")
  -- (the case itself: the curtain braking at late hits, at the hold's end it clears)
  local buf, po = {}, {lat0 = STYLE.guardLat0}
  local toward = env.require("fearless/meet").holdsLane(tr, S.rhd == true, STYLE.meetLatV)
  if toward then po = {lat0 = STYLE.meetLat0, latRate = STYLE.meetLatRate + math.max(0, toward)} end
  local function other(t) return TR.predict(S, tr, t, buf, po) end
  T.ok(TR.sweep(GD.curtain(SWING, S0, v, a, 0.45, DIMS), other, 0, 4) ~= nil, "braking now hits")
  T.eq(TR.sweep(GD.curtain(SWING, S0, v, a, 0.95, DIMS), other, 0, 4), nil, "braking at the hold's end clears")
end)

-- Codex's third review (P1j), item 1: a line swinging towards the centre line
-- (a raised cosine, amp m, 30 m long around y = yc). The settle hold checked
-- only SETTLE_A_K x stopA: that weaker brake's line passes the swing before
-- the fresh oncoming car arrives, the full brake stops in it.
local function swingAt(yc, amp)
  local nodes = {}
  for y = -100, 600, 2.5 do
    local u = (y - yc) / 15
    nodes[#nodes + 1] = {x = 1.75 - (abs(u) < 1 and amp * 0.5 * (1 + math.cos(math.pi * u)) or 0), y = y, z = 0,
      hw = 3.5}
  end
  return P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end

T.test("guard: the settle hold needs every brake level from stopA to SETTLE_A_K x stopA to clear at every round: "
  .. "a curve where the full brake stops in the oncoming car's way, the weaker one past it -> brake, not held "
  .. "(P1j, item 1)",
  function()
  local buf = {}
  local function case(yc, amp, v, a, vy, y)
    local path = swingAt(yc, amp)
    local S = respawnedV({{-1.75, y + 1}, {-1.0, y + 0.5}, {-1.0, y}}, vy)
    local tr = S.tracks[9]
    T.eq(tr.fresh, true, "fresh")
    T.ok(tr.dFix < GD.SETTLE_FIXES, "not settled")
    local prof = SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(a), aAccel = SP.const(3), vMax = v,
      v0 = v, sStart = S0})
    local r = GD.check(S, {path = path, prof = prof, s = S0, v = v, dims = DIMS, stopA = a}, STYLE)
    local po = {lat0 = STYLE.guardLat0}
    local toward = env.require("fearless/meet").holdsLane(tr, S.rhd == true, STYLE.meetLatV)
    if toward then po = {lat0 = STYLE.meetLat0, latRate = STYLE.meetLatRate + math.max(0, toward)} end
    local function other(t) return TR.predict(S, tr, t, buf, po) end
    -- (swept as the hold sweeps: until the stop + SETTLE_STOP_PAD, at least the horizon)
    local function hits(aa, dd)
      local h = math.max(GD.HORIZON, dd + v / aa + GD.SETTLE_STOP_PAD)
      return TR.sweep(GD.curtain(path, S0, v, aa, dd, DIMS), other, 0, h) ~= nil
    end
    return r, hits
  end
  -- 18 m/s at 6.45 on a 2.8 m swing, and 20.44 m/s on a 30 m one: the full
  -- brake at late (0.45 s, the guard's) stops in the swing, in the car's way;
  -- 0.8 x stopA passes the swing first at every round of the hold (the false
  -- margin) -> brake now, not held
  for _, c in ipairs({{20, 2.8, 18, -8, 50}, {30, 2.8, 20.44, -5, 56}}) do
    local r, hits = case(c[1], c[2], c[3], 6.45, c[4], c[5])
    local tag = c[3] .. " m/s"
    T.eq(hits(6.45, 0.45), true, tag .. ": the full brake at late hits")
    for dd = 0.55, 1.051, 0.1 do
      T.eq(hits(6.45 * GD.SETTLE_A_K, dd), false, tag .. ": 0.8 x stopA at " .. dd .. " s clears")
    end
    T.eq(r.settle, nil, tag .. ": not held")
    T.eq(r.action, "brake", tag .. ": brake")
  end
end)

-- Codex review B (P1k item 2): six levels at most left 4.5 m between the
-- brake points at 30 m/s and 5 m/s^2. The levels the hold sweeps (one round:
-- the same delay) must stop at most SETTLE_LEVEL_DS apart.
T.test("guard: the settle hold's brake levels stop at most SETTLE_LEVEL_DS apart at 30 m/s with stopA 5, the cost "
  .. "bounded (P1k item 2)", function()
  local far = TR.SPAWN_MIN
  TR.SPAWN_MIN = math.huge -- (the 1 m/s car as measured, q126: the levels are what is tested)
  local S = respawnedV({{-1.0, 144}, {1.75, 142}, {1.75, 140}}, -1)
  TR.SPAWN_MIN = far
  local tr = S.tracks[9]
  T.eq(tr.fresh, true, "fresh")
  T.ok(tr.dFix < GD.SETTLE_FIXES, "not settled")
  T.eq(tr.class, "oncoming", "class")
  local calls, curtain = {}, GD.curtain
  GD.curtain = function(path, s0, v0, a, delay, dims)
    calls[#calls + 1] = {a = a, d = delay}
    return curtain(path, s0, v0, a, delay, dims)
  end
  local prof = SP.profile(PATH, {aLat = SP.const(8), aBrake = SP.const(5), aAccel = SP.const(3), vMax = 30,
    v0 = 30, sStart = S0})
  local ok, r = pcall(GD.check, S, {path = PATH, prof = prof, s = S0, v = 30, dims = DIMS, stopA = 5}, STYLE,
    {horizon = 10})
  GD.curtain = curtain
  T.ok(ok, "check runs: " .. tostring(r))
  -- the settle sweeps: the delay with the most distinct levels
  local by = {}
  for _, c in ipairs(calls) do
    local k = string.format("%.3f", c.d)
    by[k] = by[k] or {}
    by[k][string.format("%.6f", c.a)] = c.a
  end
  local best = {}
  for _, set in pairs(by) do
    local list = {}
    for _, a in pairs(set) do list[#list + 1] = a end
    if #list > #best then best = list end
  end
  T.ok(#best >= 2, "the hold swept several levels: " .. #best)
  table.sort(best, function(a, b) return a > b end)
  local gapMax = 0
  for i = 2, #best do
    gapMax = math.max(gapMax, 900 / (2 * best[i]) - 900 / (2 * best[i - 1]))
  end
  T.ok(gapMax <= GD.SETTLE_LEVEL_DS + 1e-6, "consecutive stops at most SETTLE_LEVEL_DS apart: " .. gapMax)
  -- the count from SETTLE_LEVEL_DS: 22.5 m between 5 and 4 m/s^2 -> 12 steps
  T.eq(GD.settleLevels(30, 5, 4, 1), 12, "12 steps")
  -- the cost bound: past SETTLE_SWEEPS no hold (nil)
  T.eq(GD.settleLevels(30, 5, 4, math.floor(GD.SETTLE_SWEEPS / 13) + 1), nil, "past the sweep budget")
  T.ok(GD.settleLevels(30, 5, 4, 8) ~= nil, "a usual hold (8 rounds) fits the budget")
end)

-- Finding 2: own 30 m/s with stopA 5, a car standing at 30 degrees on the own
-- line. The curtain braking at late (0.45 s) needs 13.5 + 90 = 103.5 m from
-- the own front (y 3.6): it stands still at y 107.1.
local function angled(y)
  local S = TR.new(STYLE)
  local c = car(9, 1.75, y, 0, 0, {hx = math.sin(math.rad(30)), hy = -math.cos(math.rad(30))})
  TR.track(S, {c}, -0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.track(S, {c}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

T.test("guard: a stopped car is checked until the own car's full stop, not only 4 s: own 30 m/s with stopA 5 "
  .. "brakes where braking still clears an angled standing car (P1g, finding 2)", function()
  -- its nearest corner 2.4 m before its centre: braking first at y 105 would
  -- stop 0.3 m short of it only with no margin at all; the 4 s curtain
  -- first brakes at y 94 (stopping into it)
  local S = angled(105)
  T.ok((S.tracks[9].speed or 0) < 0.5, "stopped")
  local r = checkA(S, 30, 5)
  T.eq(r.action, "brake", "105 m: brake")
  r = checkA(angled(100), 30, 5)
  T.eq(r.action, "brake", "100 m: brake")
  T.eq(r.best, true, "100 m: braking now no longer clears (best)")
  -- no needless early brake: farther than the full stop needs, none
  T.eq(checkA(angled(115), 30, 5).action, "none", "115 m: none")
  T.eq(checkA(angled(125), 30, 5).action, "none", "125 m: none")
end)

-- Codex's third review (P1j), item 2: own 30 m/s with stopA 2 (a full stop
-- 0.45 + 15 s, 238.5 m), a car standing skewed 30 degrees towards the own
-- lane, its centre 2.55 m off the own line (outside leadStop's centre
-- corridor, 2.4 m), its front right corner 0.35 m into the own body's lane.
local function skewed(y)
  local S = TR.new(STYLE)
  local c = car(9, 1.75 - 2.55, y, 0, 0, {hx = math.sin(math.rad(30)), hy = math.cos(math.rad(30))})
  TR.track(S, {c}, -0.1)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.track(S, {c}, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

T.test("guard: a skewed stopped car whose body reaches the own line is leadStop's lead, and the guard checks it "
  .. "until the full stop, past STOP_HMAX: own 30 m/s at 2 m/s^2 brakes where braking still clears (P1j, item 2)",
  function()
  local S = skewed(238)
  local tr = S.tracks[9]
  T.eq(tr.class, "stopped", "stopped")
  -- (a) leadStop: the body, not the centre's offset; its stop behind the
  -- nearest corner (y 238 - 2.42 at most), the own front minGap before it
  local stopS, id = GD.leadStop(S, PATH, {s = S0, v = 30, dims = DIMS}, STYLE)
  T.eq(id, 9, "leadStop: the skewed car")
  T.ok(stopS and stopS + DIMS.front <= S0 + 238 - 2.4 - STYLE.minGap + 1e-6,
    "leadStop: behind its nearest corner: " .. tostring(stopS))
  -- an aligned car the same 2.55 m off (its body 0.6 m clear of the own) is none
  local S2 = TR.new(STYLE)
  TR.track(S2, {car(9, 1.75 - 2.55, 238, 0, 0)}, 0)
  TR.project(S2, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S2)
  T.eq(select(2, GD.leadStop(S2, PATH, {s = S0, v = 30, dims = DIMS}, STYLE)), nil, "aligned 2.55 m off: no lead")
  -- (b) the guard: braking at late runs 238.5 m, past the corner -> brake;
  -- braking now (7.5 + 225 m) still clears -> not best
  local r = checkA(S, 30, 2)
  T.eq(r.action, "brake", "238 m: brake")
  T.eq(r.best, false, "238 m: braking now clears")
  -- no needless brake: beyond the full stop, none
  T.eq(checkA(skewed(250), 30, 2).action, "none", "250 m: none")
end)

-- Finding 3: an oncoming car at 37 m/s in the own lane, its last fix 0.1 s
-- old (one missed observation): the guard predicts it from where it is now.
local function seen(y, age, fixes)
  local S = TR.new(STYLE)
  TR.track(S, {car(9, -1.75, -60, 0, -37)}, -0.1 * fixes - 0.1 - age)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  for k = fixes - 1, 0, -1 do
    TR.track(S, {car(9, 1.75, y + 37 * (k * 0.1 + age), 0, -37)}, -0.1 * k - age)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  if age > 0 then -- the clock moves on with another car observed now
    TR.track(S, {car(7, -1.75, -80, 0, -20)}, 0)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  return S
end

T.test("guard: a track whose last fix is a round old is predicted from its place now (pos + vel x age): the "
  .. "same conflict and action as observed now (P1g, finding 3)", function()
  for _, n in ipairs({2, 5}) do -- fresh (two fixes) and settled
    local now, old = check(seen(130, 0, n), 20), check(seen(130, 0.1, n), 20)
    T.ok(now.tc and old.tc and abs(now.tc - old.tc) <= 0.015,
      string.format("tc now %s vs a round old %s, %d fixes", tostring(now.tc), tostring(old.tc), n))
    T.eq(old.action, now.action, "the action, " .. n .. " fixes")
    T.eq(old.settle, now.settle, "the hold, " .. n .. " fixes")
  end
  -- (the age is capped at FRESH_S: a track 0.6 s old moves on 0.4 s at most)
  local far = check(seen(130, 0.6, 5), 20)
  local cap = check(seen(130 + 37 * (0.6 - TR.FRESH_S), 0, 5), 20)
  T.ok(far.tc and cap.tc and abs(far.tc - cap.tc) <= 0.015, "capped: " .. tostring(far.tc) .. " " .. tostring(cap.tc))
end)

-- Codex's third review (P1j), item 3: a respawned standing car's velocity
-- noise (0.29 m/s, away from us) carried on by its fix's age (0.4 s; P6's
-- ageMax: up to 10 s) moved it off the brake limit (brake -> none). A track
-- below STOPPED_V is predicted where it was last seen.
local function noisy(gap, vy, age)
  local S = TR.new(STYLE)
  local c = car(1, 1.75, 3.6 + gap + 2.25, 0, vy, {hx = 0, hy = 1})
  for _, t in ipairs({-0.1 - age, -age}) do
    TR.track(S, {c}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  if age > 0 then -- the clock moves on with another car observed now
    TR.track(S, {car(7, -1.75, -80, 0, -20)}, 0)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  return S
end

T.test("guard: a standing car's velocity noise is not carried on by its age or the horizon: at the brake limit "
  .. "a 0.29 m/s noise now, with a 0.4 s and a 0.9 s old fix still brakes (P1j, item 3)", function()
  local lim
  for g = 30, 45, 0.25 do
    if check(noisy(g, 0, 0), 20).action == "brake" then lim = g end
  end
  T.ok(lim ~= nil and check(noisy(lim + 0.25, 0, 0), 20).action == "none", "the brake limit: " .. tostring(lim))
  for _, age in ipairs({0, 0.4, 0.9}) do -- (0.9: below fearless/traffic LOST_S, P6's ageMax 10)
    local S = noisy(lim, 0.29, age)
    T.eq(S.tracks[1].class, "stopped", "stopped, age " .. age)
    T.eq(check(S, 20, {ageMax = 10}).action, "brake", "brake, age " .. age)
  end
  -- (a moving car keeps its age: P1g's 37 m/s case stays covered by its test)
end)

-- Codex review B of 0.4.4 (P1k item 1): a slow track moves by its measured
-- displacement. observe(c, t1, n, step) tracks car c's fixes at t1 - k * step
-- (k = n - 1 .. 0), moved back along vel, the guard checking each round
-- (it measures what it saw); returns S and the last check's result.
local function observe(c, n, step, chk)
  local S = TR.new(STYLE)
  local r
  for k = n - 1, 0, -1 do
    local t = -k * step
    local ck = setmetatable({pos = {x = c.pos.x + c.vel.x * t, y = c.pos.y + c.vel.y * t, z = 0}}, {__index = c})
    if c.still then ck.pos = c.pos end -- (a noisy reading at a fixed place)
    TR.track(S, {ck}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
    TR.classify(S)
    if chk then r = chk(S) end
  end
  return S, r
end

T.test("guard: a car creeping towards us at 0.49 m/s (below STOPPED_V) brakes where braking for it still "
  .. "clears, seen once and measured over 1 s: own 15 m/s at 5 m/s^2 (P1k item 1, review B critical)", function()
  local function at(gap, vy, n)
    local c = car(1, 1.75, 3.6 + gap + 2.25, 0, vy, {hx = 0, hy = -1})
    local _, r = observe(c, n, 0.1, function(S) return checkA(S, 15, 5) end)
    return r
  end
  local lim
  for g = 20, 40, 0.25 do
    if at(g, 0, 2).action == "brake" then lim = g end
  end
  T.ok(lim ~= nil and at(lim + 0.25, 0, 2).action == "none", "the standing brake limit: " .. tostring(lim))
  -- the creep closes ~0.49 x 3.4 s = 1.7 m by the stop: 1 m past the standing limit still brakes
  for _, n in ipairs({2, 11}) do -- seen twice (its reading), and over 1 s (its measured creep)
    T.eq(at(lim + 1, -0.49, n).action, "brake", "creeping, " .. n .. " fixes")
  end
  T.eq(at(lim + 1, 0, 11).action, "none", "standing 1 m past the limit, 1 s seen: none")
end)

T.test("guard: a standing car 200 m ahead 0.65 m beside the own body with a 0.30 m/s reading, seen still over "
  .. "1 s: no brake over the long stopped horizon (own 30 m/s at 2 m/s^2; P1k item 1, review B major)", function()
  -- its body's near side 0.65 m from the own body's (x 2.7): its centre at 4.3
  local function at(vx, vy, n)
    local c = car(1, 4.3, 3.6 + 200 + 2.25, vx, vy, {hx = 0, hy = 1})
    c.still = true
    local S, r = observe(c, n, 0.1, function(S) return checkA(S, 30, 2) end)
    T.ok((S.tracks[1].speed or 0) < GD.STOPPED_V, "slow")
    return r
  end
  T.eq(at(0, 0, 11).action, "none", "no reading: none")
  T.eq(at(-0.3, 0, 11).action, "none", "0.30 m/s towards the line, measured still: none")
  T.eq(at(0, 0.3, 11).action, "none", "0.30 m/s along, measured still: none")
  T.eq(at(0, 0.3, 2).action, "none", "0.30 m/s along, seen twice: none")
end)

T.test("guard: a moving oncoming track 4 s old (P6's ageMax) extrapolated past the own car may have braked: "
  .. "its span from the last fix on still brakes (P1k item 1, review A)", function()
  local S = TR.new(STYLE)
  for _, t in ipairs({-0.1, 0}) do
    TR.track(S, {car(9, 1.75, 60 - 20 * t, 0, -20)}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  T.eq(checkA(S, 15, 8).action, "brake", "fresh: brake")
  S.clock = S.clock + 4 -- its last fix 4 s old: extrapolated to y -20, behind the own car
  T.eq(checkA(S, 15, 8, {ageMax = 10}).action, "brake", "4 s old: still brake")
  T.eq(checkA(S, 15, 8).action, "brake", "capped at FRESH_S: brake")
end)

-- Codex review C of 0.4.4 (P1l item 1): an aged lead track's first piece
-- spans from a last fix the own car has since passed: its first hit comes
-- from behind, yet the lead is ahead. Own 23 m/s, the lead 14 m/s in the own
-- lane, its fix 1.5 s old (the picture failing, P6's ageMax): its rear now
-- 6 m ahead of the own front, its last fix 21 m back (behind the own car).
-- The pieces are judged each on its own: brake (the base braked at once).
local function agedLead(gapNow, vL, age, vOwn)
  local S = TR.new(STYLE)
  local yNow = 3.6 + gapNow + 2.25
  for _, t in ipairs({-age - 0.1, -age}) do
    -- (the lead where it was at t; the own car then vOwn * -t back)
    TR.track(S, {car(9, 1.75, yNow + vL * t, 0, vL)}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3 + vOwn * t, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  S.clock = 0
  return S
end

T.test("guard: an aged lead track (1.5 s, the picture failing) whose last fix the own car has passed but whose "
  .. "body is ahead -> brake, not dropped as from behind (own 23 m/s, the lead 14 m/s; P1l item 1, review C)",
  function()
    local S = agedLead(6, 14, 1.5, 23)
    local tr = S.tracks[9]
    T.eq(tr.class, "lead", "class")
    T.ok(tr.y < 1.3, "its last fix behind the own body's centre: " .. tostring(tr.y))
    local r = checkA(S, 23, 8, {ageMax = 10})
    T.eq(r.action, "brake", "brake")
    -- (a faster car from behind classified a lead stays nothing: its last fix and its hit behind)
    local S2 = traffic({car(4, 1.75, -12, 0, 35)})
    S2.tracks[4].class = "lead"
    T.eq(check(S2, 20).action, "none", "from behind: none")
  end)

-- Codex review C of 0.4.4 (P1l item 2): a car standing 28 m ahead on the
-- shoulder, its body 0.5 m beside the own body's, stands 1 s (measured still)
-- and then starts to slide towards the own path at 0.49 m/s (below
-- STOPPED_V): its standing history keeps the measured velocity small, so the
-- fresh reading is checked too (over the moving horizon). Own 15 m/s at
-- 5 m/s^2: the base braked at once, fd56729 a round or two late (contact).
local function sliding(vx, n)
  local S = TR.new(STYLE)
  local r
  local x0 = 2.7 + 0.5 + 0.95
  for k = 10, -n + 1, -1 do -- standing at t = -1.0 .. 0 - n * 0.1, sliding after
    local t = -k * 0.1 - (n - 1) * 0.1
    local moving = k <= 0
    local x = moving and x0 + vx * (1 - k) * 0.1 or x0
    TR.track(S, {car(1, x, 3.6 + 28 + 2.25, moving and vx or 0, 0, {hx = 0, hy = 1})}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
    TR.classify(S)
    r = checkA(S, 15, 5)
  end
  return S, r
end

T.test("guard: a car standing 1 s 28 m ahead 0.5 m beside the own body that starts to slide towards the own path "
  .. "at 0.49 m/s -> brake on its first sliding reading (own 15 m/s at 5 m/s^2; P1l item 2, review C)", function()
  local S, r = sliding(0, 1)
  T.eq(r.action, "none", "standing: none")
  S, r = sliding(-0.49, 1)
  T.ok((S.tracks[1].speed or 0) < GD.STOPPED_V, "slow: " .. tostring(S.tracks[1].speed))
  T.eq(r.action, "brake", "its first sliding reading: brake")
end)

-- Codex review D of 0.4.4 (P1m): a car standing on the shoulder 49.9 m ahead,
-- its body 0.51 m beside the own body's, its place unchanged, with a noisy
-- 0.49 m/s reading along the road (below STOPPED_V). The reading's hypothesis
-- moves its box along the reading (along the road), its sideways uncertainty
-- the standing box's: it never grows onto the own path. 60db2cb braked fully
-- at once (a follower 12.8 m behind at 16 m/s hit it); own 16 m/s.
T.test("guard: a car standing on the shoulder 49.9 m ahead 0.51 m beside the own body with a 0.49 m/s reading along "
  .. "the road, its place unchanged -> no brake (own 16 m/s; P1m, review D critical)", function()
  local function at(vy, n, stopA)
    local c = car(1, 2.7 + 0.51 + 0.95, 3.6 + 49.9 + 2.25, 0, vy, {hx = 0, hy = 1})
    c.still = true
    local S, r = observe(c, n, 0.1, function(S) return checkA(S, 16, stopA) end)
    T.ok((S.tracks[1].speed or 0) < GD.STOPPED_V, "slow")
    return r
  end
  -- (the review's case: seen standing 1 s, then the reading; own 16 m/s at 3 m/s^2)
  local function after(vy, n, stopA, gap)
    local S, r = TR.new(STYLE), nil
    for k = -10, n - 1 do
      local t = k * 0.1
      TR.track(S, {car(1, 2.7 + 0.51 + 0.95, 3.6 + (gap or 49.9) + 2.25, 0, k >= 0 and vy or 0, {hx = 0, hy = 1})}, t)
      TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
      TR.classify(S)
      r = checkA(S, 16, stopA)
      if r.action ~= "none" then return r, k end
    end
    T.ok((S.tracks[1].speed or 0) < GD.STOPPED_V, "slow")
    return r
  end
  local bad = {}
  for _, a in ipairs({3, 5, 8}) do
    -- (the own car closing in: the gap the follower's case braked at, 0.30 s in, and nearer)
    for _, gap in ipairs({49.9, 45, 40, 35, 30, 25, 20}) do
      for _, vy in ipairs({0.49, -0.49}) do
        local r, k = after(vy, 8, a, gap)
        if r.action ~= "none" then
          bad[#bad + 1] = string.format("standing 1 s, then %.2f m/s along, %.1f m, %d m/s^2: %s (reading %d)", vy, gap,
            a, r.action, k)
        end
      end
    end
    for _, n in ipairs({2, 4, 11}) do
      for _, vy in ipairs({0.49, -0.49}) do
        local r = at(vy, n, a)
        if r.action ~= "none" then
          bad[#bad + 1] = string.format("%.2f m/s along, %d fixes, %d m/s^2: %s", vy, n, a, r.action)
        end
      end
    end
  end
  T.eq(#bad, 0, "needless brakes: " .. table.concat(bad, "; "))
end)

-- Codex review E of 0.4.4 (P1n): STILL_V is the guard's noise floor for the
-- direction of a slow track's reading. Below it the reading's hypothesis goes
-- to the reading's prediction (along the road, turning with the track); at or
-- above it along the reading's own velocity, its heading the prediction's.
-- A 12 m truck 34 m ahead on the far side, its front towards the own path,
-- creeping 0.29 m/s and turning onto the path at 0.3 rad/s (seen turning
-- 1 s): 4dec02d kept the box at the fix's heading (no brake, contact at
-- 2.0 s without one); own 15 m/s at 5 m/s^2.
local REVIEW_E = {}
do
  -- (a box's corners, and whether two boxes are apart: the true contact)
  local function corners(cx, cy, h, hl, hw)
    local c, s = math.cos(h), math.sin(h)
    return {{cx + c * hl - s * hw, cy + s * hl + c * hw}, {cx + c * hl + s * hw, cy + s * hl - c * hw},
      {cx - c * hl + s * hw, cy - s * hl - c * hw}, {cx - c * hl - s * hw, cy - s * hl + c * hw}}
  end
  local function apart(A, B)
    for _, Q in ipairs({A, B}) do
      for i = 1, 4 do
        local p, q = Q[i], Q[i % 4 + 1]
        local nx, ny = q[2] - p[2], p[1] - q[1]
        local amin, amax, bmin, bmax = math.huge, -math.huge, math.huge, -math.huge
        for _, v in ipairs(A) do
          local d = v[1] * nx + v[2] * ny
          amin, amax = math.min(amin, d), math.max(amax, d)
        end
        for _, v in ipairs(B) do
          local d = v[1] * nx + v[2] * ny
          bmin, bmax = math.min(bmin, d), math.max(bmax, d)
        end
        if amax < bmin or bmax < amin then return true end
      end
    end
    return false
  end
  -- (the truck turning at w, v along its heading, h0 at t = 0)
  function REVIEW_E.pose(xc, yc, h0, w, v, t)
    local h = h0 + w * t
    local r = v / w
    return xc + r * (math.sin(h) - math.sin(h0)), yc - r * (math.cos(h) - math.cos(h0)), h
  end
  -- the first time the truck's true body meets the own body driving on at vo (no brake)
  function REVIEW_E.contact(xc, yc, h0, w, v, vo)
    for i = 0, 60 do
      local t = i * 0.05
      local x, y, h = REVIEW_E.pose(xc, yc, h0, w, v, t)
      if not apart(corners(x, y, h, 6, 1.25), corners(1.75, 1.3 + vo * t, math.pi / 2, 2.3, 0.95)) then return t end
    end
  end
  function REVIEW_E.truck(xc, yc, h0, w, v, n, vo, stopA)
    local S, r = TR.new(STYLE), nil
    for k = n - 1, 0, -1 do
      local t = -k * 0.1
      local x, y, h = REVIEW_E.pose(xc, yc, h0, w, v, t)
      local hx, hy = math.cos(h), math.sin(h)
      TR.track(S, {car(1, x, y, v * hx, v * hy, {hx = hx, hy = hy, len = 12, wid = 2.5})}, t)
      TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
      TR.classify(S)
      r = checkA(S, vo, stopA)
    end
    return S, r
  end
end

T.test("guard: a 12 m truck 34 m ahead creeping 0.29 m/s (and 0.35 m/s) and turning onto the own path at 0.3 rad/s "
  .. "-> brake (own 15 m/s at 5 m/s^2; P1n, review E critical 1)", function()
  local xc, yc, h0, w = -4.5, 34, math.pi / 2 - 0.9, -0.3
  for _, v in ipairs({0.29, 0.35}) do
    T.eq(REVIEW_E.contact(xc, yc, h0, w, v, 0), nil, v .. ": clear of the standing own car")
    local tc = REVIEW_E.contact(xc, yc, h0, w, v, 15)
    T.ok(tc and tc < 2.5, v .. ": contact without a brake: " .. tostring(tc))
    local S, r = REVIEW_E.truck(xc, yc, h0, w, v, 11, 15, 5)
    local tr = S.tracks[1]
    T.eq(tr.class, "crossing", v .. ": class")
    T.ok((tr.speed or 0) < GD.STOPPED_V, v .. ": slow")
    T.eq(r.action, "brake", v .. ": brake")
  end
end)

-- Review E critical 2: D's shoulder car (P1m: standing 0.51 m beside the own
-- body, its place unchanged) with a 0.29 m/s noise reading towards the own
-- path (or away from it): 4dec02d moved the box along the raw reading onto
-- the path (a full brake at 0.30 s, the follower hit at 4.41 s); below
-- STILL_V the reading's hypothesis stays on the road's line. Own 16 m/s.
T.test("guard: a car standing on the shoulder 0.51 m beside the own body with a 0.29 m/s reading towards the own "
  .. "path, its place unchanged -> no brake (own 16 m/s; P1n, review E critical 2)", function()
  local x0 = 2.7 + 0.51 + 0.95
  local function after(vx, n, stopA, gap)
    local S, r = TR.new(STYLE), nil
    for k = -10, n - 1 do
      local t = k * 0.1
      TR.track(S, {car(1, x0, 3.6 + gap + 2.25, k >= 0 and vx or 0, 0, {hx = 0, hy = 1})}, t)
      TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
      TR.classify(S)
      r = checkA(S, 16, stopA)
      if r.action ~= "none" then return r, k end
    end
    T.ok((S.tracks[1].speed or 0) < GD.STILL_V, "below the noise floor")
    return r
  end
  local bad = {}
  for _, a in ipairs({3, 5, 8}) do
    for _, gap in ipairs({49.9, 45, 40, 35, 30, 25, 20}) do
      for _, vx in ipairs({-0.29, 0.29}) do
        local r, k = after(vx, 8, a, gap)
        if r.action ~= "none" then
          bad[#bad + 1] = string.format("standing 1 s, then %.2f m/s sideways, %.1f m, %d m/s^2: %s (reading %d)", vx,
            gap, a, r.action, k)
        end
      end
    end
    for _, n in ipairs({2, 4, 11}) do
      for _, vx in ipairs({-0.29, 0.29}) do
        local c = car(1, x0, 3.6 + 49.9 + 2.25, vx, 0, {hx = 0, hy = 1})
        c.still = true
        local _, r = observe(c, n, 0.1, function(S) return checkA(S, 16, a) end)
        if r.action ~= "none" then
          bad[#bad + 1] = string.format("%.2f m/s sideways, %d fixes, %d m/s^2: %s", vx, n, a, r.action)
        end
      end
    end
  end
  T.eq(#bad, 0, "needless brakes: " .. table.concat(bad, "; "))
end)

-- 0.4.6: an aged moving track (the picture failing) braked at most
-- style.leadDecelMax since its fix: its span starts where that braking
-- leaves it, not at the fix (a pass whose picture failed just past the
-- divider was held for good beside the lead's last fix, half on the
-- oncoming lane, by a lead that had long driven on).
T.test("guard agedStart: an aged track's span starts where braking at leadDecelMax leaves it", function()
  local a = STYLE.leadDecelMax
  T.eq(GD.agedStart(15, 3, nil), 0, "no limit: from the fix")
  T.eq(GD.agedStart(0, 3, a), 0, "standing: from the fix")
  -- (still braking at the age: 15 m/s, 0.5 s, 10 m/s^2 -> 6.25 m of its 7.5 m extrapolation)
  near(GD.agedStart(15, 0.5, 10), 6.25 / 15, 1e-9, "braking still")
  -- (stopped by then: 15 m/s at 10 m/s^2 stops in 11.25 m)
  near(GD.agedStart(15, 3, 10), 11.25 / 15, 1e-9, "stopped by then")
  T.ok(GD.agedStart(15, 3, a) < 3, "never past the extrapolation")
end)

-- Codex review B of 0.4.6: a 30 m/s lead that crashed and stopped at its
-- last fix, the fix 0.5 s old (the picture failing) and still ahead of the
-- own front: its span starts at the fix, not 13.75 m past it (agedStart only
-- once the fix's rear is at or behind the own front). Own 30 m/s at 8 m/s^2,
-- the fix's rear 62 m ahead: brake (the span from 13.75 m past it: none).
T.test("guard: an aged lead (30 m/s, its fix 0.5 s old) whose fix is still ahead of the own front spans from the "
  .. "fix: a lead that stopped there brakes (Codex review B of 0.4.6)", function()
  local S = TR.new(STYLE)
  local yFix = 3.6 + 62 + 2.25
  for _, t in ipairs({-0.6, -0.5}) do
    TR.track(S, {car(9, 1.75, yFix + 30 * (t + 0.5), 0, 30)}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  S.clock = 0
  T.eq(S.tracks[9].class, "lead", "class")
  near(GD.agedStart(30, 0.5, STYLE.leadDecelMax) * 30, 13.75, 1e-9, "agedStart's shift")
  T.eq(checkA(S, 30, 8, {ageMax = 10}).action, "brake", "brake")
end)

-- Codex re-check of 0.4.6, B1': a car crossing at 10 m/s that stopped
-- crosswise at its last fix (0.5 s old), its near face 0.7 m ahead of the own
-- front: its centre minus its half-length lies behind the own front, but its
-- near face is its half-width deep along the own heading, so the fix is still
-- ahead and its span starts there (agedStart moved it 3.75 m east, off the
-- path: none). Own 5 m/s at 8 m/s^2: brake.
T.test("guard: an aged crossing car (10 m/s, its fix 0.5 s old) standing crosswise just ahead of the own front "
  .. "spans from the fix: its near face is its half-width deep -> brake (Codex re-check B1' of 0.4.6)", function()
  local S = TR.new(STYLE)
  local yFix = 3.6 + 0.7 + 0.95
  for _, t in ipairs({-0.6, -0.5}) do
    TR.track(S, {car(9, 1.75 + 10 * (t + 0.5), yFix, 10, 0)}, t)
    TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  end
  TR.classify(S)
  S.clock = 0
  T.eq(S.tracks[9].class, "crossing", "class")
  T.ok(yFix - 1.3 - 4.5 / 2 < 2.3, "its centre minus its half-length is behind the own front")
  T.eq(checkA(S, 5, 8, {ageMax = 10}).action, "brake", "brake")
end)

-- 0.4.10 game test 4.12. 20:02:58 (Finding A): the gap return's slot target (slotV) behind a front car braking
-- from 22.5 to 11 m/s at 2.6 m/s^2, the own car at 43.1 m/s 69.5 m behind it. The car follows the target with a
-- 0.4 s lag, its onset 0.3 s late, braking at most 7 m/s^2 (the log's 6.8 m/s^2 average). Without the front car's
-- braking in the curve it closed to ~1.4 m (the log: 1.9 m at 14 m/s); with it the slot's minGap holds.
T.test("guard slotV: a front car braking into the slot -> the closed loop never within 3 m of it", function()
  local slot = {h = 0.3, a = 5, minGap = 4, t = 0.55}
  local function run(withAL)
    local v, vL, gap, aL, dt, least, hist = 43.1, 22.5, 69.5, 2.6, 0.05, math.huge, {}
    for _ = 1, 200 do
      local cv = GD.slotV(gap, v, vL, slot, withAL and vL > 11 and aL or nil)
      hist[#hist + 1] = math.max(-7, math.min(3, (cv - v) / 0.4))
      v = math.max(0, v + hist[math.max(1, #hist - 6)] * dt)
      vL = math.max(11, vL - aL * dt)
      gap = gap - (v - vL) * dt
      least = math.min(least, gap)
    end
    return least
  end
  local before, after = run(false), run(true)
  io.write(string.format("guard slotV braking front: least gap %.2f without its braking, %.2f with\n", before, after))
  T.ok(before < 2.5, "the old curve closes in: " .. before)
  T.ok(after >= 3, "the braking front car counted: " .. after)
  -- unchanged without braking (below LEAD_BRAKE_A too)
  T.eq(GD.slotV(40, 30, 20, slot), GD.slotV(40, 30, 20, slot, GD.LEAD_BRAKE_A / 2), "no braking: as before")
  T.ok(GD.slotV(40, 30, 20, slot, 2.6) < GD.slotV(40, 30, 20, slot), "braking: a lower target")
  -- a front car braking at least as hard as the slot's a: the own stop behind its stopping point
  T.ok(GD.slotV(40, 30, 20, slot, 6) >= 20, "at least its speed while the stops fit")
end)

-- (q167, Codex 0.4.37) A slow car (2 m/s) in the oncoming lane turning off to the left, away from the own lane: its
-- heading past LEAD_DEG makes it "crossing", slow enough for isLead (q158), and its rear corner pokes into the
-- corridor. Moving out and clear before the own front gets there it is no lead; moving in, or with the own front
-- about to reach it, it stays one.
T.test("guard: leadStop drops a slow crossing car turning away out of the corridor, keeps one moving in (q167)", function()
  local s3 = math.sqrt(3)
  local function turner(y, vx)
    -- centre at x = -0.8 (its centre outside the corridor), heading 60 degrees off the road's axis, 2 m/s
    return traffic({car(1, -0.8, y, vx, -1, {hx = -s3 / 2, hy = -0.5})})
  end
  local S = turner(40, -s3)
  T.eq(S.tracks[1].class, "crossing", "class")
  T.eq(S.tracks[1].onRoad, true, "on the road")
  local _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, nil, "turning away, 40 m ahead at 20 m/s: no lead")
  S = turner(40, s3)
  _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 1, "moving into the corridor: a lead")
  S = turner(8, -s3)
  _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE)
  T.eq(id, 1, "turning away but the own front arrives first: a lead")
  -- (Codex q167 review) held as the lead before (a car ahead turning off across the road): the hold keeps it no more
  S = turner(40, -s3)
  _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE, nil, {[1] = true})
  T.eq(id, nil, "held, turning away: no lead")
  S = turner(40, s3)
  _, id = GD.leadStop(S, PATH, {s = S0, v = 20, dims = DIMS}, STYLE, nil, {[1] = true})
  T.eq(id, 1, "held, moving in: a lead")
end)
