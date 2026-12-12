-- fearless/learn (the grip-learning observations), its car adapter
-- fearless_vlearn and the log replay (docs/v0.3.5-grip-plan.md 3.2-3.4, 5, 8 task 2).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local L = require("fearless/learn")
local R = require("replay_learn")

local abs, rad, max = math.abs, math.rad, math.max
local DT = 1 / 60
local SETTLE = 18 -- frames (0.3 s): the smoothness and a_x windows fill first

-- Synthetic frames ------------------------------------------------------------------

local function wheels(mats, loads)
  local list = {}
  for i = 1, 4 do list[i] = {mat = mats[i], load = loads and loads[i] or 4000} end
  return L.contact(list)
end
local ASPHALT = wheels({"ASPHALT", "ASPHALT", "ASPHALT", "ASPHALT"})
local DIRT = wheels({"DIRT", "DIRT", "DIRT", "DIRT"})

-- A frame: u m/s, lateral acceleration ay (r = ay / u), on asphalt, game AI.
local function frame(u, ay, extra)
  local o = {u = u, r = (ay or 0) / u, steer = 0.2, contact = ASPHALT, src = "game_ai", beta = 0, gear = 3}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- Feeds n frames of f(i) (or a constant frame); returns the observations.
local function feed(s, n, f, out)
  out = out or {}
  for i = 1, n do
    local o = type(f) == "function" and f(i) or f
    for _, x in ipairs(L.step(s, o, DT)) do out[#out + 1] = x end
  end
  return out
end
local function finish(s, out)
  for _, x in ipairs(L.finish(s)) do out[#out + 1] = x end
  return out
end
local function count(out, kind, dir)
  local n = 0
  for _, o in ipairs(out) do
    if o.kind == kind and (dir == nil or o.dir == dir) then n = n + 1 end
  end
  return n
end
local function first(out, kind)
  for _, o in ipairs(out) do if o.kind == kind then return o end end
  return nil
end
local function frames(s) return math.floor(s / DT + 0.5) end

-- A bend at 20 m/s and 5 m/s^2 held `secs` after the settle, then a straight.
local function bend(secs, extra)
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(secs), frame(20, 5, extra), out)
  feed(s, frames(1), frame(20, 0), out)
  return s, finish(s, out)
end

-- Steady periods --------------------------------------------------------------------

T.test("learn: a bend held 1.2 s is one lateral steady in its bin with its acceleration", function()
  local _, out = bend(1.2)
  T.eq(count(out, "steady"), 1, "one steady")
  local o = first(out, "steady")
  T.eq(o.dir, "lat")
  T.eq(o.bin, 2, "20 m/s: bin 15-30")
  T.near(o.a, 5, 0.05, "a")
  T.eq(o.surf, "ASPHALT")
  T.ok(o.dur >= 1, "dur " .. tostring(o.dur))
  T.eq(count(out, "loss"), 0)
end)

T.test("learn: a bend held 0.8 s is too short", function()
  local _, out = bend(0.8)
  T.eq(#out, 0)
end)

T.test("learn: braking 0.6 s is a brake steady", function()
  local s, out = L.new(), {}
  local u = 30
  feed(s, SETTLE + frames(0.6), function()
    u = u - 6 * DT
    return frame(u, 0)
  end, out)
  feed(s, frames(1), function() return frame(u, 0) end, out)
  finish(s, out)
  T.eq(count(out, "steady", "brake"), 1, "brake steady")
  T.near(first(out, "steady").a, 6, 0.1)
end)

T.test("learn: traction control cutting an acceleration is no grip loss", function()
  local s, out = L.new(), {}
  local u = 10
  feed(s, SETTLE + frames(1), function(i)
    u = u + 3 * DT
    return frame(u, 0, {tcs = (i > SETTLE and i < SETTLE + 30) and 0.5 or 1})
  end, out)
  finish(s, out)
  T.eq(count(out, "loss"), 0, "no loss")
  T.ok((s.skip.tcs or 0) > 0.4, "tcs seconds skipped")
end)

-- Grip loss -------------------------------------------------------------------------

local function slide(betaDeg, secs, contact)
  local s, out = L.new(), {}
  feed(s, SETTLE, frame(20, 5, {contact = contact}), out)
  feed(s, frames(secs), frame(20, 5, {contact = contact, beta = rad(betaDeg)}), out)
  feed(s, frames(1), frame(20, 5, {contact = contact}), out)
  return s, finish(s, out)
end

T.test("learn: a 7 deg slip angle for 0.25 s on asphalt is a loss (beta)", function()
  local _, out = slide(7, 0.25, ASPHALT)
  T.eq(count(out, "loss"), 1)
  local o = first(out, "loss")
  T.eq(o.why, "beta")
  T.eq(o.dir, "lat")
  T.near(o.a0, 5, 0.1, "a0")
end)

T.test("learn: on a loose surface 7 deg is no loss, 11 deg is", function()
  local _, out = slide(7, 0.25, DIRT)
  T.eq(count(out, "loss"), 0, "7 deg on dirt")
  _, out = slide(11, 0.25, DIRT)
  T.eq(count(out, "loss"), 1, "11 deg on dirt")
end)

T.test("learn: a slip angle held only 0.15 s is no loss", function()
  local _, out = slide(8, 0.15, ASPHALT)
  T.eq(count(out, "loss"), 0)
end)

T.test("learn: a slide right after a steady period drops the period", function()
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.2), frame(20, 5), out)
  feed(s, frames(0.3), frame(20, 5, {beta = rad(8)}), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0, "no steady at a slide")
  T.eq(count(out, "loss"), 1)
end)

T.test("learn: countersteer is a loss", function()
  local s, out = L.new(), {}
  feed(s, SETTLE, frame(20, 5), out)
  feed(s, frames(0.3), frame(20, 5, {slide = 0.5}), out)
  finish(s, out)
  T.eq(count(out, "loss"), 1)
  T.eq(first(out, "loss").why, "countersteer")
end)

T.test("learn: ABS acting while braking is a brake loss; one loss until grip is back", function()
  local s, out = L.new(), {}
  local u = 30
  feed(s, SETTLE + frames(0.6), function()
    u = u - 8 * DT
    return frame(u, 0, {abs = true})
  end, out)
  finish(s, out)
  T.eq(count(out, "loss"), 1, "one loss for the held sign")
  local o = first(out, "loss")
  T.eq(o.why, "abs")
  T.eq(o.dir, "brake")
  T.eq(count(out, "steady"), 0)
  T.eq(o.aPlan, nil, "no plan limit: no aPlan")
end)

T.test("learn: an ABS loss carries the plan's braking limit (aPlan, 0.4.3 M); a light one is skipped by grip", function()
  local G = require("fearless/grip")
  local s, out = L.new(), {}
  local u = 30
  feed(s, SETTLE + frames(0.6), function()
    u = u - 2.9 * DT -- 0.3 g with the plan's 0.6 g
    return frame(u, 0, {abs = true, limit = {lat = 5.886, brake = 5.886, accel = 3}})
  end, out)
  finish(s, out)
  local o = first(out, "loss")
  T.ok(o and o.why == "abs", "an ABS loss")
  T.near(o.aPlan, 5.886, 0.01, "the plan's braking")
  T.ok(o.a0 < 0.8 * o.aPlan, "a light braking: " .. tostring(o.a0))
  local p = {surfaces = {}}
  local changes, note = G.apply(p, o, {mu = 1})
  T.eq(#changes, 0, "nothing learned")
  T.eq(note, "abs_low", "skipped")
end)

T.test("learn: a light ABS loss (abs_low) keeps its period armed; a harder braking in it is told once (0.4.3 5b)", function()
  local G = require("fearless/grip")
  -- Codex's repro: an ABS period starting at 2 m/s^2 with the plan's 6, then 5.5 m/s^2 for over 2 s
  local s, out = L.new(), {}
  local u = 30
  local lim = {lat = 6, brake = 6, accel = 3}
  feed(s, SETTLE + frames(0.6), function()
    u = u - 2 * DT
    return frame(u, 0, {abs = true, limit = lim})
  end, out)
  feed(s, frames(2.2), function()
    u = u - 5.5 * DT
    return frame(u, 0, {abs = true, limit = lim})
  end, out)
  finish(s, out)
  local losses = {}
  for _, o in ipairs(out) do if o.kind == "loss" then losses[#losses + 1] = o end end
  T.eq(#losses, 2, "the light loss and the harder one, once")
  local p = {surfaces = {}}
  local ch1, n1 = G.apply(p, losses[1], {mu = 1})
  T.eq(n1, "abs_low", "the first: skipped")
  T.eq(#ch1, 0, "nothing learned from it")
  local o2 = losses[2]
  T.eq(o2.why, "abs")
  T.ok(o2.a0 >= 0.8 * o2.aPlan, "the second at the harder braking: " .. tostring(o2.a0))
  local ch2, n2 = G.apply(p, o2, {mu = 1})
  T.eq(n2, nil, "the second counts")
  T.ok(#ch2 > 0, "the braking bin learns")
  T.eq(s.loss.armed, false, "disarmed until the grip is back")
  -- a period whose first loss already counted is told once, as before
  local s2, out2 = L.new(), {}
  u = 30
  feed(s2, SETTLE + frames(2.5), function()
    u = u - 5.5 * DT
    return frame(u, 0, {abs = true, limit = lim})
  end, out2)
  finish(s2, out2)
  T.eq(count(out2, "loss"), 1, "a hard ABS period: one loss")
end)

-- Eligibility -------------------------------------------------------------------------

T.test("learn: mixed contact (one side on grass) learns nothing but still sees a loss", function()
  local mixed = wheels({"ASPHALT", "GRASS", "ASPHALT", "GRASS"})
  T.ok(mixed.mixed and mixed.share < 0.8, "share " .. mixed.share)
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.5), frame(20, 5, {contact = mixed}), out)
  T.ok((s.skip.mixed or 0) > 1, "mixed seconds")
  feed(s, frames(0.3), frame(20, 5, {contact = mixed, beta = rad(8)}), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0)
  T.eq(count(out, "loss"), 1)
end)

local function rejected(extra, reason, label)
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.5), frame(20, 5, extra), out)
  feed(s, frames(1), frame(20, 0), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0, label .. ": no steady")
  T.ok((s.skip[reason] or 0) > 1, label .. ": " .. reason .. " seconds " .. tostring(s.skip[reason]))
end

T.test("learn: an unknown surface, a 6 deg slope or a wheel in the air learn nothing", function()
  rejected({contact = wheels({})}, "unknown_surf", "no material")
  rejected({contact = wheels({"RUBBER", "RUBBER", "RUBBER", "RUBBER"})}, "unknown_surf", "unlisted material")
  rejected({pitch = rad(6)}, "slope", "climb")
  rejected({roll = rad(6)}, "slope", "bank")
  rejected({contact = wheels({"ASPHALT", "ASPHALT", "ASPHALT", "ASPHALT"}, {4000, 4000, 4000, 0})}, "airborne",
    "a wheel off the ground")
end)

T.test("learn: a damage jump mid-bend drops the period and rejects the next seconds", function()
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.2), frame(20, 5, {damage = 0}), out)
  feed(s, frames(1.2), frame(20, 5, {damage = 500}), out)
  feed(s, frames(1), frame(20, 0, {damage = 500}), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0)
  T.ok((s.skip.crash or 0) > 1, "crash seconds")
end)

T.test("learn: a gear change mid-bend ends the period (shift)", function()
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(0.7), frame(20, 5, {gear = 3}), out)
  feed(s, frames(0.7), frame(20, 5, {gear = 4}), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0, "two pieces under 1 s")
  T.ok((s.skip.shift or 0) > 0.25, "shift seconds")
  s, out = L.new(), {}
  feed(s, SETTLE + frames(0.7), frame(20, 5), out)
  feed(s, frames(0.7), frame(20, 5, {shifting = true}), out)
  T.ok((s.skip.shift or 0) > 0.6, "isShifting")
end)

T.test("learn: braking hard in a bend is combined motion", function()
  local s, out = L.new(), {}
  local u = 25
  feed(s, SETTLE + frames(1.5), function()
    u = u - 4 * DT
    return frame(u, 5)
  end, out)
  finish(s, out)
  T.eq(count(out, "steady"), 0)
  T.ok((s.skip.combined or 0) > 1, "combined seconds")
end)

T.test("learn: the own AI under its limit is a steady without atLimit (no_demand)", function()
  local _, out = bend(1.2, {src = "own", demand = {lat = 3}, limit = {lat = 6}})
  local o = first(out, "steady")
  T.ok(o, "steady")
  T.eq(o.atLimit, false)
  T.eq(o.src, "own")
  local s = L.new()
  feed(s, SETTLE + frames(1.2), frame(20, 5, {src = "own", demand = {lat = 3}, limit = {lat = 6}}))
  T.ok((s.skip.no_demand or 0) > 1, "no_demand seconds")
  _, out = bend(1.2, {src = "own", demand = {lat = 5.5}, limit = {lat = 6}})
  T.eq(first(out, "steady").atLimit, true, "demand >= 0.9 A")
end)

-- A bend whose demand builds at the entry: under the limit through the settle
-- frames and `under` s more, then `at` s at it.
local function buildingBend(under, at)
  local s, out = L.new(), {}
  local function own(d) return {src = "own", demand = {lat = d}, limit = {lat = 6}} end
  feed(s, SETTLE + frames(under), frame(20, 5, own(3)), out)
  feed(s, frames(at), frame(20, 5, own(5.5)), out)
  feed(s, frames(1), frame(20, 0), out)
  return first(finish(s, out), "steady")
end

T.test("learn: atLimit by the share of the period's duration (entry under the limit)", function()
  local o = buildingBend(0.2, 1.2)
  T.ok(o, "steady")
  T.eq(o.atLimit, true, "~0.25 s entry under, 1.2 s at the limit: ~83 % >= AT_LIMIT_SHARE")
  o = buildingBend(0.3, 1.0)
  T.ok(o, "steady")
  T.eq(o.atLimit, false, "1.0 s of ~1.35 s (74 %) is under the share")
  o = buildingBend(0.1, 0.9)
  T.ok(o, "steady")
  T.eq(o.atLimit, false, "~86 % at the limit but only 0.9 s: under the lateral minimum 1 s")
end)

T.test("learn: the game AI's steady is game_ai and never at the limit", function()
  local s, out = bend(1.2)
  local o = first(out, "steady")
  T.eq(o.src, "game_ai")
  T.eq(o.atLimit, false)
  T.eq(s.skip.no_demand, nil, "no no_demand for the game AI")
end)

T.test("learn: +-0.3 m/s^2 of noise neither breaks the period nor shows a loss", function()
  local seed = 7
  local function rnd()
    seed = (seed * 16807) % 2147483647
    return seed / 2147483647 * 2 - 1
  end
  local s, out = L.new(), {}
  local u = 20
  feed(s, SETTLE + frames(2), function()
    u = u + 0.3 * rnd() * DT
    return frame(u, 5 + 0.3 * rnd(), {steer = 0.2 + 0.01 * rnd()})
  end, out)
  feed(s, frames(1), frame(20, 0), out)
  finish(s, out)
  T.eq(count(out, "steady"), 1, "one period")
  T.ok(first(out, "steady").dur > 1.9, "the whole bend")
  T.eq(count(out, "loss"), 0)
end)

-- A brief speed dip (held `dipS`) twice breaks the a_x window (combined) for dipS.
local function dipped(dipS)
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(0.55), frame(20, 5), out)
  feed(s, frames(dipS), frame(19.6, 5), out)
  feed(s, frames(0.75), frame(20, 5), out)
  feed(s, frames(1), frame(20, 0), out)
  return s, finish(s, out)
end

T.test("learn: a steady period rides over a lone 0.08 s break (unsteady/combined), not 0.15 s", function()
  local s, out = dipped(0.08)
  T.ok((s.skip.combined or 0) > 0.1, "the dips were combined")
  T.eq(count(out, "steady"), 1, "one period over two 0.08 s breaks")
  -- the bend's eligible time: from the filled windows (~0.05 s before the
  -- settle ends) to the bend's end, less the two breaks
  local dur = first(out, "steady").dur
  T.ok(dur > 1.25 and dur < 0.06 + 0.55 + 0.08 + 0.75 - 2 * 0.08 + 0.02, "the breaks are not counted: " .. dur)
  s, out = dipped(0.15)
  T.eq(count(out, "steady"), 0, "0.15 s breaks end the period (pieces under 1 s)")
end)

T.test("learn: a slide is never ridden over", function()
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(0.6), frame(20, 5), out)
  feed(s, 3, frame(20, 5, {beta = rad(5)}), out) -- 0.05 s over the steady 4 deg: "slide"
  feed(s, frames(0.6), frame(20, 5), out)
  finish(s, out)
  T.eq(count(out, "steady"), 0)
  T.ok((s.skip.slide or 0) > 0, "slide")
end)

-- Contact ----------------------------------------------------------------------------

T.test("learn: L.contact weighs the load, finds the lowest class and a wheel in the air", function()
  local c = wheels({"ASPHALT", "ASPHALT", "ASPHALT", "GRASS"}, {5000, 5000, 5000, 1000})
  T.eq(c.surf, "ASPHALT")
  T.near(c.share, 15 / 16, 1e-9)
  T.eq(c.mixed, false)
  T.eq(c.known, true)
  T.eq(c.allLoaded, true)
  T.eq(c.minSurf, "GRASS", "the lowest class in contact")
  T.eq(c.minClass, "loose")
  T.eq(c.loads.GRASS, 1000)
  c = wheels({"ASPHALT", "ASPHALT", "ASPHALT", "GRASS"}, {5000, 5000, 5000, 100})
  T.eq(c.allLoaded, false, "100 N of 3 775 mean: in the air")
  T.eq(c.minSurf, "ASPHALT", "under 5 % of the load is not in contact")
  c = wheels({nil, nil, "DIRT", "DIRT"}, {3000, 3000, 2000, 2000})
  T.eq(c.surf, nil, "unknown carries the most")
  T.eq(c.known, false)
  T.eq(L.surfaceClass("SAND"), "loose")
  T.eq(L.surfaceClass("COBBLESTONE"), "asphalt")
  T.eq(L.surfaceClass("NOPE"), nil)
  T.eq(L.bin(14.9), 1)
  T.eq(L.bin(80), 5)
end)

-- The adapter on stubs ---------------------------------------------------------------

local function vec(x, y, z) return {x = x, y = y, z = z} end

-- A vehicle VM with fearless_vlearn and its game globals; c records sends.
local function adapterEnv(mat)
  local car = {u = 20, r = 0, dmg = 0}
  local wl = {}
  for i = 0, 3 do
    wl[i] = {contactMaterialID1 = 4, contactMaterialID2 = 10, downForceRaw = 3500, node1 = i}
  end
  local obj = {}
  function obj:getVelocity() return vec(0, car.u, 0) end
  function obj:getDirectionVector() return vec(0, 1, 0) end
  function obj:getDirectionVectorUp() return vec(0, 0, 1) end
  function obj:getYawAngularVelocity() return car.r end
  function obj:getNodePosition(id) return vec(0, id < 2 and 1.4 or -1.4, 0) end
  local env = E.newEnv({obj = obj, wheels = {wheels = wl}, electrics = {values = {gearIndex = 3}},
    beamstate = {damage = 0},
    particles = {getMaterialsParticlesTable = function() return {[4] = {name = "RUBBER"}, [10] = {name = mat or "ASPHALT"}} end}})
  local M = E.loadExtension(env, E.VEHICLE_DIR, "fearless_vlearn")
  local sent = {}
  local c = {simDt = DT, send = function(kind, runId, f)
    f.kind, f.run_id = kind, runId
    sent[#sent + 1] = f
  end, sendError = function(where, err) sent[#sent + 1] = {kind = "error", where = where, msg = tostring(err)} end}
  return M, c, sent, car, env
end

local function kindsOf(sent, kind)
  local list = {}
  for _, m in ipairs(sent) do if m.kind == kind then list[#list + 1] = m end end
  return list
end

T.test("vlearn: tyre-on-tyre id 4 is skipped, the plan gets surf/share/lrn, observations are sent", function()
  local M, c, sent, car, env = adapterEnv()
  car.r = 5 / 20
  for _ = 1, SETTLE + frames(1.2) do M.step("r1", c, {src = "game_ai"}) end
  local plan = M.addPlan({v = 1})
  T.eq(plan.surf, "ASPHALT", "id 4 -> the other id")
  T.eq(plan.share, 1)
  T.eq(plan.lrn, "ok")
  T.eq(plan.v, 1, "the plan's own fields stay")
  car.r = 0
  for _ = 1, frames(1) do M.step("r1", c, {src = "game_ai"}) end
  M.finish("r1", c)
  local obs = kindsOf(sent, "learn_obs")
  T.eq(#obs, 1, "one observation")
  T.eq(obs[1].what, "steady")
  T.eq(obs[1].dir, "lat")
  T.eq(obs[1].src, "game_ai")
  T.eq(#kindsOf(sent, "error"), 0)
  T.eq(M.plan(), nil, "no run, no plan")
  T.eq(#E.leaks(env), 0, "no new globals: " .. table.concat(E.leaks(env), ","))
end)

T.test("vlearn: learn_skip every 60 s of sim time and at the end of the run", function()
  local M, c, sent = adapterEnv()
  for _ = 1, frames(130) do M.step("r1", c, {src = "game_ai"}) end
  T.eq(#kindsOf(sent, "learn_skip"), 2, "at 60 and 120 s")
  local skip = kindsOf(sent, "learn_skip")[1]
  T.ok(skip.secs.cruise and skip.secs.cruise > 59, "cruise seconds " .. tostring(skip.secs.cruise))
  T.eq(skip.src, "game_ai")
  M.finish("r1", c)
  T.eq(#kindsOf(sent, "learn_skip"), 3, "and the rest at the end")
  -- paused frames and dt 0 change nothing
  M.step("r2", c, {src = "own", dt = 0})
  c.simDt = 0
  M.step("r2", c, {src = "own"})
  T.eq(M.debugState().s.t, 0)
end)

T.test("vlearn: a missing game API is no error; an error is told once and the run goes on quietly", function()
  local M, c, sent, _, env = adapterEnv()
  rawset(env, "wheels", nil)
  rawset(env, "particles", nil)
  rawset(env, "beamstate", nil)
  for _ = 1, 10 do M.step("r1", c, {src = "own", demand = "bad"}) end
  T.eq(#kindsOf(sent, "error"), 0, "failed reads and bad info: no error")
  T.eq(M.plan().surf, nil, "no contact: no surface")
  T.eq(M.plan().lrn, "unknown_surf")
  local boom = setmetatable({}, {__index = function() error("boom") end})
  for _ = 1, 10 do M.step("r1", c, {src = "own", demand = boom, limit = {}}) end
  T.eq(#kindsOf(sent, "error"), 1, "told once")
  T.eq(kindsOf(sent, "error")[1].where, "learn")
  M.finish("r1", c)
  T.eq(#kindsOf(sent, "learn_skip"), 0, "a failed run sends nothing more")
end)

-- The adapter on the fake car ------------------------------------------------------

local function track(segs)
  local pts = {{x = 0, y = 0, z = 0, hw = 3.5}}
  local x, y, th, total = 0, 0, math.pi / 2, 0
  for _, seg in ipairs(segs) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / 5))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      pts[#pts + 1] = {x = x, y = y, z = 0, hw = 3.5}
    end
    total = total + len
  end
  return pts, total
end

local function lit(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do out[#out + 1] = "[" .. lit(k) .. "]=" .. lit(x) end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then return string.format("%q", v)
  elseif t == "number" then return string.format("%.17g", v) end
  return tostring(v)
end

-- An own-AI run to the goal with a fresh profile (task 3a: the profile changes
-- during the run); withLearn false unloads fearless_vlearn first. car: the
-- fake car's options. Returns the trace (car state and written inputs per
-- frame), the messages and the plans seen. noProfile: start without one.
local PROFILE = E.newEnv().require("fearless/profile")
local function ownRun(withLearn, segs, maxS, car, noProfile)
  local game = W.gameLikeGE({car = car or {}})
  local msgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then msgs[#msgs + 1] = m end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  if not withLearn then rawset(game.venv, "fearless_vlearn", nil) end
  local pts, total = track(segs)
  game.vehQueue[#game.vehQueue + 1] = string.format(
    "fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s%s})",
    "r1", "own", lit({seq = 1, pts = pts, goalDist = total}),
    noProfile and "" or ", profile = " .. PROFILE.literal(PROFILE.defaults("test|own|0")))
  local trace, plans = {}, {}
  local function done()
    for _, m in ipairs(msgs) do if m.kind == "parked" or m.kind == "stopped" then return true end end
    return false
  end
  while not done() and game.t < maxS do
    game.vehQueue[#game.vehQueue + 1] = string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame)
    S.step(game)
    local car, vals = game.car, game.venv.electrics.values
    trace[#trace + 1] = string.format("%.17g %.17g %.17g %.17g %s %s %s", car.x, car.y, car.th, FC.speed(car),
      tostring(vals.throttle), tostring(vals.brake), tostring(vals.steering_input))
    local plan = rawget(game.venv, "fearless_vown").plan()
    if plan and plan.mode == "drive" then plans[#plans + 1] = plan end
  end
  return trace, msgs, plans, done()
end

local ROUTE = {{len = 150}, {r = 70, deg = 90, right = true}, {len = 250}, {r = 60, deg = 100},
  {len = 300}, {r = 90, deg = 80, right = true}, {len = 600}}

local with -- the run with the adapter, shared by the two tests below
local function withRun()
  if not with then
    local trace, msgs, plans, done = ownRun(true, ROUTE, 200)
    with = {trace = trace, msgs = msgs, plans = plans, done = done}
  end
  return with
end

T.test("vlearn on the fake car: the own AI's samples carry surf/lrn, learn_skip every 60 s and at the end",
  function()
    local w = withRun()
    local withDone, withPlans, withMsgs, withTrace = w.done, w.plans, w.msgs, w.trace
    T.ok(withDone, "the run ended")
    T.ok(#withPlans > 100, "drive plans")
    local surf, lrn = 0, {}
    for _, p in ipairs(withPlans) do
      if p.surf == "ASPHALT" and p.share == 1 then surf = surf + 1 end
      if p.lrn then lrn[p.lrn] = true end
    end
    T.eq(surf, #withPlans, "every drive sample on ASPHALT, share 1")
    T.ok(lrn.ok or lrn.no_demand, "eligible samples")
    local skips, obs, errors = 0, 0, {}
    for _, m in ipairs(withMsgs) do
      if m.kind == "learn_skip" then
        skips = skips + 1
        T.eq(m.src, "own")
        T.eq(type(m.secs), "table")
      elseif m.kind == "learn_obs" then
        obs = obs + 1
        T.ok(m.what == "steady" or m.what == "loss", "what " .. tostring(m.what))
      elseif m.kind == "error" or m.kind == "vehicle_error" then
        errors[#errors + 1] = tostring(m.where) .. ": " .. tostring(m.msg)
      end
    end
    T.eq(#errors, 0, table.concat(errors, "; "))
    local secs = #withTrace * W.FRAME_DT
    T.ok(secs > 60, "a run over 60 s (" .. string.format("%.0f", secs) .. ")")
    -- every 60 s, and at the end when anything was skipped since the last one
    -- (0.4.3 M: the faster plan ends the route a little after 60 s)
    T.ok(skips >= math.max(1, math.floor(secs / 60)) and skips <= math.floor(secs / 60) + 1,
      skips .. " learn_skip: every 60 s and at the end (" .. string.format("%.1f", secs) .. " s)")
    T.ok(obs > 0, "observations sent")
  end)

-- Task 3b: the learned grip drives the speed (with a profile); without a
-- profile the adapter observes only, and the run is today's.
T.test("vlearn on the fake car: no profile -> no control effect (the same run without the adapter is identical)",
  function()
  local withTrace = ownRun(true, ROUTE, 200, nil, true)
  local trace, _, plans = ownRun(false, ROUTE, 200)
  local learned = withRun().trace
  T.ok(#learned ~= #withTrace or learned[#learned] ~= withTrace[#withTrace], "the learning profile changes the run")
  T.eq(#trace, #withTrace, "the same number of frames")
  local diff
  for i = 1, #trace do
    if trace[i] ~= withTrace[i] then diff = i break end
  end
  T.eq(diff, nil, "first differing frame " .. tostring(diff) .. ": " .. tostring(diff and trace[diff]) .. " vs "
    .. tostring(diff and withTrace[diff]))
  T.eq(plans[1] and plans[1].lrn, nil, "no learn fields without the adapter")
end)

-- The replay ---------------------------------------------------------------------------

local FIX = "tests/lua/fixtures/learn_replay_"

-- Every steady stays under its segment's raw extreme (|u r| or |a_x|).
local function underRaw(sum)
  for _, o in ipairs(sum.obs) do
    if o.kind == "steady" then
      local m = sum.maxBySeg[o.seg]
      local cap = o.dir == "lat" and m.ay or m.ax
      if o.a > cap + 1e-6 then return false, string.format("line %d %s a %.2f over %.2f", o.line, o.dir, o.a, cap) end
    end
  end
  return true
end

T.test("replay: the own AI's fixture (22.11 18:32, 0.3.1) gives brake and accel steadies under the raw extremes",
  function()
    local sum = R.replayFile(FIX .. "own.jsonl")
    T.ok(sum.samples.own and sum.samples.own > 1500, "own samples")
    T.eq(sum.samples.game_ai, nil)
    local n = {}
    for _, o in ipairs(sum.obs) do
      n[o.kind .. " " .. o.dir] = (n[o.kind .. " " .. o.dir] or 0) + 1
      T.eq(o.src, "own")
    end
    T.ok((n["steady brake"] or 0) >= 5, "brake steadies")
    T.ok((n["steady accel"] or 0) >= 5, "accel steadies")
    T.ok(underRaw(sum))
    T.ok((sum.skip.no_demand or 0) > 10, "the old own AI rarely asks for its limit")
    T.ok(R.format(sum):find("assumed", 1, true), "the summary tells the assumed surface")
  end)

T.test("replay: the game AI's fixture has a lateral steady, src game_ai, nothing on an unknown surface", function()
  local sum = R.replayFile(FIX .. "game.jsonl")
  T.ok(sum.samples.game_ai and sum.samples.game_ai > 300, "game AI samples")
  local lat = 0
  for _, o in ipairs(sum.obs) do
    T.eq(o.src, "game_ai")
    if o.kind == "steady" and o.dir == "lat" then lat = lat + 1 end
  end
  T.ok(lat >= 1, "a lateral steady")
  T.ok(underRaw(sum))
  local unk = R.replayFile(FIX .. "game.jsonl", {surface = "unknown"})
  T.eq(count(unk.obs, "steady"), 0, "unknown surface: no steady")
  T.ok((unk.skip.unknown_surf or 0) > 3, "unknown_surf seconds")
end)

T.test("replay: no steady at the crashes (22.11 12:54 and 13:08 game AI)", function()
  local sum = R.replayFile(FIX .. "crash.jsonl")
  T.ok((sum.skip.crash or 0) > 1, "crash seconds")
  -- the damage jumps are at the fixture's lines of src 125411:2498, 130845:1087 and 2706
  local f = assert(io.open(FIX .. "crash.jsonl"))
  local hits, i = {}, 0
  for line in f:lines() do
    i = i + 1
    if line:find('"src_line":"125411:2498"', 1, true) or line:find('"src_line":"130845:1087"', 1, true)
      or line:find('"src_line":"130845:2706"', 1, true) then hits[#hits + 1] = i end
  end
  f:close()
  T.eq(#hits, 3, "the three hits are in the fixture")
  for _, o in ipairs(sum.obs) do
    if o.kind == "steady" then
      for _, h in ipairs(hits) do
        T.ok(o.line < h - 30 or o.line > h + 120, "no steady around the hit at line " .. h .. ": line " .. o.line)
      end
    end
  end
  T.ok(underRaw(sum))
end)

-- Grip learning into the run's profile (task 3a) ------------------------------------------

local function finalProfile(msgs)
  local last
  for _, m in ipairs(msgs) do if m.kind == "profile" then last = m end end
  return last and last.profile, last
end

T.test("grip on the fake car: the bendy route learns ASPHALT lat bins, learn events, plan.kl/c", function()
  local w = withRun()
  local p, last = finalProfile(w.msgs)
  T.ok(p and last.final, "the final profile message")
  local lat = p.surfaces.ASPHALT and p.surfaces.ASPHALT.lat
  T.ok(lat and #lat == 5, "ASPHALT lat bins")
  local withData = 0
  for _, b in ipairs(lat or {}) do
    if b[4] + b[5] + b[6] > 0 then withData = withData + 1 end
    T.ok(b[1] <= b[2] and b[2] <= 1.3, "ok <= est <= 1.3")
  end
  T.ok(withData >= 1, "lateral bins with data: " .. withData)
  local parts = {}
  for _, dir in ipairs({"lat", "brake", "accel"}) do
    for i, b in ipairs(p.surfaces.ASPHALT[dir] or {}) do
      if b[4] + b[5] + b[6] > 0 then
        parts[#parts + 1] = string.format("%s%d ok %.3f est %.3f c %.2f n %d/%d", dir, i, b[1], b[2], b[3], b[4], b[6])
      end
    end
  end
  io.write("grip on the fake car (ASPHALT): " .. table.concat(parts, "; ") .. "\n")
  local learn, rising = 0, 0
  for _, m in ipairs(w.msgs) do
    if m.kind == "learn" then
      learn = learn + 1
      T.eq(m.src, "own")
      T.ok(m.q == "ok" or m.q == "est" or m.q == "c", "q " .. tostring(m.q))
      if m.new > m.old then rising = rising + 1 end
    end
  end
  T.ok(learn > 0 and rising > 0, "learn events: " .. learn)
  T.ok(p.stats.events.own > 0, "own learning events " .. p.stats.events.own)
  T.eq(p.stats.events.game_ai, 0)
  T.eq(p.stats.bins, nil, "the bins hold their own counts (no stats.bins)")
  local kl, c = 0, 0
  for _, pl in ipairs(w.plans) do
    if type(pl.kl) == "number" then kl = kl + 1 end
    if type(pl.c) == "number" and pl.c >= 0 and pl.c <= 1 then c = c + 1 end
  end
  T.eq(kl, #w.plans, "plan.kl in every drive sample")
  T.eq(c, #w.plans, "plan.c in every drive sample")
  local last = w.plans[#w.plans]
  T.ok(last.kl >= 0.4 and last.kl <= 1.3, "kl " .. last.kl)
end)

-- The limit search (docs/v0.3.5-grip-plan.md 3.4, 8 task 4) -------------------------------

-- The own AI at its lateral limit; probeOk for the first `ok` s of the bend's `secs`.
local function searchBend(secs, okSecs)
  local s, out = L.new(), {}
  local n, nOk = SETTLE + frames(secs), SETTLE + frames(okSecs)
  feed(s, n, function(i)
    return frame(20, 5, {src = "own", demand = {lat = 5.5}, limit = {lat = 6}, probeOk = i <= nOk})
  end, out)
  feed(s, frames(1), frame(20, 0, {src = "own"}), out)
  return first(finish(s, out), "steady")
end

T.test("learn: a steady is probe-eligible when probeOk held >= 80 % of the period (as atLimit)", function()
  local o = searchBend(1.5, 1.5)
  T.ok(o, "steady")
  T.eq(o.probe, true, "probeOk all through")
  T.eq(o.atLimit, true)
  T.ok(o.a_med and math.abs(o.a_med - 5) < 0.05, "a_med carried: " .. tostring(o.a_med))
  o = searchBend(1.5, 1.35)
  T.eq(o.probe, true, "probeOk ~86 % of the period")
  o = searchBend(1.5, 1.0)
  T.eq(o.probe, false, "probeOk ~70 % of the period")
  T.eq(o.atLimit, true, "still at the limit")
  -- the game AI's period never is
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.5), frame(20, 5, {probeOk = true}), out)
  feed(s, frames(1), frame(20, 0), out)
  T.eq(first(finish(s, out), "steady").probe, false, "the game AI never searches")
end)

-- A search frame at 20 m/s in a bend at the limit: beta (deg) and the line error (m).
local function abortFrame(beta, lat, extra)
  local o = frame(20, 5, {src = "own", demand = {lat = 5.5}, limit = {lat = 6}, latLimited = true,
    probing = true, beta = rad(beta or 0), latErr = lat or 0})
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- Settles, then feeds n frames of f(i); returns the probe_aborts.
local function aborts(n, f, extra)
  local s, out = L.new(), {}
  feed(s, SETTLE, abortFrame(0, 0, extra), out)
  feed(s, n, function(i) return f(i) end, out)
  local list = {}
  for _, o in ipairs(out) do if o.kind == "probe_abort" then list[#list + 1] = o end end
  return list, out
end

T.test("learn: a rear slip growing over 3 deg while searching is one probe_abort (beta), before a loss", function()
  -- 3 -> 4.5 deg over 0.5 s (3 deg/s)
  local list, out = aborts(frames(0.5), function(i) return abortFrame(3 + 3 * i * DT) end)
  T.eq(#list, 1, "one abort")
  local o = list[1]
  T.eq(o.why, "beta")
  T.eq(o.dir, "lat")
  T.eq(o.surf, "ASPHALT")
  T.eq(o.bin, 2)
  T.eq(o.src, "own")
  T.ok(o.beta > 3 and o.beta < 3.6, "told within ~0.1-0.2 s of passing 3 deg: " .. o.beta)
  T.eq(count(out, "loss"), 0, "under the loss thresholds")
end)

T.test("learn: no abort for a falling or holding slip, a lone spike, or when the bin does not search", function()
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(3.5 - 0.5 * i * DT) end), 0, "3.5 deg falling")
  T.eq(#aborts(frames(0.5), function() return abortFrame(3.5) end), 0, "3.5 deg holding")
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(i == 10 and 3.8 or 2) end), 0, "one noisy frame")
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(i == 10 and 3.8 or (i == 11 and 3.9 or 2)) end), 0,
    "two noisy frames")
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(i < 10 and 2.9 or 3.2) end), 0,
    "a jump over 3 deg that then holds")
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(2 + 2 * i * DT) end), 0, "growing under 3 deg")
  T.eq(#aborts(frames(0.5), function(i) return abortFrame(3 + 3 * i * DT, 0, {probing = false}) end, {probing = false}), 0,
    "not searching")
end)

T.test("learn: a line error growing over 0.5 m in a bend at the limit is a probe_abort (line); not on a straight",
  function()
    local list = aborts(frames(0.5), function(i) return abortFrame(0, 0.5 + 0.5 * i * DT) end)
    T.eq(#list, 1, "one abort")
    T.eq(list[1].why, "line")
    T.ok(list[1].latErr > 0.5 and list[1].latErr < 0.7, "early: " .. list[1].latErr)
    T.eq(#aborts(frames(0.5), function(i) return abortFrame(0, -(0.5 + 0.5 * i * DT)) end), 1, "either side")
    T.eq(#aborts(frames(0.5), function(i) return abortFrame(0, 0.7 - 0.3 * i * DT) end), 0, "0.7 m falling")
    T.eq(#aborts(frames(0.5), function() return abortFrame(0, 0.7) end), 0, "0.7 m holding")
    T.eq(#aborts(frames(0.5), function(i) return abortFrame(0, i == 10 and 0.9 or 0.2) end), 0, "one noisy frame")
    T.eq(#aborts(frames(0.5), function(i)
      return abortFrame(0, 0.5 + 0.5 * i * DT, {latLimited = false, demand = {lat = 2}})
    end), 0, "not at the limit")
  end)

T.test("learn: a line error growing over 0.2 m while u * r stays 3 % under the demand is a probe_abort (sat)",
  function()
    T.eq(L.ABORT_SAT, 0.03)
    T.eq(L.ABORT_SAT_LINE, 0.2)
    -- the frame's a_y 5 against a demand 5.5 (9 % under): saturated
    local list, out = aborts(frames(0.5), function(i) return abortFrame(0, 0.2 + 0.5 * i * DT) end)
    T.eq(#list, 1, "one abort")
    T.eq(list[1].why, "sat")
    T.ok(list[1].latErr > 0.2 and list[1].latErr < 0.35, "early, well before 0.5 m: " .. list[1].latErr)
    T.eq(count(out, "loss"), 0, "under the loss thresholds")
    -- a_y within 3 % of the demand (5 vs 5.1): the steady error of a bend at the limit
    T.eq(#aborts(frames(0.4), function(i) return abortFrame(0, 0.2 + 0.5 * i * DT, {demand = {lat = 5.1}}) end,
      {demand = {lat = 5.1}}), 0, "no deficit: no abort under 0.5 m")
    T.eq(#aborts(frames(0.5), function() return abortFrame(0, 0.35) end), 0, "0.35 m holding")
    T.eq(#aborts(frames(0.5), function(i) return abortFrame(0, 0.18 + 0.01 * i * DT) end), 0, "growing under 0.2 m")
    T.eq(#aborts(frames(0.5), function(i)
      return abortFrame(0, 0.2 + 0.5 * i * DT, {demand = {lat = 5.5}, limit = {lat = 7}, latLimited = false})
    end), 0, "not at the limit")
  end)

T.test("learn: one abort per search; armed again once the bin stopped searching", function()
  local s, out = L.new(), {}
  feed(s, SETTLE, abortFrame(0), out)
  local n = frames(0.5)
  feed(s, n, function(i) return abortFrame(3 + 3 * i * DT) end, out)
  feed(s, n, function(i) return abortFrame(4.5 + 1 * i * DT) end, out)
  T.eq(count(out, "probe_abort"), 1, "one abort while the search stays open")
  feed(s, 2, abortFrame(1, 0, {probing = false}), out)
  feed(s, n, function(i) return abortFrame(3 + 3 * i * DT) end, out)
  T.eq(count(out, "probe_abort"), 2, "a new search can abort again")
end)

T.test("learn: a probe_abort drops the bend's steady period, as a loss does (no ok from an aborted bend)", function()
  -- a search bend at the limit 1.5 s, then the slip grows over 3 deg (or holds: the control)
  local function run(grow)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(1.5), abortFrame(0), out)
    feed(s, frames(0.3), function(i) return abortFrame(grow and 3 + 3 * i * DT or 1) end, out)
    feed(s, frames(1), frame(20, 0, {src = "own"}), out)
    return finish(s, out)
  end
  local out = run(false)
  T.eq(count(out, "steady", "lat"), 1, "control: the bend is one lateral steady")
  out = run(true)
  T.eq(count(out, "probe_abort"), 1, "one abort")
  T.eq(count(out, "steady", "lat"), 0, "the aborted bend's period is dropped")
  T.eq(count(out, "loss"), 0, "no loss")
  -- a period that closed just before the signs' onset (pending) is dropped too
  local s
  s, out = L.new(), {}
  feed(s, SETTLE + frames(1.5), abortFrame(0), out)
  feed(s, frames(0.1), frame(20, 0, {src = "own", probing = true}), out)
  feed(s, frames(0.3), function(i) return abortFrame(3 + 3 * i * DT) end, out)
  feed(s, frames(1), frame(20, 0, {src = "own"}), out)
  finish(s, out)
  T.eq(count(out, "probe_abort"), 1, "one abort")
  T.eq(count(out, "steady", "lat"), 0, "the pending steady is dropped")
end)

T.test("learn: a line jump mid-search aborts nothing under the hold; the search stays armed (0.4.2 review 4)",
  function()
    -- the path jumped (jumpAge from 0): the line error steps to 0.6 m and grows
    -- 1 m/s for 1 s, every sign over its threshold and growing
    local function jumped(i) return abortFrame(0, 0.6 + i * DT, {jumpAge = i * DT}) end
    local s, out = L.new(), {}
    feed(s, SETTLE, abortFrame(0), out)
    feed(s, frames(1), jumped, out)
    T.eq(count(out, "probe_abort"), 0, "no lateral abort under the jump's hold")
    -- after the hold the window starts empty: the first frames abort nothing ...
    local n0 = #out
    feed(s, 3, function(i) return abortFrame(0, 1.6 + i * DT, {jumpAge = L.JUMP_HOLD_S + i * DT}) end, out)
    T.eq(count(out, "probe_abort"), 0, "the held frames' history is gone")
    -- ... and a sign that keeps growing after it still aborts (the search is armed)
    feed(s, frames(0.3), function(i) return abortFrame(0, 1.65 + i * DT, {jumpAge = L.JUMP_HOLD_S + 0.1 + i * DT}) end,
      out)
    T.eq(count(out, "probe_abort"), 1, "a sign after the hold aborts")
    T.ok(#out > n0, "observations after the hold")
    -- the same growth without a jump aborts at once (the control)
    T.eq(#aborts(frames(1), function(i) return abortFrame(0, 0.6 + i * DT) end), 1, "no jump: one abort")
  end)

T.test("vlearn: the search state per run, probeOk into the steady, plan.probe", function()
  local M, c, sent, car = adapterEnv()
  local G = require("fearless/grip")
  -- ASPHALT lat bin 2 at ok = est = 0.5, c 1: a search bend at 5 m/s^2 (0.51 g) qualifies
  local p = {surfaces = {ASPHALT = {lat = {}}}}
  for i = 1, G.NBINS do p.surfaces.ASPHALT.lat[i] = {0.5, 0.5, 1, 1, 0, 0} end
  car.r = 5 / 20
  local info = {src = "own", profile = p, probeOk = true, demand = {lat = 5.5}, limit = {lat = 6}}
  for _ = 1, SETTLE + frames(1.5) do M.step("r1", c, info) end
  car.r = 0
  for _ = 1, frames(1) do M.step("r1", c, {src = "own", profile = p}) end
  local st = M.debugState()
  T.ok(st.probe and st.probe.pre, "the run's search state")
  T.ok(st.t > 2.5 and st.t < 3.5, "sim time: " .. st.t)
  local obs = kindsOf(sent, "learn_obs")
  T.ok(#obs >= 1 and obs[1].probe == true, "the steady carries probe")
  local probe
  for _, l in ipairs(kindsOf(sent, "learn")) do if l.why == "probe" then probe = l end end
  -- the steady raises ok and est to 5 / g = 0.51 first, then the search: 1.1 x the limit
  -- driven by at 20 m/s (between bin 1's 0.5 and bin 2's 0.51: ~0.509)
  T.ok(probe and probe.q == "est" and probe.old == 0.51 and probe.new > 0.555 and probe.new <= 0.561,
    "a probe event: est 0.51 -> " .. tostring(probe and probe.new))
  -- plan.probe: the bin searches (est ~0.56 > pre 0.51) and probeOk
  car.r = 5 / 20
  M.step("r1", c, info)
  T.eq(M.addPlan({}).probe, 1, "plan.probe 1")
  M.step("r1", c, {src = "own", profile = p, probeOk = false})
  T.eq(M.addPlan({}).probe, 0, "plan.probe 0 without probeOk")
  -- a new run starts a new search state: the stored est ~0.56 over ok 0.51 is guarded by a lazy pre
  M.finish("r1", c)
  M.step("r2", c, info)
  T.ok(M.debugState().probe ~= st.probe, "fresh state")
  T.eq(M.debugState().probe.pre["ASPHALT|lat|2"], 0.51, "the lazy pre: max(ok, est / 1.1)")
  -- the game AI: no plan.probe, never a search
  M.finish("r2", c)
  M.step("r3", c, {src = "game_ai", profile = p})
  T.eq(M.addPlan({}).probe, nil, "no plan.probe for the game AI")
  T.eq(#kindsOf(sent, "error"), 0, "no errors")
end)

-- The steering's start values (8 task 5): vlearn records the own AI's info.steer.
T.test("vlearn: the own AI's K and G0 into profile.steer; not frozen, not from the game AI", function()
  local M, c, sent = adapterEnv()
  local p = PROFILE.defaults("m|p|h")
  local function own(steer, frozen, src)
    M.step("r1", c, {src = src or "own", profile = p, frozen = frozen, steer = steer})
  end
  own({g0 = 0.2, k = 0.0011, kStep = false})
  T.deepEq(p.steer, {}, "no K sample, no G0 yet: nothing")
  for _ = 1, 30 do own({g0 = 0.2, k = 0.0012, kStep = true, g0Step = true}) end
  T.eq(p.steer.k.ASPHALT.k, 0.0012, "the surface's K")
  T.near(p.steer.k.ASPHALT.s, 30 * DT, 1e-9, "its steady seconds")
  T.eq(p.steer.g0, nil, "G0 refined for 0.5 s only: not recorded")
  for _ = 1, frames(4.6) do own({g0 = 0.205, k = 0.0012, g0Step = true}) end
  T.eq(p.steer.g0, 0.205, "the run's G0 refinement ran 5 s: recorded")
  T.near(p.steer.k.ASPHALT.s, 30 * DT, 1e-9, "no K sample: s holds")
  own({g0 = 0.3, k = 0.003, kStep = true, g0Measured = true}, true)
  T.eq(p.steer.g0, 0.205, "frozen: no G0")
  T.eq(p.steer.k.ASPHALT.k, 0.0012, "frozen: no K")
  own({g0 = 0.3, k = 0.003, kStep = true, g0Measured = true}, false, "game_ai")
  T.eq(p.steer.k.ASPHALT.k, 0.0012, "the game AI: no K")
  T.eq(p.steer.g0, 0.205, "the game AI: no G0")
  M.finish("r1", c)
  -- a new run: the sweep measured G0, so it is recorded at once
  local q = PROFILE.defaults("m|p|h")
  M.step("r2", c, {src = "own", profile = q, steer = {g0 = 0.22, k = 0, g0Measured = true}})
  T.eq(q.steer.g0, 0.22, "measured by the sweep")
  T.eq(q.steer.k, nil, "no K sample")
  M.finish("r2", c)
  T.eq(#kindsOf(sent, "error"), 0, "no errors")
end)

-- A profiling move (docs/v0.3.7-profiling-plan.md 3.5): vlearn detects and tells
-- src "profile" but applies nothing to the profile, records no steering, no search.
T.test("vlearn: src profile -> learn_obs with src profile, the profile unchanged, no steer, no plan.probe",
  function()
    local M, c, sent, car = adapterEnv()
    local p = PROFILE.defaults("m|p|h")
    local before = PROFILE.literal(p)
    local function step()
      M.step("r1", c, {src = "profile", profile = p, probeOk = true,
        steer = {g0 = 0.2, k = 0.0012, kStep = true, g0Measured = true}})
    end
    car.r = 5 / 20
    for _ = 1, SETTLE + frames(1.2) do step() end
    T.eq(M.addPlan({}).probe, nil, "no search on a profiling move")
    car.r = 0
    for _ = 1, frames(1) do step() end
    M.finish("r1", c)
    local obs = kindsOf(sent, "learn_obs")
    T.ok(#obs >= 1, "observations are told")
    for _, o in ipairs(obs) do T.eq(o.src, "profile", "the observation's source") end
    T.eq(#kindsOf(sent, "learn"), 0, "no learn change applied")
    T.eq(PROFILE.literal(p), before, "the profile is unchanged (no surfaces, no steer)")
    T.eq(#kindsOf(sent, "error"), 0, "no errors")
  end)

-- Slide episodes of the own AI (0.4.2 9c, docs/v0.4.2-slide-plan.md 3.1-3.3, DoD 5.1) -------

-- An own-AI frame at 20 m/s and 5 m/s^2 on the plan's speed (no deficit).
local function ownFrame(extra)
  local o = frame(20, 5, {src = "own", demand = {lat = 5.5}, limit = {lat = 6}, vPlan = 20, lim = "curve"})
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

-- A bend held 1.2 s (a pending steady), then the slip angle betaOf(t) (deg, t
-- from the slide's start) for secs with countersteer, then the bend without a
-- slide for 2 s and a straight. extra(t) adds fields to the slide's frames.
local function ownSlide(betaOf, secs, extra, noFinish, after)
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.2), ownFrame(after), out)
  feed(s, frames(secs), function(i)
    local t = i * DT
    local o = ownFrame({beta = rad(betaOf(t)), slide = 0.4})
    for k, v in pairs(extra and extra(t) or {}) do o[k] = v end
    return o
  end, out)
  local nSlide = #out
  feed(s, frames(2), ownFrame(after), out)
  local straight = {r = 0}
  for k, v in pairs(after or {}) do straight[k] = v end
  straight.r = 0
  feed(s, frames(1), ownFrame(straight), out)
  if not noFinish then finish(s, out) end
  return s, out, nSlide
end

-- 0 -> peak deg at rate deg/s, then the peak.
local function ramp(peak, rate) return function(t) return math.min(peak, rate * t) end end

T.test("learn: a controlled cheap slide (8 deg, 1 s, no deficit) is no loss; the pending steady is told", function()
  local _, out = ownSlide(ramp(8, 20), 1)
  T.eq(count(out, "loss"), 0, "no loss")
  T.eq(count(out, "steady", "lat"), 2, "the bend before and after the slide")
  local o = first(out, "slide")
  T.ok(o ~= nil, "one slide episode in the log")
  T.eq(o.ctl, "ok")
  T.eq(o.dir, "lat")
  T.eq(o.bin, 2)
  T.near(o.beta_max, 8, 0.05)
  T.ok(o.dur > 0.5 and o.dur < 1.1, "duration without the tail: " .. o.dur)
  T.near(o.v_loss, 0, 1e-9, "no deficit")
  T.near(o.a0, 5, 0.1, "a0 at its onset")
  T.eq(count(out, "slide"), 1, "one episode, no repeat")
end)

T.test("learn: a slide that slows the car 8 % is a loss (slide_cost) and drops the pending steady", function()
  -- the plan 20 m/s, the car 18.4 m/s (8 % under) through the slide and half its
  -- 1 s tail: a mean deficit of 6 % over the slide and the tail
  local s, out = L.new(), {}
  feed(s, SETTLE + frames(1.2), ownFrame(), out)
  feed(s, frames(1), function(i) return ownFrame({beta = rad(math.min(8, 20 * i * DT)), slide = 0.4, u = 18.4,
    r = 5 / 18.4}) end, out)
  feed(s, frames(0.5), ownFrame({u = 18.4, r = 5 / 18.4}), out)
  feed(s, frames(2), ownFrame(), out)
  finish(s, out)
  T.eq(count(out, "loss"), 1, "one loss")
  local o = first(out, "loss")
  T.eq(o.why, "slide_cost")
  T.eq(o.dir, "lat")
  T.eq(o.lost, nil, "not the safety cut")
  T.eq(first(out, "slide").ctl, "cost")
  T.near(first(out, "slide").v_loss, 0.06, 0.003, "the mean deficit")
  T.eq(count(out, "steady", "lat"), 1, "the bend before the slide is dropped, the one after it is told")
  -- a traffic-limited plan: the deficit is unknown, no cost
  s, out = L.new(), {}
  feed(s, SETTLE, ownFrame(), out)
  feed(s, frames(1), function(i) return ownFrame({beta = rad(math.min(8, 20 * i * DT)), slide = 0.4, u = 18.4,
    r = 5 / 18.4, lim = "vehicle"}) end, out)
  feed(s, frames(2), ownFrame(), out)
  finish(s, out)
  T.eq(count(out, "loss"), 0, "lim vehicle: no cost")
  T.eq(first(out, "slide").v_loss, nil)
end)

T.test("learn: a slide peaking at 16 deg is a cost", function()
  local _, out = ownSlide(ramp(16, 20), 1.2)
  T.eq(count(out, "loss"), 1)
  T.eq(first(out, "loss").why, "slide_cost")
  T.eq(first(out, "slide").ctl, "cost")
  T.eq(count(out, "steady", "lat"), 1, "the pending steady is dropped")
end)

T.test("learn: danger signs are lost at once (22 deg, 40 deg/s, 1.6 m, over 2 s on asphalt)", function()
  local function lost(betaOf, secs, extra, cause)
    local _, out, nSlide = ownSlide(betaOf, secs, extra)
    T.eq(count(out, "loss"), 1, cause .. ": one loss")
    local o = first(out, "loss")
    T.eq(o.why, "slide_lost", cause)
    T.eq(o.lost, true, cause)
    T.eq(first(out, "slide").cause, cause)
    T.eq(first(out, "slide").ctl, "lost")
    local at
    for i, x in ipairs(out) do if x.kind == "loss" then at = i end end
    T.ok(at <= nSlide, cause .. ": told during the slide, not at its end")
    T.eq(count(out, "steady", "lat"), 1, cause .. ": the pending steady is dropped")
    return o
  end
  lost(ramp(22, 15), 2, nil, "beta")
  lost(function(t) return t < 0.3 and 6 or math.min(14, 6 + 40 * (t - 0.3)) end, 1, nil, "grow")
  lost(ramp(8, 20), 1, function(t) return {latErr = t > 0.6 and 1.6 or 0.3} end, "line")
  lost(ramp(8, 20), 2.6, nil, "dur")
  -- on a loose surface 2.6 s is no danger yet (SLIDE_MAX_S loose 3 s; its recovery on dirt too: on asphalt
  -- the whole episode's load takes the asphalt rule, 0.4.7)
  local _, out = ownSlide(ramp(11, 20), 2.6, function() return {contact = DIRT} end, nil, {contact = DIRT})
  T.eq(count(out, "loss"), 0, "2.6 s on dirt")
  -- a danger sign skips the LOSS_S wait: told on the first frame
  local s, o2 = L.new(), {}
  feed(s, SETTLE, ownFrame(), o2)
  feed(s, 1, ownFrame({beta = rad(22), slide = 0.6}), o2)
  T.eq(count(o2, "loss"), 1, "lost on the first frame")
  -- one episode: the slide goes on, no second loss
  feed(s, frames(1), ownFrame({beta = rad(22), slide = 0.6}), o2)
  T.eq(count(o2, "loss"), 1, "no repeat")
end)

T.test("learn: a slide episode opened under the path jump's hold tells nothing, even lost", function()
  local _, out = ownSlide(ramp(22, 30), 1, function() return {jumpAge = 0.5} end)
  T.eq(count(out, "loss"), 0, "no loss")
  T.eq(first(out, "slide").ctl, "lost")
  T.eq(first(out, "slide").held, true)
  T.eq(count(out, "steady", "lat"), 2, "the pending steady stays")
end)

T.test("learn: the search's beta abort does not fire during a slide episode; the game AI keeps its losses",
  function()
    -- searching, the slip grows 3 -> 5 deg (4 deg/s) under countersteer: the episode is classified itself
    local function run(cs)
      local s, out = L.new(), {}
      feed(s, SETTLE, ownFrame({probing = true}), out)
      feed(s, frames(0.5), function(i) return ownFrame({probing = true, beta = rad(3 + 4 * i * DT), slide = cs}) end,
        out)
      feed(s, frames(2), ownFrame({probing = true}), out)
      return finish(s, out)
    end
    T.eq(count(run(0), "probe_abort"), 1, "control: without countersteer it aborts")
    T.eq(count(run(0.3), "probe_abort"), 0, "during the episode it does not")
    -- the game AI and the profiling moves: the old loss
    for _, src in ipairs({"game_ai", "profile"}) do
      local _, out = slide(8, 0.5, ASPHALT)
      if src == "profile" then
        local s
        s, out = L.new(), {}
        feed(s, SETTLE, frame(20, 5, {src = src}), out)
        feed(s, frames(0.5), frame(20, 5, {src = src, beta = rad(8)}), out)
        finish(s, out)
      end
      T.eq(count(out, "loss"), 1, src .. ": one loss")
      T.eq(first(out, "loss").why, "beta", src)
      T.eq(count(out, "slide"), 0, src .. ": no episode")
    end
  end)

T.test("learn: on a loose surface a steady 5 deg sideslip with countersteer is steady; a moving one or "
  .. "asphalt is not", function()
  local function bend5(contact, betaOf)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(1.5), function(i)
      return ownFrame({contact = contact, beta = rad(betaOf(i * DT)), slide = 0.2})
    end, out)
    feed(s, frames(1), ownFrame({contact = contact, r = 0}), out)
    return finish(s, out)
  end
  local still = function() return 5 end
  local moving = function(t) return 5 + 0.8 * math.sin(2 * math.pi * t / 0.3) end
  local out = bend5(DIRT, still)
  T.eq(count(out, "steady", "lat"), 1, "dirt, 5 deg steady: a steady period")
  T.eq(count(out, "loss"), 0)
  -- (the run's first 0.24 s have no slip history: a short ok episode there)
  for _, o in ipairs(out) do
    if o.kind == "slide" then T.ok(o.ctl == "ok" and o.dur < 0.3, "only the start's short ok episode") end
  end
  out = bend5(DIRT, moving)
  T.eq(count(out, "steady", "lat"), 0, "dirt, 5 deg moving by 1.6 deg: no steady")
  T.eq(count(out, "slide"), 1, "the moving slip with countersteer is a slide")
  out = bend5(ASPHALT, still)
  T.eq(count(out, "steady", "lat"), 0, "asphalt 5 deg: no steady")
  -- the game AI on dirt keeps 4 deg (3.3 is the own AI's)
  local s, o2 = L.new(), {}
  feed(s, SETTLE + frames(1.5), frame(20, 5, {contact = DIRT, beta = rad(5)}), o2)
  feed(s, frames(1), frame(20, 0, {contact = DIRT}), o2)
  T.eq(count(finish(s, o2), "steady", "lat"), 0, "game AI 5 deg on dirt: no steady")
end)

T.test("learn: finish(lost_control) with an open slide episode tells it lost before the pending release", function()
  local function run(why)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(1.2), ownFrame(), out)
    feed(s, frames(0.5), function(i) return ownFrame({beta = rad(math.min(8, 20 * i * DT)), slide = 0.4}) end, out)
    for _, x in ipairs(L.finish(s, why)) do out[#out + 1] = x end
    return out
  end
  local out = run("lost_control")
  T.eq(count(out, "loss"), 1, "one loss")
  T.eq(first(out, "loss").why, "slide_lost")
  T.eq(first(out, "slide").cause, "lost_control")
  T.eq(count(out, "steady", "lat"), 0, "the pending steady is dropped, not force-released")
  for _, why in ipairs({"off_road", "crash"}) do
    T.eq(first(run(why), "loss").why, "slide_lost", why)
  end
  out = run("arrived")
  T.eq(count(out, "loss"), 0, "a normal end: classified with what it has")
  T.eq(first(out, "slide").ctl, "ok")
  T.eq(count(out, "steady", "lat"), 1, "the pending steady is told")
end)

T.test("learn: a hit during a slide episode is lost", function()
  local _, out = ownSlide(ramp(8, 20), 1, function(t) return {damage = t > 0.5 and 500 or 0} end)
  T.eq(count(out, "loss"), 1)
  T.eq(first(out, "slide").cause, "crash")
end)

T.test("vlearn: vPlan/lim reach the slide episode; finish(why) tells an open one lost (the safety cut)", function()
  local M, c, sent, car = adapterEnv()
  local G = require("fearless/grip")
  local PR = require("fearless/profile")
  local p = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  car.r = 5 / 20
  local function info(extra)
    local x = {src = "own", profile = p, demand = {lat = 5.5}, limit = {lat = 6}, vPlan = 20, lim = "curve"}
    for k, v in pairs(extra or {}) do x[k] = v end
    return x
  end
  for _ = 1, SETTLE do M.step("r1", c, info()) end
  -- a slide on the plan's speed: ok; vPlan 25 (20 % deficit) would be a cost
  for _ = 1, frames(0.6) do M.step("r1", c, info({beta = rad(8), slide = 0.4})) end
  for _ = 1, frames(1.5) do M.step("r1", c, info()) end
  local obs = kindsOf(sent, "learn_obs")
  local slideObs
  for _, o in ipairs(obs) do if o.what == "slide" then slideObs = o end end
  T.ok(slideObs ~= nil, "the episode is sent as learn_obs what = slide")
  T.eq(slideObs.ctl, "ok")
  T.near(slideObs.v_loss, 0, 1e-9, "vPlan reached learn")
  T.eq(M.lastLoss("r1"), nil, "an ok slide is no loss")
  -- an open episode at the run's end by lost_control
  for _ = 1, frames(0.4) do M.step("r1", c, info({beta = rad(8), slide = 0.4})) end
  local est0 = G.limit(p, "ASPHALT", "lat", 22.5).k
  M.finish("r1", c, {profile = p, why = "lost_control"})
  local last
  for _, o in ipairs(kindsOf(sent, "learn_obs")) do if o.what == "loss" then last = o end end
  T.ok(last ~= nil and last.why == "slide_lost" and last.lost == true, "told lost at the end")
  T.near(p.surfaces.ASPHALT.lat[2][G.EST], 0.8 * est0, 1e-3, "the safety cut")
  T.eq(M.lastLoss("r1"), nil, "the run is over")
  T.eq(#kindsOf(sent, "error"), 0)
end)

-- 0.4.3 A1a: the own AI's lateral losses carry the line's own demand (aPath) and power ------

T.test("learn: an own lateral loss carries its onset's aPath and power; the game AI's carries neither", function()
  -- a slide episode lost on a straight (pathLat 0.3 m/s2): aPath, no power
  local _, out = ownSlide(ramp(22, 15), 2, function() return {pathLat = 0.3} end)
  local o = first(out, "loss")
  T.eq(o.why, "slide_lost")
  T.near(o.aPath, 0.3, 1e-9, "aPath of the onset")
  T.eq(o.power, nil, "no power")
  T.near(first(out, "slide").aPath, 0.3, 1e-9, "the slide log shows it")
  -- traction control cutting at the onset: power
  _, out = ownSlide(ramp(22, 15), 2, function() return {pathLat = 0.3, tcs = 0.7} end)
  T.eq(first(out, "loss").power, true, "tcs: power")
  -- the plan asking >= half the accel limit: power; under it: not
  _, out = ownSlide(ramp(22, 15), 2, function()
    return {pathLat = 0.3, demand = {lat = 5.5, accel = 2}, limit = {lat = 6, accel = 4}} end)
  T.eq(first(out, "loss").power, true, "demand.accel at half the limit: power")
  _, out = ownSlide(ramp(22, 15), 2, function()
    return {pathLat = 0.3, demand = {lat = 5.5, accel = 1.9}, limit = {lat = 6, accel = 4}} end)
  T.eq(first(out, "loss").power, nil, "under half: no power")
  -- an own line loss in a bend carries aPath too (what the line asked)
  local s, o2 = L.new(), {}
  feed(s, SETTLE, ownFrame({pathLat = 5.2}), o2)
  feed(s, frames(0.3), ownFrame({latErr = 1.2, pathLat = 5.2}), o2)
  local ln = first(o2, "loss")
  T.ok(ln ~= nil and ln.why == "line", "a line loss")
  T.near(ln.aPath, 5.2, 1e-9, "aPath of the line loss")
  -- without pathLat: no aPath (older callers)
  _, out = ownSlide(ramp(22, 15), 2)
  T.eq(first(out, "loss").aPath, nil, "no pathLat: no aPath")
  -- the game AI: neither field
  s, o2 = L.new(), {}
  feed(s, SETTLE, frame(20, 5, {pathLat = 0.3, tcs = 0.5}), o2)
  feed(s, frames(0.3), frame(20, 5, {beta = rad(7), pathLat = 0.3, tcs = 0.5}), o2)
  local g = first(o2, "loss")
  T.ok(g ~= nil and g.why == "beta" and g.src == "game_ai", "the game AI's beta loss")
  T.eq(g.aPath, nil, "game AI: no aPath")
  T.eq(g.power, nil, "game AI: no power")
end)

-- 0.4.7 item 2: a held loose slide is not lost by its duration alone -----------------------

T.test("learn: on loose a 4 s 10 deg slide on its line is ok; a 1.2 m line error or 7 s is lost (dur); asphalt as before",
  function()
  local function loose(secs, line)
    return ownSlide(ramp(10, 20), secs, function() return {contact = DIRT, latErr = line} end, nil, {contact = DIRT})
  end
  local _, out = loose(4, 0.8)
  T.eq(count(out, "loss"), 0, "4 s, 10 deg, 0.8 m: no loss")
  T.eq(first(out, "slide").ctl, "ok", "ok by its (zero) speed deficit")
  T.eq(first(out, "slide").cause, nil, "no danger cause")
  T.ok(first(out, "slide").dur > 3.5, "the 4 s episode: " .. first(out, "slide").dur)
  _, out = loose(4, 1.2)
  T.eq(count(out, "loss"), 1, "1.2 m: one loss")
  T.eq(first(out, "loss").why, "slide_lost")
  T.eq(first(out, "slide").cause, "dur", "lost by its duration with the line error")
  _, out = loose(7, 0.8)
  T.eq(first(out, "loss") and first(out, "loss").why, "slide_lost", "7 s: lost")
  T.eq(first(out, "slide").cause, "dur", "over SLIDE_LOOSE_MAX_S")
  -- a loose slide whose peak reaches SLIDE_NEAR_BETA_DEG is lost by its duration too
  -- (15 deg: over the loose slide angle, a beta sign; under SLIDE_LOST_BETA_DEG)
  _, out = ownSlide(ramp(15, 20), 4, function() return {contact = DIRT, latErr = 0.3} end, nil, {contact = DIRT})
  T.eq(first(out, "slide").cause, "dur", "15 deg peak: dur")
  -- asphalt unchanged: 2.5 s is lost
  _, out = ownSlide(ramp(8, 20), 2.5, function() return {latErr = 0.3} end)
  T.eq(first(out, "loss") and first(out, "loss").why, "slide_lost", "asphalt 2.5 s: lost")
  T.eq(first(out, "slide").cause, "dur", "asphalt: dur")
end)

-- 0.4.7 item 3: a loose own bend on the throttle bridges tcs / combined samples -----------

-- An own bend at the limit (20 m/s, 5 m/s^2, demand 0.92 of the limit) on
-- contact: 0.5 s clean, 0.2 s traction control cutting (tcs 0.5), 0.4 s clean,
-- 0.15 s on the throttle (+3 m/s^2: combined, the a_x window lags 0.2 s), 0.6 s
-- clean, then a straight. No clean stretch reaches 1 s alone.
local function throttleBend(contact, tcsExtra)
  local s, out = L.new(), {}
  local u = 20
  local function f(extra)
    local o = ownFrame({contact = contact, u = u, r = 5 / u})
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  feed(s, SETTLE + frames(0.5), function() return f() end, out)
  feed(s, frames(0.2), function() return f(tcsExtra or {tcs = 0.5}) end, out)
  feed(s, frames(0.4), function() return f() end, out)
  feed(s, frames(0.15), function() u = u + 3 * DT return f() end, out)
  feed(s, frames(0.6), function() return f() end, out)
  feed(s, frames(1), function() return f({r = 0, demand = {lat = 0}}) end, out)
  return finish(s, out)
end

T.test("learn: a loose own bend with traction control cutting and combined samples is one steady at the limit",
  function()
  local out = throttleBend(DIRT)
  T.eq(count(out, "steady", "lat"), 1, "one lateral steady over the bridged breaks")
  local o = first(out, "steady")
  T.eq(o.atLimit, true, "at the limit")
  T.ok(o.dur >= 1 and o.dur < 1.6, "only the clean samples count: " .. o.dur)
  T.near(o.a, 5, 0.05, "ok: the clean samples' lower quartile")
  T.eq(o.bridged, true, "a steady only through the bridge (no 1 s stretch alone)")
  local G = require("fearless/grip")
  -- a bin with its own evidence: c +0.1, ok and est unchanged (the review's 2: the bridge raised ok / est)
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local ch, note
  for _, x in ipairs(out) do ch, note = G.apply(p, x, {mu = 0.65}) end
  T.deepEq(p.surfaces.DIRT.lat[2], {0.3, 0.57, 0.2, 2, 0, 0}, "c +0.1 only (5 m/s^2 = 0.78 mu g: ok / est not raised)")
  T.eq(ch[1].why, "steady_bridge")
  -- an empty bin: nothing (its est stays inherited)
  local e = {surfaces = {}}
  for _, x in ipairs(out) do ch, note = G.apply(e, x, {mu = 0.65}) end
  T.eq(note, "bridge_empty")
  T.eq(e.surfaces.DIRT, nil, "no bin made")
  -- the same on asphalt: the breaks end the period, no steady
  T.eq(count(throttleBend(ASPHALT), "steady", "lat"), 0, "asphalt: no steady")
  -- a traction-control sample that is not otherwise eligible (a 7 deg slip) does not bridge
  -- (the period ends there; what follows the break alone may still form one)
  local slid = first(throttleBend(DIRT, {tcs = 0.5, beta = rad(7)}), "steady")
  T.ok(slid == nil or slid.dur < o.dur - 0.4, "tcs with a slide: no bridge (" .. (slid and slid.dur or "-") .. " s)")
  -- the game AI on loose: unchanged
  local g = L.new()
  local go = {}
  feed(g, SETTLE + frames(0.6), frame(20, 5, {contact = DIRT}), go)
  feed(g, frames(0.2), frame(20, 5, {contact = DIRT, tcs = 0.5}), go)
  feed(g, frames(0.6), frame(20, 5, {contact = DIRT}), go)
  feed(g, frames(1), frame(20, 0, {contact = DIRT}), go)
  finish(g, go)
  T.eq(count(go, "steady", "lat"), 0, "game AI: no bridge")
end)

T.test("learn: the loose bridge holds at most 1 s of breaks per period", function()
  local s, out = L.new(), {}
  local function f(extra)
    local o = ownFrame({contact = DIRT})
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  feed(s, SETTLE + frames(0.5), f(), out)
  for _ = 1, 3 do
    feed(s, frames(0.4), f({tcs = 0.5}), out) -- 1.2 s of tcs in all: the third break ends the period
    feed(s, frames(0.3), f(), out)
  end
  feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}}), out)
  finish(s, out)
  local o = first(out, "steady")
  T.ok(o ~= nil, "the period before the third break is told")
  T.ok(o.dur < 1.2, "it ended at the third break: " .. o.dur)
  T.eq(count(out, "steady", "lat"), 1, "one")
end)

-- 0.4.7 item 4: an ok loose slide is the slide credit's candidate --------------------------

T.test("learn: an ok loose own slide at the curve limit is a slide_credit candidate; grip credits it once per bend",
  function()
  local G = require("fearless/grip")
  local function looseSlide(extra)
    return ownSlide(ramp(10, 20), 2, function()
      local o = {contact = DIRT, latErr = 0.3, pathLat = 5, tcs = 0.6}
      for k, v in pairs(extra or {}) do o[k] = v end
      return o
    end, nil, {contact = DIRT}) -- the bends around it on gravel too (the whole episode on loose)
  end
  local _, out = looseSlide()
  T.eq(count(out, "loss"), 0, "no loss")
  T.eq(count(out, "slide_credit"), 1, "one candidate")
  local o = first(out, "slide_credit")
  T.eq(o.ctl, "ok")
  T.eq(o.surf, "DIRT")
  T.eq(o.bin, 2)
  T.near(o.beta_max, 10, 0.05, "beta_max")
  T.near(o.line_max, 0.3, 1e-9, "line_max")
  T.near(o.lim_share, 1, 1e-9, "the plan at the curve limit through the slide")
  T.near(o.cs_max, 0.4, 1e-9, "countersteer weight")
  T.near(o.tcs_min, 0.6, 1e-9, "the lowest traction control coefficient")
  T.near(o.aPath, 5, 1e-9)
  T.eq(o.bend, 1, "the run's first bend")
  T.eq(o.mixed, nil, "all of it on gravel")
  G.resetQuiet()
  -- a bin with its own steady from before (the candidate comes before the held steady is told)
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local run, credited, cnote = G.newProbeRun(), nil, nil
  for _, x in ipairs(out) do
    local ch, note = G.apply(p, x, {mu = 1, run = run, t = 10})
    if x.kind == "slide_credit" then credited, cnote = ch, note end
  end
  T.eq(cnote, nil, "credited")
  T.eq(#credited, 1, "the credit: one change")
  T.eq(credited[1].why, "slide_credit")
  T.near(credited[1].new - credited[1].old, G.C_SLIDE, 1e-9, "c + 0.05")
  T.eq(p.surfaces.DIRT.brake, nil, "no braking bin")
  -- not at the curve limit: the candidate's share tells it
  _, out = looseSlide({demand = {lat = 4}, limit = {lat = 6}})
  T.ok(first(out, "slide_credit").lim_share < 0.8, "under the limit: " .. first(out, "slide_credit").lim_share)
  -- asphalt and a cost slide: no candidate
  _, out = ownSlide(ramp(8, 20), 1)
  T.eq(count(out, "slide_credit"), 0, "asphalt: none")
  _, out = ownSlide(ramp(16, 20), 1.2, function() return {contact = DIRT} end)
  T.eq(first(out, "slide").ctl, "cost")
  T.eq(count(out, "slide_credit"), 0, "a cost slide: none")
end)

-- 0.4.7 round 2 (the review's findings 1, 5, 6) ----------------------------------------------

-- An own frame on contact braking at 6 m/s^2 (the plan at its braking limit).
local function ownBrake(u, contact)
  return {u = u, r = 0, steer = 0, contact = contact, src = "own", beta = 0, gear = 3,
    demand = {brake = 6, lat = 0}, limit = {brake = 6.2, lat = 6}, vPlan = u, lim = "curve"}
end

T.test("learn: a held loose slide past SLIDE_MAX_S.loose still drops the braking period next to it (as dur did)",
  function()
  -- 0.76 s braking at the limit, then at once a 4.28 s 10 deg gravel slide on its line
  local function run(secs)
    local s, out = L.new(), {}
    local u = 22
    feed(s, SETTLE + frames(0.76), function()
      u = u - 6 * DT
      return ownBrake(u, DIRT)
    end, out)
    feed(s, frames(secs), function(i)
      local t = i * DT
      return ownFrame({u = u, r = 5 / u, contact = DIRT, beta = rad(math.min(10, 20 * t)), slide = 0.4,
        latErr = 0.3, vPlan = u})
    end, out)
    feed(s, frames(2), ownFrame({u = u, r = 5 / u, contact = DIRT, vPlan = u}), out)
    feed(s, frames(1), ownFrame({u = u, r = 0, contact = DIRT, vPlan = u}), out)
    finish(s, out)
    return out
  end
  local out = run(4.28)
  T.eq(first(out, "slide").ctl, "ok", "the slide itself is ok (the rally rule)")
  T.eq(count(out, "loss"), 0, "no loss")
  T.eq(count(out, "steady", "brake"), 0, "the braking period before it is dropped, as main's dur loss dropped it")
  -- a shorter one (under SLIDE_MAX_S.loose) keeps it, as before
  out = run(2.5)
  T.eq(first(out, "slide").ctl, "ok")
  T.eq(count(out, "steady", "brake"), 1, "2.5 s: the braking period is told")
end)

T.test("learn: a loose slide that crosses onto asphalt takes the asphalt duration rule and is no credit", function()
  -- 3.92 s from gravel onto asphalt after 0.3 s (the review's case): lost by its duration
  local _, out = ownSlide(ramp(10, 20), 3.92, function(t)
    return {contact = t < 0.3 and DIRT or ASPHALT, latErr = 0.3}
  end)
  T.eq(first(out, "loss") and first(out, "loss").why, "slide_lost", "lost")
  T.eq(first(out, "slide").cause, "dur", "by its duration (the asphalt rule)")
  T.eq(count(out, "slide_credit"), 0, "no candidate")
  -- an ok gravel slide whose tail runs onto asphalt: the candidate is mixed, grip gives nothing
  _, out = ownSlide(ramp(10, 20), 1.5, function() return {contact = DIRT, latErr = 0.3, pathLat = 5} end)
  T.eq(first(out, "slide_credit").mixed, true, "the tail on asphalt: mixed (the 2 s bend after it is asphalt)")
  local G = require("fearless/grip")
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local _, note = G.apply(p, first(out, "slide_credit"), {mu = 1, run = G.newProbeRun(), t = 10})
  T.eq(note, "credit_mixed")
end)

T.test("learn: a hazard end (off_road) or a hazard stop in the recovery tail gives no slide credit", function()
  local G = require("fearless/grip")
  local function slideThen(tailExtra, why, tailSecs)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(1.2), ownFrame({contact = DIRT}), out)
    feed(s, frames(1.5), function(i)
      return ownFrame({contact = DIRT, beta = rad(math.min(10, 20 * i * DT)), slide = 0.4, latErr = 0.3, pathLat = 5})
    end, out)
    feed(s, frames(0.55), ownFrame({contact = DIRT, pathLat = 5}), out) -- REARM_S without a sign: the tail
    feed(s, frames(tailSecs or 0.1), ownFrame(tailExtra), out)
    for _, x in ipairs(L.finish(s, why)) do out[#out + 1] = x end
    return first(out, "slide_credit")
  end
  -- the tail runs out while the run drives on: a clean candidate (round 3: an episode the run's end cuts
  -- off, whatever its reason, is hazard; the round 2 expectation took a nil reason in the tail as clean)
  local base = slideThen({contact = DIRT, pathLat = 5}, nil, 1)
  T.ok(base ~= nil and not base.hazard, "the tail ends while driving: a clean candidate")
  for _, why in ipairs({"nil", "stop", "ge_stop", "arrived"}) do
    local h = slideThen({contact = DIRT, pathLat = 5}, why ~= "nil" and why or nil)
    T.eq(h and h.hazard, true, "the run ends in the tail (" .. why .. "): hazard")
  end
  local g = slideThen({contact = DIRT, pathLat = 5, stop = "ge_stop"}, nil, 1)
  T.eq(g and g.hazard, true, "a ge_stop in the tail's frames: hazard")
  local o = slideThen({contact = DIRT, pathLat = 5}, "off_road")
  T.eq(o.hazard, true, "off_road in the tail: hazard")
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local ch, note = G.apply(p, o, {mu = 1, run = G.newProbeRun(), t = 10})
  T.eq(#ch, 0, "no change")
  T.eq(note, "credit_hazard")
  o = slideThen({contact = DIRT, pathLat = 5, stop = "crash"}, nil)
  T.eq(o.hazard, true, "a hazard stop in the tail's frames: hazard")
end)

T.test("learn: the loose bridge needs the same bend's lateral load (a straight or a sign change ends it) in one budget",
  function()
  local function run(mid, midSecs, after)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(0.6), ownFrame({contact = DIRT}), out)
    feed(s, frames(midSecs), ownFrame(mid), out)
    feed(s, frames(0.6), ownFrame(after or {contact = DIRT}), out)
    feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}}), out)
    return finish(s, out)
  end
  -- a gentle bend (1.2 m/s^2) easing to straight and back with traction control cutting
  -- (smooth: the yaw rate ramps): the bridge does not carry the straight (the review's case)
  local function gentle(peak)
    local s, out = L.new(), {}
    local function f(r, extra)
      local o = ownFrame({contact = DIRT, r = r, demand = {lat = 20 * r}, limit = {lat = 1.3}})
      for k, v in pairs(extra or {}) do o[k] = v end
      return o
    end
    feed(s, SETTLE + frames(0.6), f(0.06), out)
    local n = frames(0.9)
    feed(s, n, function(i)
      local x = math.abs(i / n * 2 - 1) -- 1 -> 0 -> 1
      return f(0.06 * (peak + (1 - peak) * x), {tcs = 0.5, demand = {lat = 0}})
    end, out)
    feed(s, frames(0.6), f(0.06), out)
    feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}}), out)
    return finish(s, out)
  end
  T.eq(count(gentle(0), "steady", "lat"), 0, "through a straight: no steady")
  T.eq(count(gentle(0.9), "steady", "lat"), 1, "the bend's load all through: one")
  -- the same with the bend's load: one bridged steady
  T.eq(count(run({contact = DIRT, tcs = 0.5}, 0.8), "steady", "lat"), 1, "the bend's load bridges")
  -- the other bend's sign after the bridge: ends it
  T.eq(count(run({contact = DIRT, tcs = 0.5}, 0.5, {contact = DIRT, r = -5 / 20}), "steady", "lat"), 0, "sign change")
  -- 0.98 s of traction control and then 0.1 s combined: past the one budget, the period ends (the review's 9)
  local s, out = L.new(), {}
  local u = 20
  feed(s, SETTLE + frames(0.6), ownFrame({contact = DIRT}), out)
  feed(s, frames(0.98), ownFrame({contact = DIRT, tcs = 0.5}), out)
  feed(s, frames(0.1), function() u = u + 4 * DT return ownFrame({contact = DIRT, u = u, r = 5 / u}) end, out)
  feed(s, frames(0.6), ownFrame({contact = DIRT, u = u, r = 5 / u}), out)
  feed(s, frames(1), ownFrame({contact = DIRT, u = u, r = 0, demand = {lat = 0}}), out)
  finish(s, out)
  T.eq(count(out, "steady", "lat"), 0, "1.08 s of breaks: no bridged steady")
end)

T.test("learn: a bridged loose period with a 1 s stretch of its own keeps that stretch's ok (as without the bridge)",
  function()
  local s, out = L.new(), {}
  feed(s, SETTLE, ownFrame({contact = DIRT, r = 3 / 20}), out)
  local n = frames(1.05)
  feed(s, n, function(i) return ownFrame({contact = DIRT, r = (3 + 2 * i / n) / 20}) end, out) -- 3 -> 5 m/s^2
  feed(s, frames(0.3), ownFrame({contact = DIRT, r = 5 / 20, tcs = 0.5}), out)
  feed(s, frames(0.9), ownFrame({contact = DIRT, r = 6 / 20}), out) -- 6 m/s^2, 0.9 s: not a period alone
  feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}}), out)
  finish(s, out)
  T.eq(count(out, "steady", "lat"), 1, "one")
  local o = first(out, "steady")
  T.eq(o.bridged, nil, "a steady of its own")
  T.ok(o.a < 3.6, "ok: the 1 s stretch's quartile (3.5), not one the 6 m/s^2 the bridge joined lifts: " .. o.a)
  T.eq(o.probe, false, "a bridged period never searches")
end)

T.test("learn: the slide credit's bend follows the road (curvature), not the plan's curve limit", function()
  local s, out = L.new(), {}
  local function slide(extra)
    feed(s, frames(2), function(i)
      local o = ownFrame({contact = DIRT, beta = rad(math.min(10, 20 * i * DT)), slide = 0.4, latErr = 0.3, pathLat = 5})
      for k, v in pairs(extra or {}) do o[k] = v end
      return o
    end, out)
  end
  feed(s, SETTLE + frames(1.2), ownFrame({contact = DIRT}), out)
  slide()
  -- one even bend: the plan off its curve limit for 1.2 s, then the second slide
  feed(s, frames(2.5), ownFrame({contact = DIRT, demand = {lat = 4}, limit = {lat = 6}}), out)
  slide()
  -- a straight of 1.5 s, then the next bend (the other way)
  feed(s, frames(2.5), ownFrame({contact = DIRT}), out)
  feed(s, frames(1.5), ownFrame({contact = DIRT, r = 0}), out)
  feed(s, frames(0.5), ownFrame({contact = DIRT, r = -5 / 20}), out)
  slide({r = -5 / 20})
  feed(s, frames(2.5), ownFrame({contact = DIRT, r = -5 / 20}), out)
  finish(s, out)
  local bends = {}
  for _, o in ipairs(out) do if o.kind == "slide_credit" then bends[#bends + 1] = o.bend end end
  T.eq(#bends, 3, "three candidates")
  T.eq(bends[1], bends[2], "the same bend: one id (one credit)")
  T.ok(bends[3] ~= bends[2], "after the straight: the next bend")
  -- a short swing through straight (0.5 s) keeps the bend
  local q = L.new()
  feed(q, SETTLE + frames(1), ownFrame({contact = DIRT}), {})
  local b0 = q.bendId
  feed(q, frames(0.5), ownFrame({contact = DIRT, r = 0}), {})
  feed(q, frames(0.5), ownFrame({contact = DIRT}), {})
  T.eq(q.bendId, b0, "0.5 s straight: the same bend")
  feed(q, frames(1.1), ownFrame({contact = DIRT, r = -5 / 20}), {})
  T.eq(q.bendId, b0 + 1, "1.1 s of the other sign: a new bend")
end)

-- 0.4.7 round 3 (the re-review's findings) ---------------------------------------------------

T.test("learn: a bridged loose period's grip observation is its qualifying stretch's (speed bin, mu, limit share)",
  function()
  -- the review's case: a clean 1.05 s stretch at 14.8 m/s (bin 1, at the limit, mu 0.6), traction control
  -- while the car speeds up to 16 m/s, then 0.6 s at 16 m/s off the limit (mu 0.8): the mean is 15.2 m/s (bin 2)
  local s, out = L.new(), {}
  local u = 14.8
  local function f(extra)
    local o = ownFrame({contact = DIRT, u = u, r = 5 / u, mu = 0.6, vPlan = u})
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  feed(s, SETTLE + frames(1.05), function() return f() end, out)
  feed(s, frames(0.5), function() u = u + 1.2 / 0.5 * DT return f({tcs = 0.5}) end, out)
  feed(s, frames(0.8), function() return f({mu = 0.8, demand = {lat = 4}}) end, out)
  feed(s, frames(1), function() return f({r = 0, demand = {lat = 0}}) end, out)
  finish(s, out)
  T.eq(count(out, "steady", "lat"), 1, "one")
  local o = first(out, "steady")
  T.eq(o.bridged, nil, "a stretch of its own")
  T.eq(o.bin, 1, "the stretch's bin (14.8 m/s), not the period's mean: v " .. o.v)
  T.near(o.v, 14.8, 0.05, "the stretch's speed")
  T.near(o.mu, 0.6, 1e-9, "the stretch's friction")
  T.eq(o.atLimit, true, "the stretch at the limit all through")
  T.ok(o.dur < 1.2, "the stretch's duration: " .. o.dur)
  -- grip: only bin 1 changes (main: the lone stretch updates bin 1 only)
  local G = require("fearless/grip")
  local p = {surfaces = {DIRT = {lat = {{0.3, 0.57, 0.1, 1, 0, 0}, {0.4, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  for _, x in ipairs(out) do G.apply(p, x, {mu = 0.65}) end
  T.deepEq(p.surfaces.DIRT.lat[2], {0.4, 0.57, 0.1, 1, 0, 0}, "bin 2 unchanged")
  T.ok(p.surfaces.DIRT.lat[1][1] > 0.3, "bin 1 took it: ok " .. p.surfaces.DIRT.lat[1][1])
end)

T.test("learn: the loose bridge's same bend is the signed line at the car (its mirror image bridges alike)", function()
  -- the gentle bend of the round 2 test, both ways, with pathLat = |k| * v^2 ahead as vown gives it (5: the
  -- next bend's, unsigned) and lineK the line's signed curvature at the car
  local function gentle(peak, sg, lineOf)
    local s, out = L.new(), {}
    local function f(r, extra)
      local o = ownFrame({contact = DIRT, r = sg * r, demand = {lat = 20 * r}, limit = {lat = 1.3}, pathLat = 5,
        lineK = sg * (lineOf and lineOf(r) or r / 20)})
      for k, v in pairs(extra or {}) do o[k] = v end
      return o
    end
    feed(s, SETTLE + frames(0.6), f(0.06), out)
    local n = frames(0.9)
    feed(s, n, function(i)
      local x = math.abs(i / n * 2 - 1) -- 1 -> 0 -> 1
      return f(0.06 * (peak + (1 - peak) * x), {tcs = 0.5, demand = {lat = 0}})
    end, out)
    feed(s, frames(0.6), f(0.06), out)
    feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}, lineK = 0}), out)
    return count(finish(s, out), "steady", "lat")
  end
  for _, sg in ipairs({1, -1}) do
    local side = sg > 0 and "right" or "left"
    T.eq(gentle(0, sg), 0, side .. ": through a straight (the line straight at the car): no steady")
    T.eq(gentle(0.9, sg), 1, side .. ": the bend's load all through: one")
    -- the yaw rate dips under the floor while the line at the car still bends (5 m/s^2): it bridges
    T.eq(gentle(0, sg, function() return 5 / 400 end), 1, side .. ": the line's own bend bridges")
  end
end)

T.test("learn: the slide credit's bend follows the line's curvature, not the yaw rate", function()
  -- the re-review's case: the yaw rate falls for 1.2 s inside one bend whose line asks the same all through
  local G = require("fearless/grip")
  local K = 5 / 400
  local s, out = L.new(), {}
  local function slide()
    feed(s, frames(2), function(i)
      return ownFrame({contact = DIRT, lineK = K, beta = rad(math.min(10, 20 * i * DT)), slide = 0.4, latErr = 0.3,
        pathLat = 5})
    end, out)
  end
  feed(s, SETTLE + frames(1.2), ownFrame({contact = DIRT, lineK = K}), out)
  slide()
  feed(s, frames(0.6), ownFrame({contact = DIRT, lineK = K}), out)
  feed(s, frames(1.2), ownFrame({contact = DIRT, lineK = K, r = 0}), out)
  feed(s, frames(0.7), ownFrame({contact = DIRT, lineK = K}), out)
  slide()
  feed(s, frames(2.5), ownFrame({contact = DIRT, lineK = K}), out)
  finish(s, out)
  local cands = {}
  for _, o in ipairs(out) do if o.kind == "slide_credit" then cands[#cands + 1] = o end end
  T.eq(#cands, 2, "two candidates")
  T.eq(cands[1].bend, cands[2].bend, "one bend")
  G.resetQuiet()
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local run, credits = G.newProbeRun(), 0
  for _, o in ipairs(cands) do
    for _, ch in ipairs((G.apply(p, o, {mu = 1, run = run, t = 10}))) do
      if ch.why == "slide_credit" then credits = credits + 1 end
    end
  end
  T.eq(credits, 1, "one credit")
  -- the line straight for 1.1 s between them (the yaw rate unchanged): the next bend
  local q = L.new()
  feed(q, SETTLE + frames(1), ownFrame({contact = DIRT, lineK = K}), {})
  local b0 = q.bendId
  feed(q, frames(1.1), ownFrame({contact = DIRT, lineK = 0}), {})
  feed(q, frames(0.2), ownFrame({contact = DIRT, lineK = K}), {})
  T.eq(q.bendId, b0 + 1, "the line straight for 1.1 s: a new bend")
end)

T.test("vlearn: the slide credit's quiet time runs on the vehicle's sim clock across runs", function()
  -- the re-review's case: a lost slide in one run, 65 s of the vehicle's clock (no run) before the next
  -- run's controlled slide: credited; 30 s: still quiet
  local function twoRuns(gap)
    local M, c, sent, car = adapterEnv("DIRT")
    require("fearless/grip").resetQuiet()
    c.simT = 1000
    local p = {key = "car|cfg|1", surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.4, 1, 0, 0},
      {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
    local function info(extra)
      local o = {src = "own", profile = p, beta = 0, slide = 0, tcs = 1, latErr = 0.3, latLimited = true,
        demand = {lat = 5.5, brake = 0, accel = 0}, limit = {lat = 6, brake = 6, accel = 3}, vPlan = 20,
        lim = "curve", pathLat = 5, lineK = 5 / 400}
      for k, v in pairs(extra or {}) do o[k] = v end
      return o
    end
    local function steps(id, secs, f)
      for i = 1, frames(secs) do
        c.simT = c.simT + DT
        M.step(id, c, f(i * DT))
      end
    end
    car.u, car.r = 20, 5 / 20
    steps("r1", 1.5, function() return info() end)
    steps("r1", 0.4, function() return info({beta = rad(22), slide = 0.4}) end) -- lost (over 20 deg)
    steps("r1", 1, function() return info() end)
    M.finish("r1", c)
    local mark = #sent
    c.simT = c.simT + gap -- the car stands, the vehicle's clock runs
    steps("r2", 1.2, function() return info() end)
    steps("r2", 2, function(t) return info({beta = rad(math.min(10, 20 * t)), slide = 0.4, tcs = 0.6}) end)
    steps("r2", 2, function() return info() end)
    car.r = 0
    steps("r2", 1, function() return info({lineK = 0, demand = {lat = 0, brake = 0, accel = 0}}) end)
    M.finish("r2", c)
    local lost, credits = false, 0
    for i, m in ipairs(sent) do
      if i <= mark and m.kind == "learn_obs" and m.what == "slide" and m.ctl == "lost" then lost = true end
      if i > mark and m.kind == "learn" and m.why == "slide_credit" then credits = credits + 1 end
    end
    return lost, credits
  end
  local lost, credits = twoRuns(65)
  T.eq(lost, true, "the first run's slide is lost")
  T.eq(credits, 1, "65 s later on the vehicle's clock: credited")
  _, credits = twoRuns(30)
  T.eq(credits, 0, "30 s later: still quiet")
end)

T.test("learn: an episode with a significant load on another class takes the asphalt rule and is no credit", function()
  local G = require("fearless/grip")
  -- the re-review's case: asphalt under 25 % of the load (one wheel), gravel the main material
  local MIX25 = wheels({"DIRT", "DIRT", "DIRT", "ASPHALT"})
  local MIX10 = wheels({"DIRT", "DIRT", "DIRT", "ASPHALT"}, {4000, 4000, 4000, 1333})
  T.eq(MIX25.surf, "DIRT", "gravel the main material")
  local function slideOn(contact, secs)
    return ownSlide(ramp(10, 20), secs, function() return {contact = contact, latErr = 0.3, pathLat = 5} end,
      nil, {contact = DIRT})
  end
  local _, out = slideOn(MIX25, 3.96)
  T.eq(first(out, "loss") and first(out, "loss").why, "slide_lost", "3.96 s on 25 % asphalt: lost")
  T.eq(first(out, "slide").cause, "dur", "by the asphalt duration rule")
  T.eq(count(out, "slide_credit"), 0, "no candidate")
  _, out = slideOn(MIX25, 1.5)
  local o = first(out, "slide_credit")
  T.eq(o.mixed, true, "1.5 s on 25 % asphalt: mixed")
  G.resetQuiet()
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  local _, note = G.apply(p, o, {mu = 1, run = G.newProbeRun(), t = 10})
  T.eq(note, "credit_mixed")
  -- 10 % on asphalt: the loose rules (an edge wheel's light touch)
  _, out = slideOn(MIX10, 3.96)
  T.eq(count(out, "loss"), 0, "10 %: no loss")
  T.eq(first(out, "slide_credit").mixed, nil, "10 %: all of it on the loose class")
  -- 25 % for 0.15 s only (under SLIDE_OTHER_S): still loose
  _, out = ownSlide(ramp(10, 20), 3.96, function(t)
    return {contact = (t > 1 and t < 1.15) and MIX25 or DIRT, latErr = 0.3, pathLat = 5}
  end, nil, {contact = DIRT})
  T.eq(count(out, "loss"), 0, "0.15 s at 25 %: no loss")
  T.eq(first(out, "slide_credit").mixed, nil, "0.15 s at 25 %: not mixed")
end)

-- 0.4.7 round 4 (the narrow re-check's findings) -----------------------------------------------

T.test("learn: the loose bridge's continuity is the line's own curvature when it is known (not the yaw rate)",
  function()
  -- the re-check's case: the car's earlier yaw rate (5 m/s^2 of the period's sign) carries on while the
  -- line at the car is straight or bends the other way; 0.6 s clean, 0.5 s traction control, 0.6 s clean
  local K = 5 / 400
  local function run(kMid)
    local s, out = L.new(), {}
    feed(s, SETTLE + frames(0.6), ownFrame({contact = DIRT, lineK = K}), out)
    feed(s, frames(0.5), ownFrame({contact = DIRT, lineK = kMid, tcs = 0.5}), out)
    feed(s, frames(0.6), ownFrame({contact = DIRT, lineK = K}), out)
    feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}, lineK = 0}), out)
    return finish(s, out)
  end
  T.eq(count(run(0), "steady", "lat"), 0, "the line straight at the car: no bridge")
  T.eq(count(run(-K), "steady", "lat"), 0, "the line bending the other way: no bridge")
  local out = run(K)
  T.eq(count(out, "steady", "lat"), 1, "the same bend: one bridged steady")
  T.eq(first(out, "steady").bridged, true)
  local G = require("fearless/grip")
  local p = {surfaces = {DIRT = {lat = {{0, 0, 0, 0, 0, 0}, {0.3, 0.57, 0.1, 1, 0, 0}, {0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}}}}
  for _, x in ipairs(out) do G.apply(p, x, {mu = 0.65}) end
  T.deepEq(p.surfaces.DIRT.lat[2], {0.3, 0.57, 0.2, 2, 0, 0}, "c +0.1 only")
  -- without lineK the car's lateral acceleration still decides (the fallback)
  local s, o2 = L.new(), {}
  feed(s, SETTLE + frames(0.6), ownFrame({contact = DIRT}), o2)
  feed(s, frames(0.5), ownFrame({contact = DIRT, tcs = 0.5}), o2)
  feed(s, frames(0.6), ownFrame({contact = DIRT}), o2)
  feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}}), o2)
  T.eq(count(finish(s, o2), "steady", "lat"), 1, "no lineK: the yaw rate's load bridges")
end)

T.test("learn: a combined sample the loose bridge rejects is still the old lone break (one observation as before)",
  function()
  -- the re-check's regression: 1.1 s of a loose own bend, then the speed steps up 0.5 m/s for 5 frames (a_x
  -- over 0.2 s: two 5-frame "combined" breaks, each under GAP_S) while the line at the car is straight (the
  -- bridge rejects them), then 1.1 s more of the bend: one 2.45 s observation as in 0.4.6, not two halves
  local K = 5 / 400
  local s, out = L.new(), {}
  local function f(u, extra)
    local o = ownFrame({contact = DIRT, u = u, r = 5 / u, lineK = K})
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  feed(s, SETTLE + frames(1.1), f(20), out)
  local seen = 0
  local function step(n, g)
    for i = 1, n do
      for _, x in ipairs(L.step(s, g(i), DT)) do out[#out + 1] = x end
      if s.cur.lrn == "combined" then seen = seen + 1 end
    end
  end
  step(5, function() return f(20.5, {lineK = 0}) end)
  step(5, function() return f(20) end)
  step(12, function() return f(20, {lineK = 0}) end)
  feed(s, frames(1.1), f(20), out)
  feed(s, frames(1), ownFrame({contact = DIRT, r = 0, demand = {lat = 0}, lineK = 0}), out)
  finish(s, out)
  T.eq(seen, 10, "two 5-frame combined breaks")
  T.eq(count(out, "steady", "lat"), 1, "one observation")
  local o = first(out, "steady")
  T.ok(o.dur > 2.4, "the whole period: " .. o.dur)
  T.eq(o.bridged, nil, "not a bridged one")
  T.near(o.a, 5, 0.05, "a")
  T.eq(o.atLimit, true)
end)

T.test("learn: a loose slide's duration rule reads the whole episode's load on another class (recovery too)",
  function()
  -- the re-check's case: a 2.47 s gravel slide whose recovery puts 25 % of the load on asphalt stayed ok
  -- (the credit already saw it as mixed); now the asphalt rule (over SLIDE_MAX_S.asphalt): lost by "dur"
  local MIX25 = wheels({"DIRT", "DIRT", "DIRT", "ASPHALT"})
  local function slideThen(contact, secs)
    return ownSlide(ramp(10, 20), secs, function() return {contact = DIRT, latErr = 0.3, pathLat = 5} end,
      nil, {contact = contact})
  end
  local _, out = slideThen(MIX25, 2.47)
  T.eq(first(out, "loss") and first(out, "loss").why, "slide_lost", "25 % asphalt in the recovery: lost")
  T.eq(first(out, "slide").cause, "dur", "by the asphalt duration rule")
  T.eq(count(out, "slide_credit"), 0, "no candidate")
  -- the same slide all on gravel: ok as before
  _, out = slideThen(DIRT, 2.47)
  T.eq(count(out, "loss"), 0, "pure gravel: no loss")
  T.eq(first(out, "slide").ctl, "ok")
  T.eq(first(out, "slide_credit").mixed, nil)
  -- the load on asphalt only late in the tail (after REARM_S): still the asphalt rule at the episode's end
  local s, o2 = L.new(), {}
  feed(s, SETTLE + frames(1.2), ownFrame({contact = DIRT}), o2)
  feed(s, frames(2.47), function(i)
    return ownFrame({contact = DIRT, beta = rad(math.min(10, 20 * i * DT)), slide = 0.4, latErr = 0.3})
  end, o2)
  feed(s, frames(0.6), ownFrame({contact = DIRT}), o2)
  feed(s, frames(0.4), ownFrame({contact = MIX25}), o2)
  feed(s, frames(2), ownFrame({contact = DIRT}), o2)
  finish(s, o2)
  T.eq(first(o2, "slide").ctl, "lost", "25 % asphalt in the tail: lost")
  T.eq(first(o2, "slide").cause, "dur")
  T.eq(count(o2, "slide_credit"), 0)
end)

-- q138: ABS of a car with ABS is told as such; a credit carries its onset's acceleration --------

T.test("learn: an ABS loss of a car with ABS carries sys; one with only the lock limiter (a car without ABS) does not",
  function()
  local function absRun(extra)
    local s, out = L.new(), {}
    local u = 30
    feed(s, SETTLE + frames(0.6), function()
      u = u - 6 * DT
      local o = frame(u, 0, {src = "own", contact = DIRT, abs = true})
      for k, v in pairs(extra) do o[k] = v end
      return o
    end, out)
    finish(s, out)
    return first(out, "loss")
  end
  local withAbs = absRun({absSys = true})
  T.eq(withAbs.why, "abs")
  T.eq(withAbs.sys, true, "the car's own ABS")
  local limiter = absRun({})
  T.eq(limiter.why, "abs")
  T.eq(limiter.sys, nil, "the lock limiter of a car without ABS: a loss as before")
end)

T.test("learn: a 12 degree beta sign before or after ABS confirmation makes one ordinary brake loss", function()
  local G = require("fearless/grip")
  for _, betaAt in ipairs({0.1, 0.4}) do
    local s, out, u = L.new(), {}, 25
    local function brake(n, abs, beta)
      feed(s, n, function()
        u = u - 3.2 * DT
        return frame(u, 0, {src = "own", contact = DIRT, abs = abs, absSys = abs, mu = 1, beta = beta})
      end, out)
    end
    brake(SETTLE)
    brake(frames(betaAt), true)
    T.eq(count(out, "loss"), 0, "the episode is still open")
    brake(1, true, rad(12))
    brake(frames(0.3), true)
    brake(frames(L.REARM_S))
    T.eq(count(out, "loss"), 1)
    local loss = first(out, "loss")
    T.eq(loss.why, "abs")
    T.eq(loss.sys, nil)
    local ch = G.apply({surfaces = {}}, loss, {})
    T.eq(ch[1].why, "loss")
    T.near(ch[1].new, 0.57 * G.LOSS_CUT, 1e-9)
  end
end)

T.test("learn: ABS braking uses the old loss path when any frame in the ax window is on asphalt", function()
  local G = require("fearless/grip")
  local s, out, u = L.new(), {}, 25
  local function brake(n, contact, abs)
    feed(s, n, function()
      u = u - 3.2 * DT
      return frame(u, 0, {src = "own", contact = contact, abs = abs, absSys = abs, mu = 1})
    end, out)
  end
  brake(SETTLE, DIRT)
  brake(1, ASPHALT) -- both ax endpoints are dirt
  brake(frames(0.1), DIRT)
  brake(frames(0.4), DIRT, true)
  T.eq(count(out, "loss"), 1, "the ordinary loss is told during braking")
  local loss = first(out, "loss")
  T.eq(loss.surf, "DIRT")
  T.eq(loss.sys, nil)
  local ch = G.apply({surfaces = {}}, loss, {})
  T.eq(ch[1].why, "loss")
  T.near(ch[1].new, 0.57 * G.LOSS_CUT, 1e-9)
end)

T.test("vlearn: ABS evidence requires the own AI, installed ABS, and positive brake input", function()
  for _, case in ipairs({{true, 0.6, "own", true}, {1, 0.6, "own", true}, {nil, 0.6, "own"}, {true, 0, "own"},
    {true, 0.6, "game_ai"}}) do
    local M, c, sent, car, env = adapterEnv("DIRT")
    local values = env.electrics.values
    values.hasABS, values.brake_input = case[1], case[2]
    for i = 1, SETTLE + frames(0.4) do
      car.u = car.u - 3.2 * DT
      values.absActive = i > SETTLE
      M.step("r1", c, {src = case[3]})
    end
    T.eq(#kindsOf(sent, "learn_obs"), case[4] and 0 or 1)
    values.absActive = false
    for _ = 1, frames(L.REARM_S) do M.step("r1", c, {src = case[3]}) end
    local obs = kindsOf(sent, "learn_obs")
    T.eq(#obs, 1)
    T.eq(obs[1].why, "abs")
    T.eq(obs[1].sys, case[4])
    T.eq(#kindsOf(sent, "error"), 0)
  end
end)

T.test("learn: a slide credit carries the onset's acceleration and time (q138)", function()
  local _, out = ownSlide(ramp(10, 20), 2, function()
    return {contact = DIRT, latErr = 0.3, pathLat = 5, tcs = 0.6}
  end, nil, {contact = DIRT})
  local o = first(out, "slide_credit")
  T.ok(o ~= nil, "a credit candidate")
  T.ok(type(o.a0) == "number" and o.a0 > 0, "a0 " .. tostring(o.a0))
  T.near(o.aEvidence, 5, 1e-9)
  T.ok(type(o.t0) == "number" and o.t0 > 0, "t0 " .. tostring(o.t0))
end)

T.test("learn: five one-frame slide onset spikes cannot raise est past the 2.2 m/s^2 history", function()
  local G = require("fearless/grip")
  local s, out, run = L.new(), {}, G.newProbeRun()
  local curve = ownFrame({r = 2.2 / 20, contact = DIRT, pathLat = 3, mu = 0.65, lineK = 0.01})
  local p = {surfaces = {DIRT = {lat = {G.newBin(), {0.15, 0.2, 0.1, 1, 0, 0}}}}}
  G.resetQuiet()
  for _ = 1, 5 do
    feed(s, SETTLE, curve, out)
    feed(s, frames(0.4), function(i)
      local o = {}
      for k, v in pairs(curve) do o[k] = v end
      o.r, o.beta, o.slide = (i == 1 and 12 or 2.2) / 20, rad(5), 0.4
      return o
    end, out)
    feed(s, frames(1.1), ownFrame({r = 0, contact = DIRT, lineK = 0}), out)
  end
  T.eq(count(out, "slide_credit"), 5)
  for _, o in ipairs(out) do
    if o.kind == "slide_credit" then
      T.near(o.a0, 12, 1e-9)
      T.near(o.gate.aEvidence, 2.2, 1e-9)
      G.apply(p, o, {run = run, t = o.t0})
    end
  end
  T.near(p.surfaces.DIRT.lat[2][G.EST], 0.9 * 2.2 / (0.65 * L.GRAVITY), 0.0005)
end)
