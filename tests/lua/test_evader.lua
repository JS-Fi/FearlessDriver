-- fearless/evader: the own driver's evasion state machine without the
-- simulator (docs/v0.3.3-evasion-plan.md 4, 6): synthetic cell probe results,
-- a fake io for the ground probes, and the pure helpers (skips, offRoad,
-- track, atHome, prune).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local EV = require("fearless/evade")
local EVR = require("fearless/evader")
local CN = require("fearless/cons")
local SP = require("fearless/speed")

local abs = math.abs
local HW = 3.5
-- The cases below decide within one frame (every candidate solved in the
-- first); the decision spread over frames (one solve each, the module's
-- default) and the retries have cases of their own (they set it back).
local FRAME_SOLVES = EVR.FRAME_SOLVES
-- (per test, not at require time: the other files' tests, e.g.
-- test_vown_evade, run with the module's default)
local function test(name, fn)
  T.test(name, function()
    EVR.FRAME_SOLVES = 8
    local ok, err = xpcall(fn, debug.traceback)
    EVR.FRAME_SOLVES = FRAME_SOLVES
    if not ok then error(err, 0) end
  end)
end
local CAR = {halfWidth = 0.925, front = 3.7, rear = 0.9} -- fake_car.lua from the rear axle
local A_ROAD, A_SHOULDER, A_BRAKE = 0.7 * 0.6 * 0.95 * 9.81, 0.7 * 0.6 * 0.95 * 0.55 * 9.81, 0.8 * 0.95 * 9.81

-- A straight window along +x (lat > 0 = y < 0), z = 0.
local function road(len)
  local pts = {}
  for x = 0, len, 5 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = HW} end
  local path = P.build(pts)
  path.srcPts = pts
  return path
end

-- ctx.solve (fearless_vown solveCons in the centre mode, its window build
-- opts): the line within the constraints, nil + why when it fails;
-- anchor: vown's continuity anchor (ctxOf: the window 30 m from the car).
local function solve(pts, list, anchor)
  local fn, res = CN.bounds(nil, list, CAR, 0.2)
  local path = P.build(pts, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = fn, anchor = anchor})
  if not (path and path.line and path.line.ok) then return nil, res.why or "solve", res.info end
  path.srcPts = pts
  return path
end

-- ctx.popts: constant limits (the shoulder's lateral grip on a shoulder)
local function popts(shoulder)
  return {aLat = SP.const(shoulder and A_SHOULDER or A_ROAD), aAccel = SP.const(3), aBrake = SP.const(0.6 * A_BRAKE),
    vMax = 50}
end

-- A done cell probe: cells every 0.15 m over +-(HW + 4), occupied in the
-- runs {lo, hi, long}; faces sF..sB (per run when given).
local function probeOf(runs, sF, sB, extra)
  local cells = {}
  for i = 0, math.floor(2 * (HW + 4) / 0.15 + 1e-6) do
    local lat = -(HW + 4) + i * 0.15
    local state = "free"
    for _, r in ipairs(runs) do
      if lat >= r[1] - 1e-9 and lat <= r[2] + 1e-9 then state = "occ" end
    end
    cells[#cells + 1] = {lat = lat, state = state}
  end
  local out = {}
  for _, r in ipairs(runs) do
    out[#out + 1] = {lo = r[1], hi = r[2], sFront = r.sF or sF, sBack = r.sB or sB, long = r.long == true}
  end
  local pb = {state = "done", mapped = true, long = false, own = out[1], cells = cells, runs = out,
    hits = {(runs[1][1] + runs[1][2]) / 2}, sFront = sF, sBack = sB, age = 0.2}
  for k, v in pairs(extra or {}) do pb[k] = v end
  return pb
end

-- Ground probes by key: probing until the test sets res[key].
local function fakeIo()
  local io = {res = {}, order = {}, cancelled = {}, log = {}}
  io.probe = function(key, line, opts)
    io.order[#io.order + 1] = key
    io.opts = io.opts or {}
    io.opts[key] = opts or false
    io.res[key] = {state = "probing"}
    io.lines = io.lines or {}
    io.lines[key] = line
    return true
  end
  io.result = function(key) return io.res[key] end
  io.cancel = function(key)
    io.cancelled[#io.cancelled + 1] = key
    io.res[key] = nil
  end
  io.send = function(f) io.log[#io.log + 1] = f end
  return io
end

local function phases(io)
  local out = {}
  for _, f in ipairs(io.log) do out[#out + 1] = f.phase end
  return table.concat(out, " ")
end

local function ctxOf(win, obs, over)
  local c = {win = win, seq = 1, sCar = 20, v = 15, obs = obs, dt = 1 / 60, car = CAR, aBrake = A_BRAKE}
  for k, v in pairs(over or {}) do c[k] = v end
  c.solve = c.solve or function(pts, list)
    -- on pts' own arc length, like vown's anchorFor (the car on the raw pts)
    local raw = P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
    local s = P.project(raw, c.pose.x, c.pose.y).s
    return solve(pts, list, {path = c.win, untilS = s + 30, fromS = s})
  end
  c.popts = c.popts or popts
  if not c.pose then
    local p = P.pointAt(c.win, c.sCar)
    c.pose = {x = p.x, y = p.y, fx = p.tx, fy = p.ty, rear = CAR.rear}
  end
  return c
end

-- A 0.2 m pole in the road's middle 100 m ahead (window x = s).
local function pole(id)
  return {id = id or 1, d = 76, lat = 0, x = 100.1, y = 0, z = 0.5, probe = probeOf({{-0.1, 0.1}}, 100, 100.2)}
end

-- The frames of a decision once the cells are done: the begin's frame
-- (planBegin solves nothing) and the solves (FRAME_SOLVES = 8 above: all in
-- the next), so the plan is logged when it returns.
local function decide(ev, ctx, io)
  local rec = EVR.step(ev, ctx, io)
  for _ = 1, 20 do
    if not (ev.cur and ev.cur.work) then break end
    rec = EVR.step(ev, ctx, io)
  end
  return rec
end

local function ok(io, key) io.res[key] = {state = "done", ok = true} end
local function bad(io, key, why) io.res[key] = {state = "done", ok = false, reason = why} end

-- Deciding ----------------------------------------------------------------------

test("evader: waits for the cell probe, then ground-probes every feasible candidate in order", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  local done = obs.probe
  obs.probe = {state = "probing"}
  T.eq(EVR.step(ev, ctxOf(win, obs), io), nil)
  T.eq(ev.state, "deciding") T.eq(phases(io), "probe") T.eq(#io.order, 0, "no ground probe before the cells")
  obs.probe = done
  T.eq(decide(ev, ctxOf(win, obs), io), nil)
  T.eq(phases(io), "probe plan")
  T.eq(#io.order, 2, "a candidate on each side of the pole")
  local cands = ev.cur.cands
  T.ok(cands[1].c.off > 0 and cands[2].c.off < 0, "right first (equal distance from the line)")
  local plan = io.log[2]
  T.eq(plan.n, 2) T.eq(plan.attempt, 0) T.eq(plan.side, cands[1].c.side) T.eq(plan.probe_age, 0.2)
  for _, cd in ipairs(cands) do
    T.ok(abs(cd.c.off) >= EV.PAD + CAR.halfWidth + EV.MARGIN - 1e-6, "the car clears the occupied cell: " .. cd.c.off)
    T.ok(not cd.c.shoulder, "on the road")
    T.ok(cd.line[1].x > 20 and cd.line[#cd.line].x < 400, "the probed line lies ahead on the window")
    T.ok(cd.path and cd.t > 0 and cd.cons.side == (cd.c.off > 0 and "right" or "left"), "a solution and its pass time")
    T.eq(io.lines[cd.key], cd.line, "the probed line is the solution's")
  end
end)

test("evader: commits the first candidate in order once its ground probe is ok", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  local k1, k2 = io.order[1], io.order[2]
  ok(io, k2)
  T.eq(EVR.step(ev, ctxOf(win, obs), io), nil, "the second waits while the first probes")
  T.eq(ev.state, "deciding")
  ok(io, k1)
  local rec = EVR.step(ev, ctxOf(win, obs, {sCar = 21}), io)
  T.ok(rec, "committed") T.eq(ev.state, "active") T.eq(ev.rec, rec)
  T.eq(phases(io), "probe plan start")
  T.eq(#io.cancelled, 2, "both ground probes cancelled") T.eq(io.res[k1], nil) T.eq(io.res[k2], nil)
  T.eq(rec.id, 1) T.ok(rec.off > 0) T.eq(rec.side, io.log[3].side)
  T.eq(rec.shoulder, false) T.ok(#rec.footprint >= 1, "the footprint") T.ok(rec.path.n > 10, "the solution")
  T.eq(#rec.list, 1, "one constraint") T.eq(rec.list[1].side, "right")
  T.near(rec.s1.x, 100, 1e-6, "s1 at the obstacle's front face") T.near(rec.s1.y, 0, 1e-6, "on the obstacle")
  T.ok(rec.aNeed < 1, "little braking needed at 15 m/s: " .. rec.aNeed)
  T.eq(EVR.step(ev, ctxOf(win, obs), io), nil, "nothing more while active")
  T.eq(phases(io), "probe plan start")
end)

test("evader: the next candidate when the ground rejects the first; all rejected -> reject (last reason)", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  bad(io, io.order[1], "ditch")
  local rec = EVR.step(ev, ctxOf(win, obs), io)
  T.eq(rec, nil, "the second still probes")
  ok(io, io.order[2])
  rec = EVR.step(ev, ctxOf(win, obs), io)
  T.ok(rec and rec.off < 0, "the left one")

  io, ev = fakeIo(), EVR.new()
  decide(ev, ctxOf(win, obs), io)
  bad(io, io.order[1], "ditch")
  bad(io, io.order[2], "curb")
  T.eq(EVR.step(ev, ctxOf(win, obs), io), nil)
  T.eq(ev.state, "idle") T.eq(phases(io), "probe plan reject")
  T.eq(io.log[3].reason, "curb") T.eq(io.log[3].dropped, nil, "final")
  T.eq(io.log[3].reasons, "R:ditch,L:curb", "every candidate's reason")
  T.eq(ev.handled[1], "rejected")
  EVR.step(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe plan reject", "a rejected obstacle is not decided again")
end)

test("evader: long, unmapped and unseen obstacles and a long run on the way are rejected", function()
  local win = road(400)
  -- unseen: the cells show no run at the radar's hit (own = false)
  for _, case in ipairs({{extra = {long = true}, reason = "long"}, {extra = {mapped = false}, reason = "unmapped"},
    {extra = {own = false}, reason = "unseen"}}) do
    local io, ev = fakeIo(), EVR.new()
    local obs = pole()
    for k, v in pairs(case.extra) do obs.probe[k] = v end
    EVR.step(ev, ctxOf(win, obs), io)
    T.eq(phases(io), "probe reject") T.eq(io.log[2].reason, case.reason) T.eq(#io.order, 0)
  end
  -- a long wall on the right: only the left candidate is probed
  local io, ev = fakeIo(), EVR.new()
  local obs = pole()
  obs.probe = probeOf({{-0.1, 0.1}, {2.6, 3.0, long = true, sF = 95, sB = 120}}, 100, 100.2)
  decide(ev, ctxOf(win, obs), io)
  T.eq(#io.order, 1, "one candidate") T.ok(ev.cur.cands[1].c.off < 0, "the left one")
  -- a wall on both sides
  io, ev = fakeIo(), EVR.new()
  obs.probe = probeOf({{-0.1, 0.1}, {2.6, 3.0, long = true}, {-3.0, -2.6, long = true}}, 100, 100.2)
  decide(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe reject") T.eq(io.log[2].reason, "long_side")
end)

-- 0.3.6 8.5: the length probe's unbounded side (its cells reached the edge
-- of the probed side area) is never passed; plan logs len and steps.
test("evader: a long obstacle's unbounded side is never offered, plan logs len and steps", function()
  local win = road(400)
  local io, ev = fakeIo(), EVR.new()
  local obs = pole()
  obs.probe.runs[1].unboundedR = true
  obs.probe.len, obs.probe.steps = 20, {{}, {}, {}}
  decide(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe plan") T.eq(#io.order, 1, "one candidate")
  T.ok(ev.cur.cands[1].c.off < 0, "the left one (bounded)")
  T.eq(io.log[2].len, 20) T.eq(io.log[2].steps, 3)
  T.ok(io.log[2].reasons and io.log[2].reasons:find("unbounded", 1, true), "why: " .. tostring(io.log[2].reasons))
  -- unbounded on both sides: rejected for good
  io, ev = fakeIo(), EVR.new()
  obs = pole()
  obs.probe.runs[1].unboundedL, obs.probe.runs[1].unboundedR = true, true
  decide(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe reject") T.eq(io.log[2].reason, "unbounded")
  T.eq(ev.handled[obs.id], "rejected")
end)

test("evader: a lost or replaced obstacle drops the decision without rejecting it", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  local k1, k2 = io.order[1], io.order[2]
  EVR.step(ev, ctxOf(win, nil), io)
  T.eq(ev.state, "idle") T.eq(io.log[3].phase, "reject") T.eq(io.log[3].reason, "lost")
  T.eq(io.log[3].dropped, true) T.eq(ev.handled[1], nil, "may come back")
  T.eq(io.res[k1], nil) T.eq(io.res[k2], nil)
  EVR.step(ev, ctxOf(win, obs), io)
  T.eq(ev.state, "deciding") T.eq(io.log[4].phase, "probe", "decided again")
  decide(ev, ctxOf(win, pole(2)), io)
  T.eq(io.log[#io.log - 2].reason, "nearer", "a nearer one replaces it")
  T.eq(ev.cur.id, 2, "and is decided")
end)

test("evader: a result too late for the solution rejects late, then retries quietly at REPLAN_HZ", function()
  local win, io, ev = road(1000), fakeIo(), EVR.new()
  local obs = pole()
  obs.probe = probeOf({{-0.1, 0.1}}, 400, 400.2)
  decide(ev, ctxOf(win, obs, {v = 20}), io)
  T.eq(phases(io), "probe plan")
  -- the car got faster than planned and the braking weaker: the solution's
  -- braking envelope fails at the commitment, and no new one holds; obs.d
  -- far, so that the stop plan can still stop the car (cannotStop false: no
  -- last resort, the retries below fail on the envelope)
  obs.d = 3000
  for key, r in pairs(io.res) do if r.state == "probing" then ok(io, key) end end
  T.eq(EVR.step(ev, ctxOf(win, obs, {sCar = 330, v = 40, aBrake = 0.3}), io), nil, "no commitment")
  T.eq(ev.state, "idle") T.eq(io.log[#io.log].reason, "late") T.eq(io.log[#io.log].attempt, 0)
  T.eq(ev.handled[1], "rejected")
  T.ok(ev.retry and ev.retry.id == 1 and ev.retry.attempt == 1, "a retry is due")
  local n = #io.log
  -- not before 1 / REPLAN_HZ: the frames before it do nothing
  for _ = 1, 4 do EVR.step(ev, ctxOf(win, obs, {sCar = 331, v = 40, aBrake = 0.3}), io) end
  T.eq(ev.state, "idle") T.eq(#io.log, n)
  for _ = 1, 3 do EVR.step(ev, ctxOf(win, obs, {sCar = 332, v = 40, aBrake = 0.3}), io) end
  -- (0.4.3 L2: a retry logs its rejection again only when the reasons change, or after REJECT_LOG_S)
  T.ok(#io.log <= n + 1, "the retries are quiet but for a change: " .. phases(io))
  if #io.log == n + 1 then
    local a, b = io.log[n], io.log[n + 1]
    T.ok(a.reason ~= b.reason or a.reasons ~= b.reasons, "a change: " .. tostring(b.reason) .. " " .. tostring(b.reasons))
  end
  T.ok(ev.retry and ev.retry.attempt >= 2, "and go on")
  -- slower now (the stop plan braked): the retry commits, its plan logged with the start
  local rec
  for _ = 1, 12 do
    rec = rec or EVR.step(ev, ctxOf(win, obs, {sCar = 300, v = 10}), io)
    for key, r in pairs(io.res) do if r.state == "probing" then ok(io, key) end end
  end
  T.ok(rec, "committed on a retry: " .. phases(io) .. " " .. tostring(ev.retry and ev.retry.reason) .. " " .. tostring(ev.state))
  T.ok(phases(io) == "probe plan reject plan start" or phases(io) == "probe plan reject reject plan start", phases(io))
  T.ok(io.log[#io.log].retries >= 2, "the start logs its retries") T.eq(ev.handled[1], nil) T.eq(ev.retry, nil)
  -- the same state at the decision: rejected for the braking envelope
  io, ev = fakeIo(), EVR.new()
  decide(ev, ctxOf(win, obs, {sCar = 330, v = 40, aBrake = 0.3}), io)
  T.eq(phases(io), "probe reject") T.eq(io.log[2].reason, "speed")
  T.ok(io.log[2].reasons and io.log[2].reasons:find("speed"), "every candidate's reason: " .. tostring(io.log[2].reasons))
  -- the same with the obstacle near (the car cannot stop before it): the
  -- pass failing only the envelope is the last resort
  io, ev = fakeIo(), EVR.new()
  obs.d = 60
  decide(ev, ctxOf(win, obs, {sCar = 330, v = 40, aBrake = 0.3}), io)
  T.eq(phases(io), "probe plan") T.eq(io.log[2].last_resort, true)
end)

-- Active --------------------------------------------------------------------------

local function committed()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  ok(io, io.order[1])
  local rec = EVR.step(ev, ctxOf(win, obs), io)
  return win, io, ev, rec
end

test("evader: skips the obstacle being passed (id or footprint) and the passed ones", function()
  local _, io, ev, rec = committed()
  T.eq(EVR.skips(ev, {id = 1, x = 0, y = 0}), true, "by id")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = 0.05}), true, "re-confirmed on the footprint")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = -(0.1 + EVR.SKIP_GAP - 0.05)}), true, "within SKIP_GAP")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = -1.5}), false, "beside it")
  T.eq(EVR.skips(ev, {id = 9, x = 130, y = 0}), false, "further on")
  T.eq(EVR.skips(ev, {id = 9}), false, "no position")
  EVR.finish(ev, ctxOf(road(400), nil), io)
  T.eq(EVR.skips(ev, {id = 1, x = 0, y = 0}), true, "passed")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = 0}), false, "no manoeuvre: only ids")
  T.ok(rec)
end)

-- A commitment at radar clock t (ctx.obs.t): rec.clock.
local function committedAt(t)
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  obs.t = t
  decide(ev, ctxOf(win, obs), io)
  ok(io, io.order[1])
  local rec = EVR.step(ev, ctxOf(win, obs), io)
  return win, io, ev, rec
end

test("evader: skipsHit drops radar hits on the passed footprint only, while active", function()
  local ev0 = EVR.new()
  T.eq(EVR.skipsHit(ev0, {x = 100.1, y = 0}), false, "no manoeuvre: every hit counts")
  local win, io, ev, rec = committedAt(5)
  T.ok(rec, "committed")
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = 0}), true, "on the footprint")
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = 0.1 + EVR.SKIP_GAP - 0.05}), true, "within SKIP_GAP")
  -- the second pole of the field case: at the same s, 1.825 m beside the passed one
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = -1.825}), false, "beside it at the same s")
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = 1.825}), false, "on the other side")
  T.eq(EVR.skipsHit(ev, {x = 130, y = 0}), false, "further on")
  T.eq(EVR.skipsHit(ev, {x = 0 / 0, y = 0}), false, "no position")
  EVR.finish(ev, ctxOf(win, nil), io)
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = 0}), false, "after the manoeuvre")
end)

test("evader: skips keeps a cluster hit after the commitment (another obstacle at the same s)", function()
  local _, _, ev, rec = committedAt(5)
  T.eq(rec.clock, 5, "the radar clock at the commitment")
  T.eq(EVR.skips(ev, {id = 1, x = 100.1, y = 0, last = 5}), true, "the passed id, last hit at the commitment")
  T.eq(EVR.skips(ev, {id = 1, x = 100.1, y = 0, last = 4}), true, "the passed id, older hit")
  T.eq(EVR.skips(ev, {id = 1, x = 100.1, y = -1.825, last = 5.1}), false,
    "the passed id with a hit off the footprint: another obstacle")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = 0, last = 5.1}), false, "a new id hit later: not skipped either")
  T.eq(EVR.skips(ev, {id = 9, x = 100.1, y = 0, last = 4.9}), true, "on the footprint, older hit")
  T.eq(EVR.skips(ev, {id = 1, x = 100.1, y = 0}), true, "no last: by id as before")
  -- no clock at the commitment: unchanged (by id or footprint)
  local _, _, ev2 = committedAt(nil)
  T.eq(EVR.skips(ev2, {id = 1, x = 0, y = 0, last = 99}), true, "no clock: by id")
  T.eq(EVR.skips(ev2, {id = 9, x = 100.1, y = 0, last = 99}), true, "no clock: by footprint")
  T.eq(EVR.skips(ev2, {id = 9, x = 100.1, y = -1.5, last = 99}), false, "no clock: beside it")
end)

test("evader: the footprint is frozen at plan time; a window with another start does not move it", function()
  local winA, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(winA, obs), io)
  local planned = ev.cur.cands[1].cons.footprint
  T.ok(planned and #planned >= 1, "the candidate carries its footprint")
  -- window B: the same road, starting 120 m earlier (s on B = x + 120)
  local pts = {}
  for x = -120, 400, 5 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = HW} end
  local winB = P.build(pts)
  winB.srcPts = pts
  ok(io, io.order[1])
  local obsB = pole()
  local rec = EVR.step(ev, ctxOf(winB, obsB, {sCar = 140, seq = 2}), io)
  T.ok(rec, "committed on window B: " .. phases(io))
  T.eq(#rec.footprint, #planned)
  for i, f in ipairs(rec.footprint) do
    for k = 1, 4 do
      T.near(f[k].x, planned[i][k].x, 1e-9, "x of corner " .. k)
      T.near(f[k].y, planned[i][k].y, 1e-9, "y of corner " .. k)
    end
  end
  T.ok(rec.footprint[1][1].x > 99 and rec.footprint[1][1].x < 101, "at the pole: " .. rec.footprint[1][1].x)
  T.eq(EVR.skipsHit(ev, {x = 100.1, y = 0}), true, "the pole's hits are dropped")
  T.eq(EVR.skipsHit(ev, {x = -19.9, y = 0}), false, "nothing hidden 120 m away")
end)

test("evader: offRoad widens the corridor by the shoulder the line takes", function()
  T.eq(EVR.offRoad(5.4, 3.5, 0, 2), false) T.eq(EVR.offRoad(5.6, 3.5, 0, 2), true)
  T.eq(EVR.offRoad(-5.6, 3.5, 0, 2), true)
  T.eq(EVR.offRoad(6.9, 3.5, 5, 2), false, "1.5 m of right shoulder") T.eq(EVR.offRoad(7.1, 3.5, 5, 2), true)
  T.eq(EVR.offRoad(-5.6, 3.5, 5, 2), true, "the other side stays")
  T.eq(EVR.offRoad(-6.4, 3.5, -4.5, 2), false, "left shoulder") T.eq(EVR.offRoad(-6.6, 3.5, -4.5, 2), true)
  T.eq(EVR.offRoad(5.4, 3.5, 2, 2), false, "an offset on the road adds nothing")
  T.eq(EVR.offRoad(5.6, 3.5, 2, 2), true)
end)

test("evader: track and finish (the done log)", function()
  local win, io, ev, rec = committed()
  local q = EV.corners(90, -rec.off, 1, 0, CAR.front, CAR.rear, CAR.halfWidth)
  EVR.track(rec, q, 0.2)
  EVR.track(rec, EV.corners(100, -rec.off, 1, 0, CAR.front, CAR.rear, CAR.halfWidth), -0.4)
  EVR.track(rec, q, 0 / 0)
  local gap = rec.off - CAR.halfWidth - 0.1
  T.near(rec.minClear, gap, 0.02, "the car's side to the pole") T.near(rec.maxErr, 0.4, 1e-9)
  EVR.finish(ev, ctxOf(win, nil, {seq = 4}), io)
  local done = io.log[#io.log]
  T.eq(done.phase, "done") T.eq(done.id, 1) T.eq(done.win, 4) T.near(done.min_clear, gap, 0.02)
  T.near(done.max_track_err, 0.4, 1e-9) T.eq(ev.state, "idle") T.eq(ev.rec, nil) T.eq(ev.handled[1], "passed")
  EVR.step(ev, ctxOf(win, pole()), io)
  T.eq(io.log[#io.log].phase, "done", "a passed obstacle is not decided again")
end)

test("evader: atHome within nlo/nhi + RETURN_TOL at the car, interpolated; no bounds count as home", function()
  local path = {pts = {{s = 0, dev = 1, nlo = -0.5, nhi = 0.5}, {s = 10, dev = 0, nlo = -0.5, nhi = 0.5}}}
  T.eq(EVR.atHome(path, {i = 1, s = 0}), false, "1 m out")
  T.eq(EVR.atHome(path, {i = 1, s = 3}), false, "0.2 m beyond nhi")
  T.eq(EVR.atHome(path, {i = 1, s = 4.5}), true, "0.05 m beyond nhi: within RETURN_TOL")
  T.eq(EVR.atHome(path, {i = 1, s = 8}), true, "inside")
  path.pts[1].dev, path.pts[2].dev = -1, -1
  T.eq(EVR.atHome(path, {i = 1, s = 5}), false, "out on the left")
  T.eq(EVR.atHome({pts = {{s = 0, dev = 3}, {s = 10, dev = 3}}}, {i = 1, s = 5}), true, "no line mode bounds")
  T.eq(EVR.atHome(nil, nil), true, "no path")
end)

test("evader: prune turns a passed constraint returning (done), drops it once home (returned)", function()
  local _, io, ev, rec = committed()
  local c = rec.list[1]
  local n = #io.log
  local function ctx(x, home)
    return {seq = 5, t = 10 + x / 20, car = CAR, path = rec.path, home = home,
      pose = {x = x, y = -rec.off, fx = 1, fy = 0, rear = CAR.rear}}
  end
  T.deepEq({EVR.prune(ev, ctx(90, true), io)}, {false, false}, "not passed yet")
  T.eq(#io.log, n, "nothing logged")
  T.deepEq({EVR.prune(ev, ctx(110, false), io)}, {false, true}, "passed, still out")
  T.eq(io.log[#io.log].phase, "done", "done at the pass") T.eq(io.log[#io.log].id, c.id)
  T.eq(c.returning, true, "returning") T.ok(type(c.retEnd) == "table", "the corridor's end kept")
  T.eq(ev.handled[c.id], "passed") T.eq(ev.rec, rec, "the record lasts")
  T.deepEq({EVR.prune(ev, ctx(115, false), io)}, {false, false}, "still out: no change")
  T.eq(#io.log, n + 1, "done logged once")
  T.deepEq({EVR.prune(ev, ctx(120, true), io)}, {true, true}, "back within the bounds: ended")
  T.eq(io.log[#io.log].phase, "returned") T.near(io.log[#io.log].t_return, 0.5, 1e-9, "t_return")
  T.eq(ev.rec, nil) T.eq(ev.state, "idle")
  -- a pass already within the bounds ends at once
  local _, io2, ev2 = committed()
  T.deepEq({EVR.prune(ev2, ctx(110, true), io2)}, {true, true}, "passed and home")
  T.eq(phases(io2):sub(-13), "done returned")
end)

test("evader: abort rejects the committed obstacle", function()
  local win, io, ev = committed()
  EVR.abort(ev, ctxOf(win, nil), io, "stitch")
  T.eq(ev.state, "idle") T.eq(ev.rec, nil) T.eq(ev.handled[1], "rejected")
  T.eq(io.log[#io.log].phase, "reject") T.eq(io.log[#io.log].reason, "stitch")
  EVR.abort(ev, ctxOf(win, nil), io, "stitch")
  T.eq(io.log[#io.log - 1].phase, "start", "nothing to abort twice")
end)

test("evader: one candidate solved per frame by default; the frame and total times logged", function()
  EVR.FRAME_SOLVES = FRAME_SOLVES
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  EVR.step(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe", "the begin's frame solves nothing")
  T.ok(ev.cur.work and ev.cur.work.i == 0, "nothing solved yet")
  EVR.step(ev, ctxOf(win, obs, {sCar = 20.2}), io)
  T.eq(phases(io), "probe", "the first candidate solved, the second next frame")
  T.eq(ev.cur.work.i, 1, "one solve in this frame")
  T.eq(#io.order, 0, "no ground probe before every candidate is timed")
  EVR.step(ev, ctxOf(win, obs, {sCar = 20.4}), io)
  EVR.FRAME_SOLVES = 8
  T.eq(phases(io), "probe plan") T.eq(#io.order, 2)
  local plan = io.log[2]
  T.ok(plan.path_ms > 0 and plan.frame_ms > 0 and plan.frame_ms <= plan.path_ms + 1e-9, "path_ms, frame_ms")
end)

test("evader: a retry reuses the ground probe's result for the same line within PROBE_REUSE", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  bad(io, io.order[1], "ditch")
  bad(io, io.order[2], "curb")
  EVR.step(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe plan reject") T.eq(#ev.retry.cache, 2, "both results kept")
  local probes = #io.order
  -- the same state 0.1 s later: the same lines, no new ground probe, rejected again
  for _ = 1, 8 do EVR.step(ev, ctxOf(win, obs), io) end
  T.ok(ev.retry and ev.retry.attempt >= 2, "retried")
  T.eq(#io.order, probes, "no new probe for the same lines")
  T.eq(phases(io), "probe plan reject", "quiet")
  -- unmapped cells are final: no retry
  io, ev = fakeIo(), EVR.new()
  obs = pole()
  obs.probe.mapped = false
  EVR.step(ev, ctxOf(win, obs), io)
  T.eq(ev.retry, nil, "no retry for a final reason")
end)

test("evader: holds (DECIDE_HOLD) while a decision is open and the car stands still", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  T.eq(EVR.holds(ev), false, "nothing open")
  local still = ctxOf(win, obs, {v = 0, dt = 0.5})
  EVR.step(ev, still, io)
  T.eq(ev.state, "deciding") T.eq(EVR.holds(ev), true, "deciding, still for 0.5 s")
  for _ = 1, 4 do EVR.step(ev, still, io) end
  T.eq(EVR.holds(ev), true, "2.5 s")
  EVR.step(ev, still, io)
  T.eq(EVR.holds(ev), false, "3 s: the run may park")
  EVR.step(ev, ctxOf(win, nil, {v = 0}), io)
  T.eq(EVR.holds(ev), false, "no obstacle ahead: nothing open")
end)

-- 0.3.6 review finding 1: a rebuilt window (fearless_vown consWindow) may
-- leave the line mode's bounds only on the ground-probed line itself, not
-- merely before the probe's end: the same line 2 m sideways (validate sees
-- only the nominal road and the obstacle) is not covered.
test("evader: probeCovers needs the line off the bounds on the probed line, not only before its end", function()
  local _, _, _, rec = committed()
  T.ok(EVR.lastOutside(rec.path), "the solution leaves the line mode's bounds")
  T.eq(EVR.probeCovers(rec, rec.path), true, "the probed solution itself")
  -- the same path moved dy sideways (its samples' arc length and bounds kept)
  local function shifted(dy)
    local pts = {}
    for i, p in ipairs(rec.path.pts) do
      local q = {}
      for k, v in pairs(p) do q[k] = v end
      q.y = p.y + dy
      pts[i] = q
    end
    local path = {}
    for k, v in pairs(rec.path) do path[k] = v end
    path.pts = pts
    return path
  end
  T.eq(EVR.probeCovers(rec, shifted(0.1)), true, "0.1 m off: within PROBE_REUSE")
  T.eq(EVR.probeCovers(rec, shifted(2)), false, "2 m off: its stretch off the bounds was never probed")
  T.eq(EVR.probeCovers(rec, shifted(-2)), false, "2 m off on the other side")
  T.ok(rec.probeLine and #rec.probeLine >= 2, "the commitment keeps the probed line")
  T.eq(EVR.probeCovers({probeEnd = rec.probeEnd}, rec.path), false, "no probed line: not covered")
end)

-- 0.4.0 10.4: the acceptance hook and the retry obstacles ---------------------------------

test("evader: ctx.accept refusing the first candidate commits the next; refusing all -> reject, a retry", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  local calls = {}
  local function accept(cons, sol, po)
    calls[#calls + 1] = {cons = cons, sol = sol, po = po}
    if cons.side == "right" then return false, "oncoming" end
    return true
  end
  decide(ev, ctxOf(win, obs, {accept = accept}), io)
  ok(io, io.order[1]) ok(io, io.order[2])
  local rec = EVR.step(ev, ctxOf(win, obs, {accept = accept}), io)
  T.ok(rec, "committed: " .. phases(io)) T.ok(rec.off < 0, "on the left (the right refused)")
  T.eq(#calls, 2, "asked for both in order") T.eq(calls[1].cons.side, "right")
  local sol = calls[2].sol
  T.ok(sol.path and sol.prof and sol.prof.v and #sol.prof.v == sol.path.n, "the solution and its profile")
  T.ok(sol.s > 19 and sol.s < 21 and sol.v == 15, "from the car now") T.ok(type(calls[2].po.aLat) == "function", "popts")
  T.ok(sol.list[#sol.list] == calls[2].cons and sol.c.off < 0 and #sol.line >= 2, "list, candidate, line")
  T.eq(phases(io), "probe plan start")
  -- every candidate refused: no commitment, the 0.3.6 retry (a vobstacle id: handled meanwhile)
  io, ev = fakeIo(), EVR.new()
  local never = function() return false, "sight" end
  decide(ev, ctxOf(win, obs, {accept = never}), io)
  ok(io, io.order[1]) ok(io, io.order[2])
  T.eq(EVR.step(ev, ctxOf(win, obs, {accept = never}), io), nil, "not committed")
  T.eq(ev.rec, nil) T.eq(phases(io), "probe plan reject")
  T.eq(io.log[3].reason, "sight", "the refusal's reason") T.eq(io.log[3].reasons, "R:sight,L:sight", "both")
  T.ok(ev.retry and ev.retry.id == 1 and ev.retry.attempt == 1, "retried")
  -- without accept nothing changes (the cases above); a nil why reads "accept"
  io, ev = fakeIo(), EVR.new()
  local mute = function() return false end
  decide(ev, ctxOf(win, obs, {accept = mute}), io)
  ok(io, io.order[1]) ok(io, io.order[2])
  EVR.step(ev, ctxOf(win, obs, {accept = mute}), io)
  T.eq(io.log[3].reason, "accept", "the default reason")
end)

test("evader: a retry obstacle (obs.retry) is never final: no_gap and unmapped retry at RETRY_HZ, then commit", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local blocked = probeOf({{-HW - 4, HW + 4}}, 100, 104)
  local obs = {id = "veh:3", d = 76, lat = 0, x = 102, y = 0, z = 0, retry = true, probe = blocked}
  local dt = 1 / 60
  decide(ev, ctxOf(win, obs, {dt = dt}), io)
  T.eq(phases(io), "probe reject") T.eq(io.log[2].reason, "no_gap") T.eq(io.log[2].retry, true, "logged as a retry")
  T.eq(ev.handled["veh:3"], nil, "not rejected for good") T.eq(ev.retry, nil, "not the 0.3.6 retry")
  local rr = ev.retries["veh:3"]
  T.ok(rr and rr.attempt == 1, "its retry")
  EVR.step(ev, ctxOf(win, obs, {dt = dt, v = 0}), io)
  T.eq(EVR.holds(ev), true, "the decision counts as open while its retry is pending")
  -- no new attempt before 1 / RETRY_HZ
  for _ = 1, math.floor(0.4 / dt) do EVR.step(ev, ctxOf(win, obs, {dt = dt}), io) end
  T.eq(ev.retries["veh:3"].attempt, 1, "none within 0.4 s")
  for _ = 1, math.floor(0.2 / dt) do EVR.step(ev, ctxOf(win, obs, {dt = dt}), io) end
  T.ok(ev.retries["veh:3"].attempt >= 2, "the next at 0.5 s: " .. ev.retries["veh:3"].attempt)
  T.eq(phases(io), "probe reject", "quiet")
  -- unmapped (FINAL for a radar obstacle) retries as well
  obs.probe = probeOf({{-HW - 4, HW + 4}}, 100, 104, {mapped = false})
  for _ = 1, math.floor(0.6 / dt) do EVR.step(ev, ctxOf(win, obs, {dt = dt}), io) end
  T.eq(ev.handled["veh:3"], nil, "unmapped: still not final") T.ok(ev.retries["veh:3"].reason == "unmapped")
  -- the way clears (the car beside it left): the next retry plans and commits
  obs.probe = probeOf({{2.0, 3.5}}, 100, 104)
  local rec
  for _ = 1, math.floor(1 / dt) do
    rec = EVR.step(ev, ctxOf(win, obs, {dt = dt}), io)
    for _, k in ipairs(io.order) do if io.res[k] and io.res[k].state == "probing" then ok(io, k) end end
    if rec then break end
  end
  T.ok(rec and rec.id == "veh:3", "committed on a retry: " .. phases(io))
  T.eq(rec.list[1].id, "veh:3", "the constraint's id") T.eq(ev.retries["veh:3"], nil, "its retry gone")
  T.ok(rec.off <= 1e-9 and rec.list[1].side == "left", "left of the run on the right: " .. rec.off)
end)

test("evader: abort with retry decides the obstacle again (a reservation lost), without it rejects", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole("veh:5")
  obs.retry = true
  decide(ev, ctxOf(win, obs), io)
  ok(io, io.order[1]) ok(io, io.order[2])
  T.ok(EVR.step(ev, ctxOf(win, obs), io), "committed")
  EVR.abort(ev, ctxOf(win, obs), io, "oncoming", true)
  T.eq(ev.rec, nil) T.eq(ev.state, "idle") T.eq(ev.handled["veh:5"], nil, "not rejected")
  T.eq(io.log[#io.log].phase, "reject") T.eq(io.log[#io.log].retry, true)
  T.ok(ev.retries["veh:5"], "a retry pending")
  local n = #io.log
  for _ = 1, 40 do EVR.step(ev, ctxOf(win, obs), io) end
  T.ok(ev.cur and ev.cur.attempt >= 1 or ev.retries["veh:5"].attempt >= 2, "decided again")
  T.eq(#io.log, n, "quietly")
  -- the 0.3.6 abort (no retry): rejected for good
  io, ev = fakeIo(), EVR.new()
  obs = pole()
  decide(ev, ctxOf(win, obs), io)
  ok(io, io.order[1]) ok(io, io.order[2])
  EVR.step(ev, ctxOf(win, obs), io)
  EVR.abort(ev, ctxOf(win, obs), io, "window")
  T.eq(ev.handled[1], "rejected") T.eq(io.log[#io.log].retry, nil)
end)

test("evader: a parked car's synthetic probe (fearless/parked) decides and commits like a radar obstacle", function()
  local TR = require("fearless/traffic")
  local PK = require("fearless/parked")
  local STY = require("fearless/style")
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local centre = {}
  for _, p in ipairs(win.srcPts) do centre[#centre + 1] = {x = p.x, y = p.y, z = 0, hw = HW, lf = 1, lb = 1} end
  local S = TR.new(STY.fearless)
  TR.track(S, {{id = 42, pos = {x = 102, y = -2.4, z = 0}, vel = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
    len = 4.5, wid = 1.9, parked = true}}, 0)
  TR.project(S, centre, {x = 21.4, y = 0, z = 0, halfLen = 2.3})
  TR.classify(S)
  local obs = PK.probe(S, win, {s = 20, front = CAR.front}, {now = 0})
  T.ok(obs and obs.id == "veh:42", "the probe")
  decide(ev, ctxOf(win, obs), io)
  T.eq(phases(io), "probe plan")
  T.eq(#io.order, 1, "one candidate: the left of the parked car")
  ok(io, io.order[1])
  local rec = EVR.step(ev, ctxOf(win, obs), io)
  T.ok(rec, "committed: " .. phases(io))
  T.eq(rec.id, "veh:42") T.eq(rec.list[1].side, "left") T.ok(rec.off < 0, "on the left")
  T.ok(EVR.skips(ev, {id = "veh:42"}), "the radar's skip by id (for parked.probe opts.skip)")
end)

-- A ctx whose road candidates fail "empty" (the road is too narrow), a shoulder candidate solving as usual.
local function narrowCtx(win, obs, over)
  local c = ctxOf(win, obs, over)
  local inner = c.solve
  c.solve = function(pts, list)
    local last = list[#list]
    if last and not last.shoulder then return nil, "empty" end
    return inner(pts, list)
  end
  return c
end

test("evader: a road candidate failing empty is also tried as a shoulder candidate, which commits", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, narrowCtx(win, obs), io)
  T.ok(ev.cur and ev.cur.why, "a decision")
  local w = table.concat(ev.cur.why, ",")
  T.ok(w:find("empty", 1, true), "the road candidates failed: " .. w)
  T.ok(#io.order >= 1, "a shoulder candidate is ground-probed: " .. phases(io))
  for _, k in ipairs(io.order) do ok(io, k) end
  local rec = EVR.step(ev, narrowCtx(win, obs), io)
  T.ok(rec, "committed: " .. phases(io))
  T.eq(rec.shoulder, true, "a shoulder pass")
  T.ok(rec.list[#rec.list].shoulder, "its constraint a shoulder one")
end)

test("evader: ctx.squeeze gives a squeeze candidate for a gap narrower than 2 * (half + 0.6)", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  -- the road's right 2.3 m free beside the car-wide gap: occupied -4.5 .. 1.0 and -4.5 .. -4.5 only on the left;
  -- the gap right of 1.0 up to the edge 3.5 is 2.5 m, below 2 * (0.925 + 0.6) = 3.05
  local obs = {id = 1, d = 76, lat = -1, x = 100.1, y = 1, z = 0.5, probe = probeOf({{-HW - 4, 1.0}}, 100, 105)}
  local function ctx() return ctxOf(win, obs, {squeeze = {gap = 0.25, v = 3}}) end
  decide(ev, ctx(), io)
  local sq
  for _, cd in ipairs(ev.cur.cands or {}) do
    if cd.c.squeeze then sq = cd end
  end
  T.ok(sq, "a squeeze candidate: " .. tostring(ev.cur.why and table.concat(ev.cur.why, ",")) .. " " .. phases(io))
  T.near(sq.cons.margin, 0.25, 1e-9, "its constraint's margin")
  T.ok(sq.cons.vCap and sq.cons.vCap <= 3 + 1e-9, "and speed cap")
end)

-- A ctx (ctx.squeeze on) whose candidates fail by kind: fails[side .. ("s" shoulder) .. ("q" squeeze)] = why.
local function kindCtx(win, obs, fails, accept)
  local c = ctxOf(win, obs, {squeeze = {gap = 0.25, v = 3}, accept = accept})
  local inner = c.solve
  c.solve = function(pts, list)
    local last = list[#list]
    local k = last and (last.side .. (last.shoulder and "s" or "") .. (last.vCap and "q" or ""))
    if k and fails[k] then return nil, fails[k] end
    return inner(pts, list)
  end
  return c
end

-- Decides with kindCtx, every ground probe accepted; returns the record and the decision's reasons.
local function kindDecide(fails, accept)
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, kindCtx(win, obs, fails, accept), io)
  for _, k in ipairs(io.order) do ok(io, k) end
  local rec = EVR.step(ev, kindCtx(win, obs, fails, accept), io)
  local start, reject
  for _, f in ipairs(io.log) do
    if f.phase == "start" then start = f elseif f.phase == "reject" then reject = f end
  end
  return rec, start, reject, io
end

test("evader: a shoulder squeeze waits (road_wait) while a road candidate is refused for a transient reason", function()
  -- the left road pass solves and is refused for its sight; the right side only over the shoulder at squeezeV
  local leftSight = function(cons) if cons.side == "left" and not cons.shoulder then return false, "sight" end
    return true end
  local onlyRsq = {right = "empty", rightq = "empty", rights = "empty"}
  local rec, _, reject, io = kindDecide(onlyRsq, leftSight)
  T.eq(rec, nil, "no commitment: " .. phases(io))
  T.ok(reject and reject.reasons and reject.reasons:find("Rsq:road_wait", 1, true),
    "the squeeze over the shoulder waits for the road: " .. tostring(reject and reject.reasons))
  T.ok(reject.reasons:find("L:sight", 1, true), "the road's refusal")
  -- a shoulder pass at its full margin is accepted on its own
  local rec2, start2 = kindDecide({right = "empty", rightq = "empty"}, leftSight)
  T.ok(rec2 and rec2.shoulder == true and rec2.off > 0, "the right shoulder pass committed")
  T.ok(start2 and not start2.squeeze, "not a squeeze")
  -- a road candidate refused for a lasting reason ("blocked") does not hold the squeeze
  local leftBlocked = function(cons) if cons.side == "left" and not cons.shoulder then return false, "blocked" end
    return true end
  local rec3, start3 = kindDecide(onlyRsq, leftBlocked)
  T.ok(rec3 and rec3.shoulder == true and start3 and start3.squeeze == true, "the squeeze over the shoulder: "
    .. tostring(start3 and start3.reasons))
  -- a road candidate failing "empty" (no room) does not hold it either
  local rec4, start4 = kindDecide({right = "empty", rightq = "empty", rights = "empty", left = "empty",
    leftq = "empty", lefts = "empty", leftsq = "empty"}, function() return true end)
  T.ok(rec4 and rec4.shoulder == true and rec4.off > 0 and start4 and start4.squeeze == true,
    "the right squeeze over the shoulder committed: " .. tostring(start4 and start4.reasons))
end)

test("evader: an empty rejection logs the failing sample, its bounds, the bad side and the road's half-widths", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  -- (0.4.7 pass-047 1: an overtake's lead route offset and the path's dev at sIn)
  obs.leadD, obs.devIn = 1.38, 0.6
  local q = win.pts[10]
  local function ctx()
    local c = ctxOf(win, obs)
    c.solve = function() return nil, "empty", {i = 7, s = 123.456, lo = -0.75, hi = -1.84, hw = 1.2, bad = "L",
      badS = 120, x = q.x, y = q.y, faceHi = 0.08, gapHi = 1.56} end
    return c
  end
  decide(ev, ctx(), io)
  for _ = 1, 20 do
    for _, k in ipairs(io.order) do ok(io, k) end
    EVR.step(ev, ctx(), io)
  end
  local reject
  for _, f in ipairs(io.log) do if f.phase == "reject" then reject = f end end
  T.ok(reject, "rejected: " .. phases(io))
  T.ok(reject.reasons and reject.reasons:find("empty", 1, true), "empty: " .. tostring(reject.reasons))
  T.eq(reject.empty_i, 7, "the failing sample") T.near(reject.empty_s, 123.46, 1e-9, "its s")
  T.near(reject.empty_lo, -0.75, 1e-9, "lo") T.near(reject.empty_hi, -1.84, 1e-9, "hi")
  T.eq(reject.empty_bad, "L", "the bad side") T.near(reject.empty_bad_s, 120, 1e-9, "where")
  T.near(reject.empty_hw, 1.2, 1e-9, "hw there")
  T.ok(reject.hw_l and reject.hw_r and reject.hw_l > 0 and reject.hw_r > 0, "the road's half-widths at the obstacle")
  T.ok(reject.empty_cand, "the candidate")
  T.near(reject.empty_fh, 0.08, 1e-9, "the cut face that set hi") T.near(reject.empty_gh, 1.56, 1e-9, "its gap")
  T.eq(reject.empty_fl, nil, "lo a corridor bound") T.eq(reject.empty_gl, nil, "")
  T.near(reject.empty_dev, q.dev or 0, 1e-2, "the path's dev at the sample")
  T.near(reject.empty_ld, 1.38, 1e-9, "the lead's d") T.near(reject.empty_din, 0.6, 1e-9, "dev at sIn")
end)

test("evader: road_wait holds across frames while a later road candidate is still probing", function()
  -- frame 1: L (road) is refused for its sight, Rq (road squeeze) still probing; frame 2: Rq fails "ditch"
  -- -> the squeeze over the shoulder (Rsq) still waits for the road (Codex re-review 0.4.3)
  local leftSight = function(cons) if cons.side == "left" and not cons.shoulder then return false, "sight" end
    return true end
  local fails = {right = "empty", rights = "empty", leftq = "empty", lefts = "empty", leftsq = "empty"}
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, kindCtx(win, obs, fails, leftSight), io)
  local cands = ev.cur and ev.cur.cands
  T.ok(cands, "candidates planned: " .. phases(io))
  local byKind = {}
  for i, cd in ipairs(cands) do
    local cn = cd.cons
    local k = (cn.side == "left" and "L" or "R") .. (cn.shoulder and "s" or "") .. (cn.vCap and "q" or "")
    byKind[k] = {cd = cd, i = i}
  end
  local L, Rq, Rsq = byKind.L, byKind.Rq, byKind.Rsq
  local kinds = {}
  for k, v in pairs(byKind) do kinds[#kinds + 1] = v.i .. k end
  table.sort(kinds)
  T.ok(L and Rq and Rsq, "the candidates L, Rq, Rsq: " .. table.concat(kinds, " "))
  T.ok(L.i < Rq.i and Rq.i < Rsq.i, "in the order L, Rq, Rsq")
  ok(io, L.cd.key)
  ok(io, Rsq.cd.key)
  T.eq(EVR.step(ev, kindCtx(win, obs, fails, leftSight), io), nil, "frame 1: Rq still probing")
  T.ok(L.cd.rejected, "L refused in frame 1")
  bad(io, Rq.cd.key, "ditch")
  local rec = EVR.step(ev, kindCtx(win, obs, fails, leftSight), io)
  T.eq(rec, nil, "no crawl over the shoulder: " .. phases(io))
  local reject
  for _, f in ipairs(io.log) do if f.phase == "reject" then reject = f end end
  T.ok(reject and reject.reasons and reject.reasons:find("Rsq:road_wait", 1, true),
    "the shoulder squeeze waits for the road: " .. tostring(reject and reject.reasons))
end)

test("evader: a quiet retry's reject log repeats when the reasons change and after REJECT_LOG_S, not in between", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  -- driven through a retrying obstacle that fails the same way every time
  do
    local obs = pole()
    local function frame(at, over)
      ev.clock = at
      local before = #io.log
      EVR.step(ev, ctxOf(win, obs, over), io)
      for _ = 1, 20 do
        if not (ev.cur and ev.cur.work) then break end
        EVR.step(ev, ctxOf(win, obs, over), io)
      end
      return #io.log - before
    end
    local function rejects()
      local n = 0
      for _, f in ipairs(io.log) do if f.phase == "reject" then n = n + 1 end end
      return n
    end
    local fail = function() return nil, "empty" end
    obs.retry = true
    local over = {solve = fail}
    local t = 0
    frame(t, over)
    local n1 = rejects()
    T.ok(n1 >= 1, "the first rejection is logged: " .. phases(io))
    for i = 1, 8 do t = t + 1; frame(t, over) end
    T.eq(rejects(), n1, "quiet while unchanged for 8 s")
    t = t + 3; frame(t, over)
    T.ok(rejects() > n1, "logged again after REJECT_LOG_S: " .. phases(io))
    local n2 = rejects()
    t = t + 1; frame(t, {solve = function() return nil, "anchor" end})
    T.ok(rejects() > n2, "logged again when the reasons change: " .. phases(io))
  end
end)

-- 0.4.4 P1a: a solution whose corner leaves the road's allowance (validate
-- "edge") gets its squeeze twin too (the squeeze's smaller margin, a smaller
-- sidestep); a reject after one logs validate's failing s, lat, allow.
local function edgeDecide(squeezeEdge)
  local real = CN.validate
  local seen = {}
  CN.validate = function(path, list, car, opts)
    local last = list[#list]
    local sq = last and last.vCap ~= nil
    seen[#seen + 1] = sq and "q" or "-"
    if not sq or squeezeEdge then return false, "edge", {id = last and last.id, s = 12.345, lat = -2.1, allow = 1.95} end
    return real(path, list, car, opts)
  end
  local okRun, rec, start, reject = pcall(kindDecide, {})
  CN.validate = real
  if not okRun then error(rec, 0) end
  return rec, start, reject, table.concat(seen)
end

test("evader: a validate edge failure adds the squeeze twin, which is tried and committed (0.4.4 P1a)", function()
  local rec, start, reject, seen = edgeDecide(false)
  T.ok(seen:find("q", 1, true) ~= nil, "a squeeze solution validated: " .. seen)
  T.ok(rec ~= nil, "committed: " .. tostring(reject and reject.reasons))
  T.ok(start and start.squeeze == true, "the squeeze twin: " .. tostring(start and start.reasons))
end)

test("evader: the squeeze twin failing edge too -> the reject logs the edge's s, lat and allow (0.4.4 P1a)", function()
  local rec, _, reject, seen = edgeDecide(true)
  T.ok(seen:find("q", 1, true) ~= nil, "the squeeze twin tried: " .. seen)
  T.eq(rec, nil, "no commitment")
  T.ok(reject ~= nil, "a reject")
  T.eq(reject and reject.reason, "edge", "for the edge")
  T.eq(reject and reject.edge_s, 12.35, "its s")
  T.eq(reject and reject.edge_lat, -2.1, "its lat")
  T.eq(reject and reject.edge_allow, 1.95, "its allowance")
end)

-- 0.4.8 fix M (log): a ground probe rejected for its height (or step /
-- slope) gives the reject event its failing sample: height_s, height_dz,
-- height_k, height_d, height_zref and line_len.
test("evader: a ground probe's height reject logs its failing sample (0.4.8 fix M)", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, ctxOf(win, obs), io)
  T.ok(#io.order >= 1, "ground probes: " .. phases(io))
  for _, k in ipairs(io.order) do
    io.res[k] = {state = "done", ok = false, reason = "height",
      at = {s = 31.234, k = 3, dz = 0.456, d = 0.456, zRef = 12.301, len = 88.876}}
  end
  T.eq(EVR.step(ev, ctxOf(win, obs), io), nil, "no commitment")
  local reject
  for _, f in ipairs(io.log) do if f.phase == "reject" then reject = f end end
  T.ok(reject ~= nil, "a reject: " .. phases(io))
  T.eq(reject and reject.reason, "height")
  T.eq(reject and reject.height_s, 31.23, "its s") T.eq(reject and reject.height_k, 3, "its ray")
  T.eq(reject and reject.height_dz, 0.46, "its dz") T.eq(reject and reject.height_d, 0.46, "the failing value")
  T.eq(reject and reject.height_zref, 12.3, "its reference") T.eq(reject and reject.line_len, 88.88, "the line's length")
end)

-- 0.4.8 Codex fix 3: mixed candidates, one rejected for its height (with its sample), the next one "blocked":
-- the reject event's height_* fields go with the reason of the candidate they came from (the last one's here),
-- not an earlier candidate's sample under a later one's reason; the other order keeps them.
test("evader: a height sample is logged only with its own candidate's reason (0.4.8 Codex fix 3)", function()
  local function run(first, second)
    local win, io, ev = road(400), fakeIo(), EVR.new()
    local obs = pole()
    decide(ev, ctxOf(win, obs), io)
    T.ok(#io.order >= 2, "two ground probes at least: " .. phases(io))
    local res = {height = {state = "done", ok = false, reason = "height",
      at = {s = 31.234, k = 3, dz = 0.456, d = 0.456, zRef = 12.301, len = 88.876}},
      blocked = {state = "done", ok = false, reason = "blocked"}}
    for i, k in ipairs(io.order) do io.res[k] = res[i == 1 and first or second] end
    T.eq(EVR.step(ev, ctxOf(win, obs), io), nil, "no commitment")
    local reject
    for _, f in ipairs(io.log) do if f.phase == "reject" then reject = f end end
    T.ok(reject ~= nil, "a reject: " .. phases(io))
    return reject or {}
  end
  local r1 = run("height", "blocked")
  T.eq(r1.reason, "blocked", "the last candidate's reason")
  T.eq(r1.height_s, nil, "no height sample with \"blocked\"") T.eq(r1.height_dz, nil)
  T.eq(r1.line_len, nil)
  local r2 = run("blocked", "height")
  T.eq(r2.reason, "height")
  T.eq(r2.height_s, 31.23, "its own sample") T.eq(r2.height_dz, 0.46)
end)

-- 0.4.8 fix M: a road line's ground probe takes its reference every
-- REF_STEP along the line (probe opts.refStep); a shoulder's swept probe
-- keeps the end-only one.
test("evader: a road candidate's ground probe asks for refStep, a shoulder's does not (0.4.8 fix M)", function()
  local _, _, _, io = kindDecide({right = "empty", rightq = "empty"})
  local road, shoulder = 0, 0
  for _, k in ipairs(io.order) do
    local o = io.opts[k]
    T.ok(type(o) == "table", "opts for " .. k)
    if o.swept then
      shoulder = shoulder + 1
      T.eq(o.refStep, nil, "the shoulder keeps the ends")
    else
      road = road + 1
      T.eq(o.refStep, EVR.REF_STEP, "the road line's reference step")
    end
  end
  T.ok(road >= 1 and shoulder >= 1, "both kinds probed: " .. road .. " road, " .. shoulder .. " shoulder")
  T.eq(EVR.REF_STEP, 10)
end)

-- Codex review of P1a, finding 6: a candidate at the probe queue's head that
-- lost its braking margin (a valid solution carried over a twin round) made
-- the commit check end the whole attempt "late" before the next candidate.
test("evader: the head candidate failing its braking envelope at the commitment -> the next candidate is "
  .. "committed (Codex review of P1a, finding 6)", function()
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local obs = pole()
  decide(ev, kindCtx(win, obs, {}), io)
  T.ok(ev.cur and ev.cur.cands and #ev.cur.cands >= 2, "two candidates or more")
  local head = ev.cur.cands[1]
  for _, k in ipairs(io.order) do ok(io, k) end
  local real = CN.feasible
  local calls = 0
  CN.feasible = function(path, ...)
    calls = calls + 1
    if path == head.path then return false end
    return real(path, ...)
  end
  local okRun, rec = pcall(EVR.step, ev, kindCtx(win, obs, {}), io)
  CN.feasible = real
  if not okRun then error(rec, 0) end
  T.ok(calls >= 2, "the next candidate checked too: " .. calls)
  T.ok(rec ~= nil, "committed: " .. phases(io))
  T.ok(rec and rec.path ~= head.path, "the next candidate's solution")
  -- every candidate late: the attempt ends late as before
  win, io, ev = road(400), fakeIo(), EVR.new()
  decide(ev, kindCtx(win, obs, {}), io)
  for _, k in ipairs(io.order) do ok(io, k) end
  CN.feasible = function() return false end
  okRun, rec = pcall(EVR.step, ev, kindCtx(win, obs, {}), io)
  CN.feasible = real
  if not okRun then error(rec, 0) end
  T.eq(rec, nil, "no commitment")
  T.eq(io.log[#io.log].reason, "late", "rejected late")
end)

-- Codex re-review of P1c, finding 3 (6): the probe cache keyed by the line
-- alone let a retry accept a shoulder line on a plain road probe's result of
-- the same line (as after a late road candidate), so the shoulder probe's
-- outer ray (CN.SWEPT_PAD beyond the edges, over a ditch) was never checked.
test("evader: a retry's shoulder line waits for its own shoulder probe, not a road probe's cached result of the "
  .. "same line; a ditch under its outer ray rejects it (Codex re-review of P1c, finding 3)", function()
  local onlyShoulder = {right = "empty", rightq = "empty", rightsq = "empty", left = "empty", leftq = "empty",
    leftsq = "empty"}
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local opts = {}
  local probe = io.probe
  io.probe = function(key, line, o)
    opts[key] = o or false
    return probe(key, line)
  end
  local obs = pole()
  decide(ev, kindCtx(win, obs, onlyShoulder), io)
  local cands = ev.cur and ev.cur.cands
  T.ok(cands and #cands >= 1, "shoulder candidates planned: " .. phases(io))
  local lines = {}
  for _, cd in ipairs(cands) do
    T.ok(cd.c.shoulder == true, "a shoulder candidate")
    T.ok(opts[cd.key] and opts[cd.key].swept == CN.SWEPT_PAD, "probed as a shoulder line")
    lines[#lines + 1] = cd.line
  end
  -- every one fails the first attempt for a transient reason: a retry follows
  for _, k in ipairs(io.order) do bad(io, k, "speed") end
  EVR.step(ev, kindCtx(win, obs, onlyShoulder), io)
  T.ok(ev.retry ~= nil, "a retry: " .. phases(io))
  -- the cache holds a plain road probe's accepting result of each same line
  ev.retry.cache = {}
  for _, l in ipairs(lines) do
    ev.retry.cache[#ev.retry.cache + 1] = {line = l, res = {state = "done", ok = true}, kind = "road"}
  end
  local before = #io.order
  local rec
  for _ = 1, 12 do
    rec = EVR.step(ev, kindCtx(win, obs, onlyShoulder), io)
    if rec or #io.order > before then break end
  end
  T.eq(rec, nil, "not committed on the road probe's result")
  T.ok(#io.order > before, "the shoulder line probed anew: " .. #io.order .. " vs " .. before)
  for i = before + 1, #io.order do
    local k = io.order[i]
    T.ok(opts[k] and opts[k].swept == CN.SWEPT_PAD, "its own shoulder probe (swept outer rays)")
  end
  -- the outer ray finds a ditch: rejected
  for _ = 1, 20 do
    if not (ev.cur and ev.cur.work) then break end
    EVR.step(ev, kindCtx(win, obs, onlyShoulder), io)
  end
  for i = before + 1, #io.order do bad(io, io.order[i], "ditch") end
  rec = EVR.step(ev, kindCtx(win, obs, onlyShoulder), io)
  T.eq(rec, nil, "the ditch rejects it: " .. phases(io))
  T.eq(io.log[#io.log].phase, "reject", "rejected")
end)

-- 0.4.6 L review (Codex L3): M.lineShift drives the moved probed line only
-- where it fits the new solve's corridor. A straight window along +x; an
-- accepted road probe whose line goes out to lat 2.0 (ramps 10 m long) and
-- whose corridor moved 10 m along the road; the own bounds dev -1 .. 0.5.
-- sol(latFn, bhiFn): the retry's new solve (its lateral and its corridor's
-- outer bound per s; blo -3).
local function lineShiftCase(latFn, bhiFn)
  local pts = {}
  for x = 0, 150 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = HW} end
  local win = P.build(pts)
  local function prof(s) -- the probed line's lateral at road s (before the move)
    if s < 10 or s > 80 then return 0 end
    if s < 20 then return 0.2 * (s - 10) end
    if s > 70 then return 0.2 * (80 - s) end
    return 2
  end
  local line = {}
  for x = 0, 140 do line[#line + 1] = {x = x, y = -prof(x), z = 0} end
  local e = {kind = "road", res = {ok = true}, off = 2, line = line, front = {x = 60, y = 0}, back = {x = 40, y = 0}}
  local path = P.shift(win, latFn)
  for _, p in ipairs(path.pts) do
    p.nlo, p.nhi, p.blo, p.bhi = -1, 0.5, -3, bhiFn(p.s)
  end
  local cons = {front = {x = 70, y = 0}, back = {x = 50, y = 0}}
  local sl = {c = {off = 2}, cons = cons, path = path}
  local moved = function(s) return prof(s - 10) end
  return e, sl, win, moved
end

test("evader lineShift: an island nose the new solve keeps off, beyond the moved line elsewhere -> not taken "
  .. "(0.4.6 L review)", function()
  -- (the car at s 15, on the moved line where it starts: lat 0)
  local pose = {x = 15, y = 0, fx = 1, fy = 0}
  -- the control: the solve 0.4 m beyond the moved line's plateau, the corridor wide -> taken
  local e, sl, win, moved = lineShiftCase(function(s)
    local m = (function(x) if x < 10 or x > 80 then return 0 end; return math.min(2, 0.2 * (x - 10), 0.2 * (80 - x)) end)
    local l = m(s - 10)
    return l >= 2 and 2.4 or l
  end, function() return 3 end)
  local p0 = EVR.lineShift(e, sl, 15, win, nil, pose)
  T.ok(p0 ~= nil, "the control: the moved line taken")
  -- Codex's case: the solve goes round an island nose at s 72-78 (its outer
  -- bound 1.0 m there, off the own bounds; the moved line 2.0 m), 0.4 m
  -- beyond elsewhere
  local function nose(s) return (s >= 72 and s <= 78) and 1 or 3 end
  e, sl, win, moved = lineShiftCase(function(s)
    local l = moved(s)
    if s >= 72 and s <= 78 then return math.min(l, 1) end
    return l >= 2 and 2.4 or l
  end, nose)
  local ok, _, nB, nO = EVR.shifted(e, sl.path, 15, sl.cons, win, EVR.PROBE_REUSE, nil, "beyond")
  io.write(string.format("evader lineShift: island nose: shifted beyond ok %s, inward %d, beyond %d\n",
    tostring(ok), nB or -1, nO or -1))
  T.ok(ok and nO > 0 and nB > 0, "the solve beyond the moved line and inward of it at the nose")
  T.eq(EVR.lineShift(e, sl, 15, win, nil, pose), nil, "not taken")
  -- the corridor's bound tighter than the moved line where the solve stays
  -- within PROBE_REUSE of it (no sample counted inward): not taken either
  e, sl, win = lineShiftCase(function(s)
    local l = moved(s)
    if s >= 72 and s <= 78 then return math.min(l, 1.8) end
    return l >= 2 and 2.4 or l
  end, function(s) return (s >= 72 and s <= 78) and 1.8 or 3 end)
  ok, _, nB, nO = EVR.shifted(e, sl.path, 15, sl.cons, win, EVR.PROBE_REUSE, nil, "beyond")
  T.ok(ok and nO > 0 and nB == 0, "within PROBE_REUSE inward: " .. tostring(nB))
  T.eq(EVR.lineShift(e, sl, 15, win, nil, pose), nil, "outside the corridor's bound: not taken")
end)

test("evader shifted: a strict reuse of a probe moved 10 m takes near samples off the probed wheel track "
  .. "(0.4.6 L review, L1: the pass waits for its own verdict)", function()
  -- (lineShiftCase's probe; the new solve is the moved line itself: on its
  -- ramp at road s 25 it runs at lat 1.0 where the probe ran at 2.0)
  local e, sl, win, moved = lineShiftCase(function(s)
    local m = (function(x) if x < 10 or x > 80 then return 0 end; return math.min(2, 0.2 * (x - 10), 0.2 * (80 - x)) end)
    return m(s - 10)
  end, function() return 3 end)
  local ok, d = EVR.shifted(e, sl.path, 15, sl.cons, win, EVR.PROBE_REUSE, 100)
  T.ok(ok and math.abs(d - 10) < 1e-6, "the strict reuse: d " .. tostring(d))
  local q = P.pointAt(sl.path, 25)
  local lat = P.project(win, q.x, q.y).lat
  local probed = P.project(win, e.line[26].x, e.line[26].y).lat
  io.write(string.format("evader shifted: strict, 10 m: at road s 25 the line %.2f, the probe %.2f\n", lat, probed))
  T.ok(math.abs(lat - moved(25)) < 0.05 and math.abs(probed - lat) > 0.5, "off the probed track at the same road point")
end)

test("q104: the obstacle's picture loses its cell probe before the commitment -> still committed, no error", function()
  local win, io, ev = road(300), fakeIo(), EVR.new()
  local obs = pole()
  local rec
  for _ = 1, 40 do
    rec = EVR.step(ev, ctxOf(win, obs), io)
    if rec then break end
    if #io.order > 0 then
      obs.probe = nil
      for key in pairs(io.res) do io.res[key] = {state = "done", ok = true} end
    end
  end
  T.ok(rec ~= nil, "committed: " .. phases(io))
end)
