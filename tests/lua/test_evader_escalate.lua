-- q134b (docs/briefs/q134_standing_car.md): the standstill escalation in the evader.
-- ctx.escalate = {level, movable} (fearless_vown VEH.escalate) widens a standing
-- car's decision: level 1 lowers the movable old constraints' margin to the squeeze
-- gap and tries their passing side flipped, level 2 lets a shoulder candidate's
-- corners exceed the allowance by CN.EDGE_EXTRA (validate; the ground probe still
-- decides), moving traffic and a decision without ctx.escalate are unchanged.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local EVR = require("fearless/evader")
local CN = require("fearless/cons")
local SP = require("fearless/speed")

local HW = 3.5
local CAR = {halfWidth = 0.925, front = 3.7, rear = 0.9}
local A_ROAD, A_SHOULDER, A_BRAKE = 0.7 * 0.6 * 0.95 * 9.81, 0.7 * 0.6 * 0.95 * 0.55 * 9.81, 0.8 * 0.95 * 9.81

local function test(name, fn)
  T.test(name, function()
    local old = EVR.FRAME_SOLVES
    EVR.FRAME_SOLVES = 8
    local ok, err = xpcall(fn, debug.traceback)
    EVR.FRAME_SOLVES = old
    if not ok then error(err, 0) end
  end)
end

local function road(len)
  local pts = {}
  for x = 0, len, 5 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = HW} end
  local path = P.build(pts)
  path.srcPts = pts
  return path
end

local function solve(pts, list, anchor)
  local fn, res = CN.bounds(nil, list, CAR, 0.2)
  local path = P.build(pts, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = fn, anchor = anchor})
  if not (path and path.line and path.line.ok) then return nil, res.why or "solve", res.info end
  path.srcPts = pts
  return path
end

local function popts(shoulder)
  return {aLat = SP.const(shoulder and A_SHOULDER or A_ROAD), aAccel = SP.const(3), aBrake = SP.const(0.6 * A_BRAKE),
    vMax = 50}
end

local function probeOf(runs, sF, sB)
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
  for _, r in ipairs(runs) do out[#out + 1] = {lo = r[1], hi = r[2], sFront = sF, sBack = sB} end
  return {state = "done", mapped = true, long = false, own = out[1], cells = cells, runs = out,
    hits = {(runs[1][1] + runs[1][2]) / 2}, sFront = sF, sBack = sB, age = 0.2}
end

local function fakeIo()
  local io = {res = {}, order = {}, log = {}}
  io.probe = function(key, line)
    io.order[#io.order + 1] = key
    io.res[key] = {state = "probing"}
    io.lines = io.lines or {}
    io.lines[key] = line
    return true
  end
  io.result = function(key) return io.res[key] end
  io.cancel = function(key) io.res[key] = nil end
  io.send = function(f) io.log[#io.log + 1] = f end
  return io
end

local function ctxOf(win, obs, over)
  local c = {win = win, seq = 1, sCar = 20, v = 0, obs = obs, dt = 1 / 60, car = CAR, aBrake = A_BRAKE}
  for k, v in pairs(over or {}) do c[k] = v end
  c.solve = function(pts, list)
    local raw = P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
    local s = P.project(raw, c.pose.x, c.pose.y).s
    return solve(pts, list, {path = c.win, untilS = s + 30, fromS = s})
  end
  c.popts = popts
  local p = P.pointAt(c.win, c.sCar)
  c.pose = {x = p.x, y = p.y, fx = p.tx, fy = p.ty, rear = CAR.rear}
  return c
end

-- The standing car's probe obstacle: runs on lat (right-positive), src "traffic".
local function standing(runs)
  return {id = "park7", src = "traffic", track = 7, d = 76, lat = (runs[1][1] + runs[1][2]) / 2, x = 100.1, y = 0, z = 0.5,
    probe = probeOf(runs, 100, 104)}
end

-- An old active constraint (a static obstacle, id 5) at lat lo..hi passed on side.
local function oldCons(side, lo, hi, extra)
  local c = CN.make(road(400), {id = 5, side = side, sFront = 100, sBack = 104, runs = {{lo = lo, hi = hi}}, v = 15})
  for k, v in pairs(extra or {}) do c[k] = v end
  return c
end

local function movableAll(cn) return cn.id == 5 end

-- Decides (every ground probe accepted when ground == nil); returns rec, the start log, the reject log, io.
local function decide(obs, list, esc, ground)
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local function ctx() return ctxOf(win, obs, {squeeze = {gap = 0.25, v = 3}, list = list, escalate = esc}) end
  local rec = EVR.step(ev, ctx(), io)
  for _ = 1, 20 do
    if not (ev.cur and ev.cur.work) then break end
    rec = EVR.step(ev, ctx(), io)
  end
  for _, k in ipairs(io.order) do
    if ground then ground(io, k) else io.res[k] = {state = "done", ok = true} end
  end
  rec = EVR.step(ev, ctx(), io) or rec
  local start, reject
  for _, f in ipairs(io.log) do
    if f.phase == "start" then start = f elseif f.phase == "reject" then reject = f end
  end
  return rec, start, reject, io
end

local function desc(rec, start, reject)
  return "rec " .. tostring(rec and rec.side) .. " off " .. tostring(rec and rec.off) .. " sq " .. tostring(start and start.squeeze)
    .. " reasons " .. tostring((start or reject or {}).reasons) .. " reject " .. tostring(reject and reject.reason)
end

local function oldOf(rec)
  for _, c in ipairs(rec.list) do if c.id == 5 then return c end end
end

-- Case A: a standing car left of the lane (-7.6..-0.5), an old obstacle at lat 2.4..2.8 passed on its
-- left: a corridor 2.9 m wide, where the car needs 2.75 with the squeeze gap on both sides and 3.1
-- with the old obstacle's default margin.
test("escalate level 0 keeps the old margin: the corridor stays shut", function()
  local rec, start, reject = decide(standing({{-7.6, -0.5}}), {oldCons("left", 2.4, 2.8)}, nil)
  T.ok(rec == nil and reject ~= nil, "no commitment without an escalation: " .. desc(rec, start, reject))
end)

test("escalate level 1 lowers the old obstacle's margin to the squeeze gap", function()
  local old = oldCons("left", 2.4, 2.8)
  local rec, start, reject = decide(standing({{-7.6, -0.5}}), {old}, {level = 1, movable = movableAll})
  T.ok(rec ~= nil, "committed: " .. desc(rec, start, reject))
  local kept = oldOf(rec)
  T.ok(kept and kept.margin == 0.25, "the old constraint keeps the squeeze gap: " .. tostring(kept and kept.margin))
  T.eq(old.margin, nil, "the original constraint is untouched")
  T.eq(kept.side, "left", "its side is kept")
end)

test("escalate level 1: an unmovable old constraint keeps its margin", function()
  local rec, start, reject = decide(standing({{-7.6, -0.5}}), {oldCons("left", 2.4, 2.8)},
    {level = 1, movable = function() return false end})
  T.ok(rec == nil, "a moving car's or a pass constraint is never touched: " .. desc(rec, start, reject))
end)

test("escalate: an obstacle that is not a standing car's probe ignores ctx.escalate", function()
  local obs = standing({{-7.6, -0.5}})
  obs.src = "pass"
  local rec = decide(obs, {oldCons("left", 2.4, 2.8)}, {level = 3, movable = movableAll})
  T.eq(rec, nil, "no commitment")
end)

-- Flip: the old obstacle at -0.3..0.1 passed on its left, a standing car at -7.6..-1.8: no corridor
-- between them, but the car passes right of both.
test("escalate level 1 flips the old obstacle's passing side", function()
  local runs = {{-7.6, -1.8}}
  local rec0, st0, rj0 = decide(standing(runs), {oldCons("left", -0.3, 0.1, {flipOk = true})}, nil)
  T.ok(rec0 == nil, "without an escalation the old side stands: " .. desc(rec0, st0, rj0))
  local rec, start, reject = decide(standing(runs), {oldCons("left", -0.3, 0.1, {flipOk = true})}, {level = 1, movable = movableAll})
  T.ok(rec ~= nil, "committed: " .. desc(rec, start, reject))
  local kept = oldOf(rec)
  T.eq(kept and kept.side, "right", "the car passes the old obstacle on its right now")
  -- a shoulder constraint cannot be mirrored: never flipped
  local rec2 = decide(standing(runs), {oldCons("left", -0.3, 0.1, {shoulder = true, flipOk = true})}, {level = 1, movable = movableAll})
  T.eq(rec2, nil, "a shoulder constraint keeps its side")
end)

-- Level 2: the standing car covers the road to lat 1.8; the way past is its right shoulder.
local function shoulderRec(level, ground)
  local esc = level and {level = level, movable = movableAll} or nil
  return decide(standing({{-7.6, 1.8}}), {}, esc, ground)
end

test("escalate level 2 gives the shoulder candidate's constraint the edge extra, level 1 does not", function()
  local rec1, st1, rj1 = shoulderRec(1)
  T.ok(rec1 ~= nil and rec1.shoulder == true, "a shoulder pass at level 1: " .. desc(rec1, st1, rj1))
  T.eq(rec1.cons.edgeExtra, nil, "no extra at level 1")
  local rec2, st2, rj2 = shoulderRec(2)
  T.ok(rec2 ~= nil and rec2.shoulder == true, "a shoulder pass at level 2: " .. desc(rec2, st2, rj2))
  T.eq(rec2.cons.edgeExtra, CN.EDGE_EXTRA, "the extra at level 2")
  local rec0 = shoulderRec(nil)
  T.ok(rec0 == nil or rec0.cons.edgeExtra == nil, "none without an escalation")
end)

test("escalate level 2 does not override the ground probe: a step or ditch still refuses the shoulder", function()
  local rec, start, reject = shoulderRec(2, function(io, k) io.res[k] = {state = "done", ok = false, reason = "step"} end)
  T.eq(rec, nil, "no commitment: " .. desc(rec, start, reject))
  T.ok(reject ~= nil, "rejected")
end)

-- Steps the decision with the ground probes of its candidates pending and accepted, then once more with ctx2.
local function resetRun(obs, list, esc, escAfter)
  local win, io, ev = road(400), fakeIo(), EVR.new()
  local function ctx(e) return ctxOf(win, obs, {squeeze = {gap = 0.25, v = 3}, list = list, escalate = e}) end
  EVR.step(ev, ctx(esc), io)
  for _ = 1, 20 do
    if not (ev.cur and ev.cur.work) then break end
    EVR.step(ev, ctx(esc), io)
  end
  for _, k in ipairs(io.order) do io.res[k] = {state = "done", ok = true} end
  local rec = EVR.step(ev, ctx(escAfter), io)
  local reject
  for _, f in ipairs(io.log) do if f.phase == "reject" then reject = f end end
  return rec, reject, #io.order
end

-- (q134b review 1) A candidate planned under an escalation commits only while the escalation holds.
test("escalate review: a candidate waiting for its ground probe is dropped once the escalation reset", function()
  local obs, list = standing({{-7.6, -0.5}}), {oldCons("left", 2.4, 2.8)}
  local esc = {level = 1, movable = movableAll}
  local rec, reject, n = resetRun(obs, list, esc, esc)
  T.ok(n > 0 and rec ~= nil, "control: committed while the escalation holds")
  rec, reject, n = resetRun(obs, list, esc, nil)
  T.ok(n > 0, "a candidate waited for its probe")
  T.eq(rec, nil, "no commitment after the reset")
  T.ok(reject ~= nil and tostring(reject.reasons):find("esc_reset", 1, true) ~= nil,
    "rejected for esc_reset: " .. tostring(reject and (reject.reasons or reject.reason)))
end)

test("escalate review: a level-2 shoulder candidate is dropped when the level fell to 1", function()
  local obs = standing({{-7.6, 1.8}})
  local rec = resetRun(obs, {}, {level = 2, movable = movableAll}, {level = 2, movable = movableAll})
  T.ok(rec ~= nil and rec.cons.edgeExtra == CN.EDGE_EXTRA, "control: the level-2 pass commits")
  local rec1, reject = resetRun(obs, {}, {level = 2, movable = movableAll}, {level = 1, movable = movableAll})
  T.eq(rec1, nil, "no commitment below level 2")
  T.ok(reject ~= nil and tostring(reject.reasons):find("esc_reset", 1, true) ~= nil,
    "for esc_reset: " .. tostring(reject and reject.reasons))
end)

-- (q134b review 2) A flip needs the old constraint's other side measured.
test("escalate review: constraintFor marks a constraint flippable only when its other side was mapped", function()
  local function made(unbounded)
    local obs = standing({{-7.6, -0.5}})
    if unbounded then obs.probe.runs[1].unboundedL = true end
    local rec = decide(obs, {}, nil)
    return rec and rec.cons
  end
  local cons = made(false)
  T.ok(cons ~= nil, "a pass past the standing car")
  T.eq(cons and cons.flipOk, true, "its other side was mapped")
  local cons2 = made(true)
  T.ok(cons2 ~= nil, "a pass past the standing car (unbounded on the other side)")
  T.eq(cons2 and cons2.flipOk, nil, "an unbounded other side: no flip")
end)

-- (q134b re-review) any run's unmeasured edge toward the new side, also one the line does not sweep
test("escalate re-review: an unbounded edge of another run toward the new side: no flip", function()
  local obs = standing({{-7.6, -0.5}, {2.6, 3.4}})
  obs.probe.runs[2].unboundedL = true
  local rec = decide(obs, {}, nil)
  local cons = rec and rec.cons
  T.ok(cons ~= nil, "a pass past the standing car")
  T.eq(cons and cons.flipOk, nil, "another run unbounded toward the new side: no flip")
end)

test("escalate review: an old constraint without flipOk is never flipped", function()
  local rec = decide(standing({{-7.6, -1.8}}), {oldCons("left", -0.3, 0.1)}, {level = 1, movable = movableAll})
  T.eq(rec, nil, "no flip for a constraint that did not measure its other side")
end)

-- (q134b review 5) The narrowed copy carries the squeeze's speed cap.
test("escalate review: a narrowed old constraint gets the squeeze speed cap, the lower of the two", function()
  local rec = decide(standing({{-7.6, -0.5}}), {oldCons("left", 2.4, 2.8)}, {level = 1, movable = movableAll})
  T.ok(rec ~= nil, "committed")
  local kept = rec and oldOf(rec)
  T.eq(kept and kept.vCap, 3, "the squeeze speed")
  local rec2 = decide(standing({{-7.6, -0.5}}), {oldCons("left", 2.4, 2.8, {vCap = 1.5})}, {level = 1, movable = movableAll})
  local kept2 = rec2 and oldOf(rec2)
  T.eq(kept2 and kept2.vCap, 1.5, "an existing lower cap stays")
end)
