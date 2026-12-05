-- fearless/meet: a moving meeting on a narrow two-way road over a probed
-- shoulder strip (docs/v0.4.2-meet-plan.md 8.1, 8.3, 8.7; 0.4.2 9b B3): the
-- oncoming car's near side and the inner bound, the strip check, and
-- line.bounds("lane") with opts.meet (raised inner bound, the shoulder only
-- within the candidate's reach or the accepted strip, no meet bit for bit).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local MT = require("fearless/meet")
local L = require("fearless/line")
local CN = require("fearless/cons")
local style = require("fearless/style").fearless

local CAR = {halfWidth = 0.95}
local STEP = 2
-- the narrow road below (hw 3, one lane for both directions): its bounds
local NIN = -L.LANE_NARROW_CROSS + CAR.halfWidth                       -- 0.65
local NOUT = 3 - (CAR.halfWidth + L.NARROW_EDGE_MARGIN + L.TRACK_FLOOR) -- 1.7
local W = L.LANE_MIN_W
local SHOULDER = 2.0
-- the meeting: the oncoming car's near side 0.4 m right of the centre
local INNER = 0.4 + style.guardLat0 + style.meetGap + CAR.halfWidth -- 2.05
local SA, SZ = 80, 120

-- Narrow path-like samples every STEP m on a straight along +x (right = -y).
local function narrowPts(len)
  local pts = {}
  for i = 0, math.floor(len / STEP) do
    local s = i * STEP
    pts[#pts + 1] = {s = s, x = s, y = 0, hw = 3, hwGiven = true, k = 0, dev = 0, lf = 0, lb = 1}
  end
  return pts
end

local function meetOf(extra, rhd)
  local m = {inner = rhd and -INNER or INNER, sA = SA, sZ = SZ, shoulder = SHOULDER}
  for k, v in pairs(extra or {}) do m[k] = v end
  return m
end

local function lane(pts, opts) return L.bounds("lane", CAR, opts)(pts) end

local function same(a, b, what)
  T.eq(#a, #b, what .. ": count")
  for i = 1, #a do T.ok(a[i] == b[i], what .. ": bit for bit at " .. i) end
end

T.test("meet: nearSide yaw 0 and a small yaw, rhd mirrored; the smoke value", function()
  T.near(MT.nearSide(-0.6, 4.5, 2.0, 0), 0.4, 1e-12, "yaw 0: d + wid / 2")
  T.near(MT.nearSide(0.6, 4.5, 2.0, 0, true), -0.4, 1e-12, "rhd: d - wid / 2")
  local a = 0.1
  local ext = 1.0 * math.cos(a) + 2.25 * math.sin(a)
  T.near(MT.nearSide(-0.6, 4.5, 2.0, a), -0.6 + ext, 1e-12, "small yaw: the corner reaches out")
  T.near(MT.nearSide(-0.6, 4.5, 2.0, -a), -0.6 + ext, 1e-12, "either way")
  T.near(MT.nearSide(0.6, 4.5, 2.0, a, true), 0.6 - ext, 1e-12, "rhd mirrored")
  T.near(MT.nearSide(-0.6, 4.5, 2.0, math.pi), 0.4, 1e-12, "facing the other way: the same box")
  T.near(MT.nearSide(-0.6, 4.5, 2.0, 0 / 0), 0.4, 1e-12, "a NaN yaw counts as 0")
end)

T.test("meet: inner = near side + uncertainty (lat0 + rate t) + gap + own half-width, rhd mirrored", function()
  local o = {d = -0.6, len = 4.5, wid = 2.0, dpsi = math.pi, halfWidth = 0.95, lat0 = 0.2, rate = 0.15,
    t = 2, gap = 0.5}
  T.near(MT.inner(o), 0.4 + 0.2 + 0.3 + 0.5 + 0.95, 1e-12, "the smoke value 2.35")
  o.t = -1
  T.near(MT.inner(o), 0.4 + 0.2 + 0.5 + 0.95, 1e-12, "a negative time grows nothing")
  local r = {d = 0.6, len = 4.5, wid = 2.0, dpsi = 0, rhd = true, halfWidth = 0.95, lat0 = 0.2, rate = 0.15,
    t = 2, gap = 0.5}
  T.near(MT.inner(r), -2.35, 1e-12, "rhd mirrored")
  T.eq(style.meetGap, 0.3, "style.meetGap (0.4.3 L1: 0.5 before)")
  T.eq(MT.HW_MAX, L.HW_MAX, "meet's HW_MAX is line's")
end)

T.test("meet: raise only inside the stretch (candidate shifted), marks p.meet", function()
  local p = {s = 100}
  local lo, hi = MT.raise(p, 0.65, 1.7, {inner = 2.05, sA = 80, sZ = 120})
  T.near(lo, 2.05, 1e-12, "lo raised")
  T.eq(hi, 1.7, "hi kept")
  T.ok(p.meet, "p.meet")
  lo = MT.raise({s = 100}, 0.65, 1.7, {inner = 2.05, sA = 80, sZ = 120, candidate = true})
  T.near(lo, 2.05 + MT.PROBE_SHIFT, 1e-12, "candidate: PROBE_SHIFT further out")
  local q = {s = 121}
  lo = MT.raise(q, 0.65, 1.7, {inner = 2.05, sA = 80, sZ = 120})
  T.eq(lo, 0.65, "past the stretch: unchanged")
  T.ok(not q.meet, "not marked")
  local _, h = MT.raise({s = 100}, -1.7, -0.65, {inner = -2.05, sA = 80, sZ = 120}, true)
  T.near(h, -2.05, 1e-12, "rhd: hi lowered")
end)

T.test("meet: check ok inside the strip, deviates > STRIP_TOL, past beyond its ends or unwidened, ahead at its far end", function()
  local pf = {s = {0, 100}, lat = {3, 3}}
  local function pt(s, dev, extra)
    local p = {s = s, dev = dev, mroad = 1.7}
    for k, v in pairs(extra or {}) do p[k] = v end
    return p
  end
  local on = pt(10, 1.0)
  T.eq(MT.check({on, pt(50, 3.1, {mneed = true, mwide = true})}, pf), "ok", "inside")
  T.eq(MT.check({on, pt(50, 3.0 + MT.STRIP_TOL + 0.01, {mneed = true, mwide = true})}, pf), "deviates",
    "more than STRIP_TOL off the strip's line")
  T.eq(MT.check({on, pt(50, 3.0 - MT.STRIP_TOL + 0.01)}, pf), "ok", "within STRIP_TOL inwards")
  -- past the far end (or within its last PROBE_PAD), the line before it ok: "ahead" and its s (vown drives on
  -- while it lies far ahead, the 0.4.2 play test's long car); before the strip's start, or after a deviation: "past"
  local why, s = MT.check({on, pt(110, 3.0)}, pf)
  T.eq(why, "ahead", "off the road past the strip's far end")
  T.eq(s, 110, "its s")
  T.eq(MT.check({on, pt(100 - MT.PROBE_PAD + 1, 1.5, {mneed = true})}, pf), "ahead", "unwidened in the far end's pad")
  T.eq(MT.check({pt(5, 3.0)}, {s = {10, 100}, lat = {3, 3}}), "past", "off the road before the strip's start")
  T.eq(MT.check({on, pt(50, 3.0 + MT.STRIP_TOL + 0.01), pt(110, 3.0)}, pf), "past", "a deviation before: past")
  T.eq(MT.check({on, pt(110, 1.7 + MT.OFF_TOL - 1e-6)}, pf), "ok", "on the road (within OFF_TOL) past the end")
  T.eq(MT.check({pt(50, 1.5, {mneed = true})}, pf), "past", "needing the shoulder, not widened")
  T.eq(MT.check({pt(50, 1.5, {mneed = true, mwide = true, blocked = true})}, pf), "past", "blocked")
  T.eq(MT.check({pt(50, 3.0)}, nil), "past", "no strip at all")
  local rp = {s = 50, dev = -3.1, mroad = -1.7, mneed = true, mwide = true}
  T.eq(MT.check({rp}, {s = {0, 100}, lat = {-3, -3}}, true), "ok", "rhd mirrored")
  rp.dev = -3.5
  T.eq(MT.check({rp}, {s = {0, 100}, lat = {-3, -3}}, true), "deviates", "rhd: deviates")
  local s0, s1 = MT.offSpan({on, pt(40, 3), pt(60, 3), pt(70, 1.7)})
  T.eq(s0, 40, "offSpan start")
  T.eq(s1, 60, "offSpan end")
  T.eq(MT.offSpan({on}), nil, "nothing off the road")
  T.eq(MT.profileAt(pf, 101), nil, "profileAt: nil outside")
  T.near(MT.profileAt({s = {0, 10}, lat = {1, 2}}, 5), 1.5, 1e-12, "profileAt: linear")
end)

T.test("meet: line.bounds candidate: inner raised and tapered, the shoulder within reach", function()
  local pts = narrowPts(200)
  local lo, hi = lane(pts, {meet = meetOf({candidate = true})})
  local reach = 3 + SHOULDER - CAR.halfWidth
  local lift = INNER + MT.PROBE_SHIFT
  local sawNeed, sawPlain = false, false
  for i, p in ipairs(pts) do
    local s = p.s
    T.ok(p.narrow, "narrow at " .. s)
    T.near(p.mroad, NOUT, 1e-9, "the road bound kept at " .. s)
    local want = math.max(NIN, lift - math.max(0, SA - s, s - SZ) * L.BOUND_SLOPE)
    T.near(lo[i], want, 1e-9, "lo: raised in the stretch, tapered outside at " .. s)
    T.eq(p.meet == true, s >= SA and s <= SZ, "p.meet only in the stretch at " .. s)
    if want > NOUT - W + 1e-9 then
      sawNeed = true
      T.ok(p.mneed and p.mwide, "needs and widened at " .. s)
      T.near(hi[i], reach, 1e-9, "hi: the shoulder's reach at " .. s)
      T.ok(not p.blocked, "not blocked at " .. s)
    else
      sawPlain = true
      T.ok(not p.mneed and not p.mwide, "room on the road at " .. s)
      T.near(hi[i], NOUT, 1e-9, "hi: the road's at " .. s)
    end
  end
  T.ok(sawNeed and sawPlain, "both kinds of sample")
end)

T.test("meet: line.bounds with an accepted strip widens only inside the strip, blocks elsewhere", function()
  local pts = narrowPts(200)
  -- the strip's line 3 m right of the route (world y = -3) from s 90 to 140
  local strip = function(p) return CN.stripProfile(p, {{x = 90, y = -3}, {x = 140, y = -3}}) end
  local lo, hi = lane(pts, {meet = meetOf({strip = strip})})
  local n = {need = 0, wide = 0, blocked = 0}
  for i, p in ipairs(pts) do
    local s = p.s
    if p.mneed then
      n.need = n.need + 1
      if s >= 90 then
        n.wide = n.wide + 1
        T.ok(p.mwide and not p.blocked, "widened inside the strip at " .. s)
        T.near(hi[i], 3 + MT.SLACK, 1e-9, "hi: the strip's line + slack at " .. s)
        T.near(lo[i], math.max(NIN, INNER - math.max(0, SA - s, s - SZ) * L.BOUND_SLOPE), 1e-9,
          "lo: the inner bound at " .. s)
      else
        n.blocked = n.blocked + 1
        T.ok(p.blocked and not p.mwide, "outside the strip: blocked at " .. s)
        T.near(hi[i], NOUT, 1e-9, "hi: the road's at " .. s)
        T.near(lo[i], NOUT - W, 1e-9, "the corridor at the outer bound at " .. s)
      end
    else
      T.ok(not p.mwide and not p.blocked, "no need, no widening at " .. s)
      T.near(hi[i], NOUT, 1e-9, "hi: the road's (even inside the strip) at " .. s)
    end
  end
  T.ok(n.wide > 0 and n.blocked > 0, "both inside and outside the strip")
  -- no strip: every sample needing the shoulder is blocked
  pts = narrowPts(200)
  lo, hi = lane(pts, {meet = meetOf()})
  for i, p in ipairs(pts) do
    if p.mneed then
      T.ok(p.blocked and not p.mwide, "no strip: blocked at " .. p.s)
      T.near(hi[i] - lo[i], W, 1e-9, "LANE_MIN_W at " .. p.s)
    end
  end
end)

T.test("meet: line.bounds rhd mirrors the candidate and the strip", function()
  local a, b = narrowPts(200), narrowPts(200)
  local lo, hi = lane(a, {meet = meetOf({candidate = true})})
  local rlo, rhi = lane(b, {rhd = true, meet = meetOf({candidate = true}, true)})
  for i = 1, #a do
    T.near(rlo[i], -hi[i], 1e-9, "candidate lo at " .. a[i].s)
    T.near(rhi[i], -lo[i], 1e-9, "candidate hi at " .. a[i].s)
    T.near(b[i].mroad, -a[i].mroad, 1e-9, "mroad at " .. a[i].s)
    T.eq(b[i].mwide, a[i].mwide, "mwide at " .. a[i].s)
  end
  a, b = narrowPts(200), narrowPts(200)
  lo, hi = lane(a, {meet = meetOf({strip = function(p)
    return CN.stripProfile(p, {{x = 90, y = -3}, {x = 140, y = -3}}) end})})
  rlo, rhi = lane(b, {rhd = true, meet = meetOf({strip = function(p)
    return CN.stripProfile(p, {{x = 90, y = 3}, {x = 140, y = 3}}) end}, true)})
  for i = 1, #a do
    T.near(rlo[i], -hi[i], 1e-9, "strip lo at " .. a[i].s)
    T.near(rhi[i], -lo[i], 1e-9, "strip hi at " .. a[i].s)
    T.eq(b[i].blocked, a[i].blocked, "blocked at " .. a[i].s)
  end
end)

T.test("meet: without opts.meet (or with a malformed one) line.bounds is bit for bit, no stale marks", function()
  for _, base in ipairs({{}, {narrowHug = true}, {assumeTwoWay = true}}) do
    local plo, phi = lane(narrowPts(200), base)
    local o = {}
    for k, v in pairs(base) do o[k] = v end
    o.meet = {inner = "x", sA = SA, sZ = SZ}
    local qlo, qhi = lane(narrowPts(200), o)
    same(qlo, plo, "malformed meet lo")
    same(qhi, phi, "malformed meet hi")
    -- samples built with a meet before: rebuilt without, the same bounds and no meet marks
    local pts = narrowPts(200)
    lane(pts, {meet = meetOf({candidate = true})})
    local rlo, rhi = lane(pts, base)
    same(rlo, plo, "rebuilt lo")
    same(rhi, phi, "rebuilt hi")
    for _, p in ipairs(pts) do
      T.ok(p.meet == nil and p.mroad == nil and p.mneed == nil and p.mwide == nil, "no stale mark at " .. p.s)
    end
  end
  -- a meet whose stretch lies past the window and whose road has room: the road's bounds
  local plo, phi = lane(narrowPts(200))
  local mlo, mhi = lane(narrowPts(200), {meet = {inner = INNER, sA = 500, sZ = 600, shoulder = SHOULDER}})
  same(mlo, plo, "a meet out of the window: lo")
  same(mhi, phi, "hi")
end)

T.test("meet: cons.stripProfile projects a world polyline onto the samples", function()
  local pts = narrowPts(100)
  local pf = CN.stripProfile(pts, {{x = 10, y = -2}, {x = 50, y = -3}})
  T.ok(pf and #pf.s == 2, "two points on the window")
  T.near(pf.s[1], 10, 1e-9, "s")
  T.near(pf.lat[1], 2, 1e-9, "right-positive lat")
  T.near(MT.profileAt(pf, 30), 2.5, 1e-9, "linear between")
  T.eq(CN.stripProfile(pts, nil), nil, "no polyline")
  T.eq(CN.stripProfile({}, {{x = 0, y = 0}, {x = 1, y = 0}}), nil, "no samples")
end)

-- 0.4.3 L1: an oncoming car holding its lane (its near side on its side of
-- the divider, its sideways speed towards us under latV)
T.test("meet: holdsLane: in its lane -> its speed towards us; drifting or over the divider -> nil; rhd mirrored",
  function()
  -- right-hand traffic: the own side +, the oncoming car on the left (d < 0), heading -x along a +x road
  local pr = {tx = 1, ty = 0, yaw = 0, lf = 1, lb = 1, hw = 2.8}
  local tr = {pr = pr, d = -1.37, len = 4.5, wid = 1.94, byaw = math.pi, vx = -11.6, vy = 0}
  T.near(MT.holdsLane(tr, false, 0.5), 0, 1e-12, "in its lane, no sideways speed")
  -- vd = vx ty - vy tx = -vy: moving right (towards the own side) is vy < 0
  tr.vy = -0.3
  T.near(MT.holdsLane(tr, false, 0.5), 0.3, 1e-12, "0.3 m/s towards us: still holding")
  tr.vy = -1
  T.eq(MT.holdsLane(tr, false, 0.5), nil, "1 m/s towards us: drifting")
  tr.vy, tr.d = 0, -0.8
  T.eq(MT.holdsLane(tr, false, 0.5), nil, "its near side 0.17 m over the divider")
  T.eq(MT.holdsLane(tr, false, nil), nil, "no latV: nil")
  -- left-hand traffic: the own side -, the oncoming car right of the centre
  local trR = {pr = pr, d = 1.41, len = 5, wid = 2.41, byaw = math.pi, vx = -12, vy = 0.2}
  T.near(MT.holdsLane(trR, true, 0.5), 0.2, 1e-12, "rhd: 0.2 m/s towards us (vy > 0 moves left)")
  trR.d = 1.0
  T.eq(MT.holdsLane(trR, true, 0.5), nil, "rhd: its near side over the divider")
  -- three lanes, two oncoming: the divider at -2.8 + 2 * 1.87 = 0.93 (right-hand traffic)
  local pr3 = {tx = 1, ty = 0, yaw = 0, lf = 1, lb = 2, hw = 2.8}
  T.eq(MT.holdsLane({pr = pr3, d = 0, len = 4.5, wid = 1.8, byaw = math.pi, vx = -10, vy = 0}, false, 0.5), 0,
    "in the inner oncoming lane")
  T.eq(MT.holdsLane({pr = pr3, d = 0.3, len = 4.5, wid = 1.8, byaw = math.pi, vx = -10, vy = 0}, false, 0.5), nil,
    "over the 0.93 divider")
end)


-- Codex review of P1a, finding 2: on a 3.2 m pinch (p.medge: the own side's
-- bound the road's own room) the slope-limited hi0 is as tight as the
-- meeting's bound, so "the meeting did not tighten it" was decided and the
-- corridor opened inward past the oncoming car's requirement ([-0.43,
-- -0.13] against an upper bound of -0.70). rhd and mirrored.
T.test("meet: widen on a medge pinch never opens inward past the oncoming car's requirement: mneed (shoulder) "
  .. "or blocked; rhd mirrored (Codex review of P1a, finding 2)", function()
  local w = 0.3
  for _, rhd in ipairs({true, false}) do
    local sg = rhd and 1 or -1 -- (rhd: the own side left, negative)
    for _, cand in ipairs({false, true}) do
      local mt = {inner = -0.70 * sg, sA = 0, sZ = 10, candidate = cand, shoulder = SHOULDER}
      local shift = cand and (mt.shift or MT.PROBE_SHIFT) or 0
      local req = rhd and mt.inner - shift or mt.inner + shift
      local p = {s = 5, narrow = true, medge = true, meet = true}
      local lo, hi, lo0, hi0
      if rhd then
        lo, hi, lo0, hi0 = {-0.43}, {req}, {-0.43}, {req - 0.05}
      else
        lo, hi, lo0, hi0 = {req}, {0.43}, {req + 0.05}, {0.43}
      end
      MT.widen({p}, lo, hi, mt, {1.6}, CAR.halfWidth, rhd, w, lo0, hi0)
      local tag = (rhd and "rhd" or "lhd") .. (cand and " candidate" or " no strip")
      T.ok(p.mneed == true, tag .. ": needs the shoulder")
      if rhd then
        T.ok(p.blocked or hi[1] <= req + 1e-9, tag .. ": hi " .. hi[1] .. " within " .. req)
      else
        T.ok(p.blocked or lo[1] >= req - 1e-9, tag .. ": lo " .. lo[1] .. " within " .. req)
      end
      if cand then
        T.ok(not p.blocked and p.mwide, tag .. ": the candidate reaches the shoulder, not blocked")
      else
        T.ok(p.blocked, tag .. ": no strip there: blocked")
      end
    end
  end
  -- outside the meeting's stretch (no p.meet) the road's own room still opens w wide
  local p = {s = 50, narrow = true, medge = true}
  local lo, hi = {-0.43}, {-0.70}
  MT.widen({p}, lo, hi, {inner = -0.70, sA = 0, sZ = 10}, {1.6}, CAR.halfWidth, true, w, {-0.43}, {-0.75})
  T.ok(not p.mneed and not p.blocked and math.abs(hi[1] - (-0.43 + w)) < 1e-9, "outside the stretch: w wide")
end)
