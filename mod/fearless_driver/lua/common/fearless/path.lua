-- fearless/path: route window geometry (docs/v0.3-plan.md 5.1). Pure maths, no
-- game globals; loaded with require("fearless/path") in both VMs.
--
-- A path is a resampled, smoothed polyline with per-sample arc length,
-- horizontal tangent and curvatures. Sign convention: right-positive (k > 0 =
-- the path bends right, lat > 0 = point right of the path). World frame z up.
--
-- Corridor smoothing (opts.corridor > 0, the own driver): route nodes jitter
-- sideways and in height by a few tenths of a metre, which the light
-- Laplacian smoothing turns into phantom curves and crests that brake the
-- car on straight roads. With a corridor c, every sample may move only along
-- a normal of the raw route, at most c to either side: p = r + d n, where n
-- is the normal of the raw route's chord over +-NORMAL_REACH, so the frame
-- turns smoothly across the node kinks. Within that, sum (k_r + d'')^2 +
-- mu sum d^2 is minimised: k_r is the raw route's own bend along n, d'' the
-- second derivative of the offset over the resampling parameter (the
-- linearised curvature of the line). The bend term does not change when d
-- shifts by a constant or a slope, so an arc keeps its radius wherever it
-- lies in the corridor and the line does not creep to the corridor's edge
-- (the earlier energy, the curvature over a fixed parameter, shrank when an
-- arc moved inwards and drove gentle curves onto the inner edge, where the
-- raw route's kinks came back). The weak mu term holds the line on the route
-- unless a bend asks to leave it; its span (see SPAN_XY) sets what counts
-- as jitter. With opts.corridorZ = cz the height gets the same treatment
-- over the horizontal arc length: z = z_r + d_z, |d_z| <= cz, with the rate
-- of kz as the bend term (p = 3, see SPAN_Z). The height is an estimate, not
-- a choice of line: the car drives the road's real height, and kz from it
-- limits the speed at a crest, so a crest must keep its kz. Both problems are
-- convex quadratics with box bounds, solved exactly (banded solves in an
-- active set). Both ends are free within the corridor. The window moves on
-- every 0.5 s and each one is solved anew, so the line under the car would
-- jump by tenths of a metre: opts.anchor keeps the start of the new path, up
-- to just ahead of the car, where the previous path was (its height too).
-- Steering, the speed profile and the obstacle scan all use this one
-- geometry. Each sample then carries dev (m, right-positive): its offset
-- from the raw route; hw stays the road half-width around the route.
--
-- Line choice (opts.bounds, the own driver's full-road line, docs/v0.3.6-
-- line-plan.md 3.2 and 10.3): a second stage on top of the corridor
-- smoothing. The stage-1 line (the route without its node jitter) is the
-- reference; the line may move x along the same normals within per-sample
-- bounds lo_i <= d1_i + x_i <= hi_i given relative to the raw route (d1 =
-- the stage-1 offset), minimising sum w (k_b + k^2 x + x'')^2 + mu sum x^2
-- with a uniform, weak mu (SPAN_LINE): k_b is the stage-1 line's own bend
-- and k^2 x the first-order change of the curvature with the offset (a
-- line moved inside a bend turns tighter; stage 1's corridor is too narrow
-- for it to matter, here it is metres and without it the line hugged the
-- inside of long bends and raised their peak). The least-curvature line
-- through the bounds: out-in-out through a bend and back to the centre on
-- a straight, where the mu term breaks the tie. Touching a bound is the
-- point here, so the spans do not shrink in bends as in stage 1. The least
-- sum of k^2 still lets the curvature peak at the apex of a long bend, so
-- up to LINE_PASSES solves reweight its rows by the last line's curvature
-- (w > 1 where it is high), and a lap-time proxy (lineTime: corner speed
-- with braking and accelerating at a fixed rate) picks the
-- line among the stage-1 line and the passes: by it the chosen line is
-- never slower than the centre. Each pass starts from the last one's
-- active set, and the first from the previous window's (warmSides).
-- The anchor then holds stage 2's lateral position and only stage 1's
-- height (stage 1 is the reference, but a crest's kz must not step
-- between windows); dev is the whole offset d1 + x from the raw route, so
-- everything measured against the road (edgeRoom) stays right. A failure
-- (empty bounds, an anchor outside them, a breakdown) is reported in
-- path.line and leaves the stage-1 path.
local M = {}

local WIN = require("fearless/window")
local sqrt, abs, min, max, floor = math.sqrt, math.abs, math.min, math.max, math.floor

local EPS = 1e-9
local END_MERGE = 1e-3 -- m: a uniform sample this close to the end is replaced by the end
local HINT_WINDOW = 25 -- segments searched on each side of a project() hint
-- Corridor smoothing (see the header). Spans: the length over which a
-- deviation from the route costs as much as its bend energy (mu =
-- span^(-2p) for derivative order p; shorter where the route bends, see
-- spanWeights). Sideways p = 2 (curvature), span 50 m: +-0.5 m node jitter
-- every 14 m leaves |k| <= ~6e-5 (R >= 15 km) and an R 1.5 km curve keeps its
-- radius within ~4 %, while the line stays off the 0.75 m corridor's edge
-- at curve entries (with 60 m it reached it there). Height p = 3 (the rate
-- of kz), span 15 m: +-0.3 m height jitter leaves kz <= ~5.5e-4 (crest
-- speed >= 114 m/s) while a real 60 m crest keeps ~97 % of its kz; p = 2
-- kept ~92 % at the same jitter level (a sharper cut-off between the
-- jitter's and a crest's lengths), and an under-estimated crest means too
-- fast over it.
local SPAN_XY, ORDER_XY = 50, 2
local SPAN_Z, ORDER_Z = 15, 3
local ACTIVE_MAX = 30 -- active-set solves (usually 1-3; the line stays feasible if it stops)
local PIVOT_EPS = 1e-14 -- an LDL^T pivot at most this share of its diagonal = a breakdown
local BEND_REACH = 50 -- m: the reach of the route's bend that sets the spans (spanWeights)
local NORMAL_REACH = 8 -- m: the frame's normals are those of the chord over +-8 m
local ANCHOR_REACH = 0.5 -- m beyond the corridor a previous path still anchors a sample
-- m: beyond the stage-2 anchor, the bounds widened to the previous line's
-- position narrow back over this distance (anchorLine)
local ANCHOR_TAPER = 20
-- m: behind anchor.carS a previous line this much farther out still
-- anchors a sample (GE's straight back extension leaves a bend by about
-- BACK^2 |k| / 2: 2 m at R 25; anchorLine)
local ANCHOR_BACK = 2
-- m: how far beyond a side's hard limit (the road's own room, fearless/line
-- p.rmL / p.rmR, where the width is given) the anchor may still hold the
-- previous line: the chords' sagitta between windows the anchor exists for
local ANCHOR_TOL = 0.05
-- 1/m: a previous line held beyond that limit by h m is released over the
-- sqrt(4 h / ANCHOR_RELEASE_K) m before it (an S-curve of that peak
-- curvature, R 250 m: the line bends in gently, not at the limit's sample)
local ANCHOR_RELEASE_K = 0.004
-- m: a previous line's bound side warm-starts a sample only when that line
-- lies this close to the same bound of the new window (warmSides; the
-- chords' sagitta between windows is a few cm)
local WARM_TOL = 0.15
-- Line choice (stage 2, see the header). SPAN_LINE: mu = SPAN_LINE^(-4) for
-- every sample; 400 m is long against any bend (an R 100 m bend leaves the
-- centre by ~kappa span^2 / 4 = 400 m unbounded, so the bounds decide), yet
-- on a straight the line still returns to the centre within a few hundred
-- metres. The active set adds one bound per solve, and a winding window
-- holds the line on a bound over many samples, so its cap is far higher
-- than in stage 1 (a capped solve is still feasible, just not optimal).
local SPAN_LINE = 400
-- (Module fields, read per solve: a test can lower the cap to force a
-- capped solve, or turn the polish off with LINE_POLISH = 0.)
M.ACTIVE_MAX_LINE = 400
-- Forward and backward sweep pairs of polishCorridor after a capped line
-- solve (0.4.1)
M.LINE_POLISH = 8
local BOUND_TOL = 1e-12 -- m: a sample this close to a bound is on it
-- The line's objective (stage 2, see the header): at most LINE_PASSES
-- solves, the later ones with row weights 1 + (|k| / LINE_KREF)^2 (at most
-- LINE_WMAX) from the last line's curvature. The lap-time proxy that picks
-- among them (lineTime) drives a generic car along each line: corner speed
-- sqrt(LINE_ALAT / |k|) up to LINE_VMAX, braking into and accelerating out
-- of it at LINE_A. Only for choosing the line, not a speed profile (the
-- car's own profile uses its grip and power); without the braking and
-- accelerating cost a lower peak held over more of a bend looked slower.
local LINE_PASSES = 3
local LINE_KREF = 1 / 300
local LINE_WMAX = 10
local LINE_ALAT = 7 -- m/s^2
local LINE_VMAX = 70 -- m/s
local LINE_A = 5 -- m/s^2

local function finite(x)
  return type(x) == "number" and x == x and x > -math.huge and x < math.huge
end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

-- Resampling the current window's material proof on its own segment:
-- an end's own extent, else the smaller of both (none if either has none).
-- fearless/edge outerLaterals caps a flat extent by the current window's.
local function mxBetween(a, b, t)
  if t <= 0 then return a end
  if t >= 1 then return b end
  if a and b then return math.min(a, b) end
  return nil
end

-- Input points with finite coordinates, consecutive duplicates (3D) dropped.
local function cleanInput(pts, defaultHw)
  local out = {}
  for i = 1, #pts do
    local p = pts[i]
    if type(p) == "table" and finite(p.x) and finite(p.y) then
      local z = finite(p.z) and p.z or 0
      local hw = finite(p.hw) and p.hw or defaultHw
      -- hwGiven: the half-width is the road's own (not the default, and not
      -- marked filled in by the window, p.hwGiven == false); fearless/line
      -- widens the line only where it is
      local given = finite(p.hw) and p.hwGiven ~= false
      -- wl, wr: a one-way carriageway's room for a pass (fearless/matext unpack)
      -- lf, lb: the lanes forward and back (fearless/window), carried as
      -- given (nil = unknown) for fearless/line's lane mode
      local last = out[#out]
      if not last then
        out[1] = {x = p.x, y = p.y, z = z, hw = hw, hwGiven = given, lf = p.lf, lb = p.lb, junction = p.junction == true or nil, jlegs = p.jlegs,
          mxL = given and finite(p.mxL) and p.mxL or nil, mxR = given and finite(p.mxR) and p.mxR or nil,
          sxL = given and finite(p.sxL) and p.sxL or nil, sxR = given and finite(p.sxR) and p.sxR or nil,
          wl = given and p.wl or nil, wr = given and p.wr or nil}
      else
        local dx, dy, dz = p.x - last.x, p.y - last.y, z - last.z
        if dx * dx + dy * dy + dz * dz > EPS then
          out[#out + 1] = {x = p.x, y = p.y, z = z, hw = hw, hwGiven = given, lf = p.lf, lb = p.lb,
            junction = p.junction == true or nil, jlegs = p.jlegs, mxL = given and finite(p.mxL) and p.mxL or nil,
            mxR = given and finite(p.mxR) and p.mxR or nil, wl = given and p.wl or nil, wr = given and p.wr or nil,
            sxL = given and finite(p.sxL) and p.sxL or nil, sxR = given and finite(p.sxR) and p.sxR or nil}
        end
      end
    end
  end
  return out
end

-- Uniform 3D arc-length resampling; the exact end point is always last.
-- snaps (sorted u, optional): the uniform sample nearest each (within
-- step / 2, not the first) is moved onto it (a corner arc's branch
-- switches, see cornerEnvelope).
local function resample(src, step, snaps, refs)
  local cum = {0}
  for i = 2, #src do
    local a, b = src[i - 1], src[i]
    local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    cum[i] = cum[i - 1] + sqrt(dx * dx + dy * dy + dz * dz)
  end
  local total = cum[#src]
  -- refs (corner arcs' ends, cornerArcs): the sampling phase locked to
  -- them, so consecutive windows sample a corner at the same places
  -- whatever their start (0.4.3 5c review: the line jumped 1 m under the car
  -- at a 135 deg corner between windows half a step apart). Each stretch up
  -- to a ref is sampled step by step back from it, its first interval
  -- (behind the window's start or the ref before) step / 2 .. 1.5 step;
  -- past the last ref the uniform step from it.
  local places = nil
  if refs then
    places = {0}
    local lo = 0
    for _, r in ipairs(refs) do
      if r - lo > step / 2 and r < total - step / 2 then
        for q = math.ceil((r - lo - step / 2) / step) - 1, 0, -1 do places[#places + 1] = r - q * step end
        lo = r
      end
    end
    local q = 1
    while lo + q * step < total do
      places[#places + 1] = lo + q * step
      q = q + 1
    end
  end
  local out, u = {}, {}
  local seg = 1
  local k = 0
  local sn = 1
  while true do
    local s = k * step
    if places then s = places[k + 1] or total end
    if s >= total - END_MERGE then break end
    if snaps and k > 0 then
      while snaps[sn] and snaps[sn] < s - step / 2 do sn = sn + 1 end
      if snaps[sn] and snaps[sn] <= s + step / 2 and snaps[sn] < total - step / 2 then
        s, sn = snaps[sn], sn + 1
      end
    end
    while seg < #src - 1 and cum[seg + 1] < s do seg = seg + 1 end
    local a, b = src[seg], src[seg + 1]
    local len = cum[seg + 1] - cum[seg]
    local t = len > EPS and clamp((s - cum[seg]) / len, 0, 1) or 0
    out[#out + 1] = {
      x = a.x + (b.x - a.x) * t,
      y = a.y + (b.y - a.y) * t,
      z = a.z + (b.z - a.z) * t,
      hw = a.hw + (b.hw - a.hw) * t,
      -- between two points only when both widths are given
      hwGiven = (t <= 0 and a.hwGiven) or (t >= 1 and b.hwGiven) or (a.hwGiven and b.hwGiven),
    }
    -- lane counts are not interpolated: the segment's start point's (its
    -- end point's at t = 1)
    local lp = t >= 1 and b or a
    out[#out].lf, out[#out].lb = lp.lf, lp.lb
    out[#out].mxL, out[#out].mxR = mxBetween(a.mxL, b.mxL, t), mxBetween(a.mxR, b.mxR, t)
    out[#out].sxL, out[#out].sxR = mxBetween(a.sxL, b.sxL, t), mxBetween(a.sxR, b.sxR, t)
    out[#out].wl, out[#out].wr = mxBetween(a.wl, b.wl, t), mxBetween(a.wr, b.wr, t)
    -- the raw route's 2D arc length (widthMarks; only where marked)
    if a.lam and b.lam then out[#out].lam = a.lam + (b.lam - a.lam) * t end
    u[#out] = s
    k = k + 1
  end
  local e = src[#src]
  out[#out + 1] = {x = e.x, y = e.y, z = e.z, hw = e.hw, hwGiven = e.hwGiven, lf = e.lf, lb = e.lb, lam = e.lam,
    mxL = e.mxL, mxR = e.mxR, sxL = e.sxL, sxR = e.sxR, wl = e.wl, wr = e.wr}
  u[#out] = total
  return out, u
end

-- Corner arcs (0.4.3 5c-A, docs/briefs/v0.4.3-corners.md; opts.cornerArc):
-- at a sharp corner of the raw route (a single 90 deg node, or a few nodes
-- of one turn within 2 NORMAL_REACH) the frame's normals of the chord over
-- +-NORMAL_REACH converge at the kink, so no offset along them rounds it
-- beyond R ~5 m whatever the bounds (case 2 of v0.4.3-diag-junction.md).
-- There the frame's reference follows a fillet arc tangent to both legs
-- instead: the corner's nodes are replaced by arc points before the
-- resampling, so the samples, their chord normals (radial on the arc) and
-- both stages lie on it. dev keeps its meaning, the offset from the raw
-- route along the frame's normal (p = r + dev n, r on the raw route): an
-- arc sample carries a = its own offset (the normal's ray back to the raw
-- polyline), stage 1's and 2's frame offsets are dev - a, and the bounds
-- (offsets from the raw route) become lo - a .. hi - a (solveLine).
-- A corner: a node turning at least CORNER_NODE whose turns within
-- +-NORMAL_REACH sum to CORNER_TURN or more (an R 25 m ring turns ~37 deg
-- over 16 m, R 30 31 deg), with its same-sided neighbours within
-- NORMAL_REACH (one cluster spans at most 2 NORMAL_REACH), the legs = the
-- segments before and after it. The arc's radius is the largest whose
-- apex stays within the room (cornerArc.inset off the legs' narrowest hw,
-- at most cornerArc.apexMax) and whose tangent points stay on the legs (half
-- of a leg between two corners); a function of the route's nodes around
-- the corner only, so consecutive windows give the same arc. A corner whose
-- outgoing leg ends with the window before the arc does is left as it is;
-- one whose incoming leg starts with the window (GE's back part) is
-- clipped there: its arc starts at the window's first point's place on it.
local CORNER_TURN = math.rad(45)
local CORNER_MAX = math.rad(150) -- rad: a sharper turn (a reversal) stays raw
local CORNER_NODE = math.rad(5)
local COLLINEAR = math.rad(1) -- rad: a node turning less lies on its leg's straight line
local ARC_STEP = 0.5 -- m between the arc's points
local ARC_MIN_APEX = 0.2 -- m: a corner with less room stays raw
local NO_WIDTH_HW = 6 -- m: the room of a corner whose nodes carry no width (the edge probe's)
-- A junction's mouth (0.4.7 d2 fix 7, customer 29.11.: "tight" junctions
-- must be cut in time). At a single route node marked junction (a map node
-- merged from the roads meeting there, GE map.lua mergeOverlappingNodes:
-- its radius is the average of their half-widths, not the junction's size)
-- the inner edges of the two legs (each at its own node's hw) meet in a
-- sharp corner, not along the route's offset: the arc may use the wedge
-- between them. Its room is the legs' insets h1, h2 (hw - inset each): the
-- arc stays on the road side of either inset edge line where
-- acos(1 - h1 / R) + acos(1 - h2 / R) >= the turn (an arc point at phi from
-- its start is within h1 of the incoming leg's line while 1 - cos(phi) <=
-- h1 / R, likewise for the outgoing leg from the arc's end); for h1 = h2 = h
-- R = h / (1 - cos(th / 2)), the apex h / cos(th / 2) from the crossing
-- instead of h. Never beyond the legs' own edges; up to MOUTH_MAX only (a
-- sharper turn's node place is less certain); every point of the arc's
-- sweep within its leg's local hw - inset of one leg (Codex review C1), and
-- ca.mouthOk(x, y, n1x, n1y, n2x, n2y) (an arc point and the legs' inner
-- normals) true at each, else today's room (a leg narrower farther out, or
-- the edge probe found a bad edge there). crn.mouth = true where it widened.
local MOUTH_MAX = math.rad(120)
M.CORNER_ARC = true -- false: opts.cornerArc is ignored (tests)

local function turnOf(ax, ay, bx, by)
  -- right-positive, as the path's k
  return math.atan2(-(ax * by - ay * bx), ax * bx + ay * by)
end

-- the route's 2D arc length and node turns
local function nodeTurns(src)
  local m = #src
  local cum, tau = {0}, {}
  for j = 2, m do
    local dx, dy = src[j].x - src[j - 1].x, src[j].y - src[j - 1].y
    cum[j] = cum[j - 1] + sqrt(dx * dx + dy * dy)
  end
  tau[1], tau[m] = 0, 0
  for j = 2, m - 1 do
    tau[j] = turnOf(src[j].x - src[j - 1].x, src[j].y - src[j - 1].y,
      src[j + 1].x - src[j].x, src[j + 1].y - src[j].y)
  end
  return cum, tau
end

-- the corners' node clusters {f, l, sg} and the nodes they take
local function cornerClusters(cum, tau, m)
  local pre = {[0] = 0}
  for j = 1, m do pre[j] = pre[j - 1] + tau[j] end
  local used, out = {}, {}
  local lo, hi = 1, 1
  for j = 2, m - 1 do
    while cum[j] - cum[lo] > NORMAL_REACH do lo = lo + 1 end
    while hi < m and cum[hi + 1] - cum[j] <= NORMAL_REACH do hi = hi + 1 end
    local h = pre[hi] - pre[lo - 1]
    if not used[j] and abs(tau[j]) >= CORNER_NODE and abs(h) >= CORNER_TURN and h * tau[j] > 0 then
      local sg = tau[j] > 0 and 1 or -1
      local function joins(i, near)
        return i >= 2 and i <= m - 1 and not used[i] and tau[i] * sg >= CORNER_NODE
          and abs(cum[i] - cum[near]) <= NORMAL_REACH
      end
      local f, l = j, j
      while joins(f - 1, f) and cum[l] - cum[f - 1] <= 2 * NORMAL_REACH do f = f - 1 end
      while joins(l + 1, l) and cum[l + 1] - cum[f] <= 2 * NORMAL_REACH do l = l + 1 end
      for i = f, l do used[i] = true end
      out[#out + 1] = {f = f, l = l, sg = sg, seed = j}
    end
  end
  return out, used
end

-- The offset a (right-positive) of point (qx, qy) from the raw nodes
-- src[i0..i1] along the right normal (rnx, rny): q - a rn lies on them
-- (the hit nearest q); nil if the normal's line misses them. x0, x1: the
-- first segment's line runs on backwards, the last one's forwards (a leg
-- open at the window's end: its arc's tangent point may lie beyond it).
local function rayOffset(src, i0, i1, qx, qy, rnx, rny, x0, x1)
  local best
  for j = i0, i1 - 1 do
    local a, b = src[j], src[j + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    -- q - t rn = a + w e
    local den = rnx * ey - rny * ex
    if abs(den) > EPS then
      local px, py = a.x - qx, a.y - qy
      local t = (-px * ey + py * ex) / den
      local w = (-rnx * py + rny * px) / den
      local wLo = (x0 and j == i0) and -math.huge or -1e-9
      local wHi = (x1 and j == i1 - 1) and math.huge or 1 + 1e-9
      if w >= wLo and w <= wHi and (not best or abs(t) < abs(best)) then best = t end
    end
  end
  return best
end

-- The arc of radius R of corner cr: its centre, first tangent point and
-- tangent length.
local function arcAt(cr, R)
  local L = R * math.tan(cr.ath / 2)
  local t1x, t1y = cr.vx - L * cr.d1x, cr.vy - L * cr.d1y
  -- the inside's normal of the incoming leg (right for a right turn)
  local inx, iny = cr.sg * cr.d1y, -cr.sg * cr.d1x
  return t1x + R * inx, t1y + R * iny, t1x, t1y, L
end

local function arcPoint(cr, ox, oy, t1x, t1y, phi)
  local psi = -cr.sg * phi -- a right turn rotates clockwise
  local c, s = math.cos(psi), math.sin(psi)
  local vx, vy = t1x - ox, t1y - oy
  return ox + c * vx - s * vy, oy + s * vx + c * vy
end

-- the arc's deepest offset from the raw route (its apex, by its normals)
local function apexOffset(src, cr, R)
  local ox, oy, t1x, t1y = arcAt(cr, R)
  local worst = 0
  for q = 1, 15 do
    local qx, qy = arcPoint(cr, ox, oy, t1x, t1y, cr.ath * q / 16)
    -- the right normal: towards the centre in a right turn
    local rnx, rny = cr.sg * (ox - qx) / R, cr.sg * (oy - qy) / R
    local a = rayOffset(src, cr.i0, cr.i1, qx, qy, rnx, rny, cr.x0, cr.x1)
    if not a then return math.huge end
    worst = max(worst, a * cr.sg)
  end
  return worst
end

-- (73a, Codex review) the arc's farthest point from the raw route
-- src[i0..i1]: each sample's perpendicular distance to its nearest segment
-- (an open leg's line runs on). The road's room c is across the road: at a
-- two-leg crossing the inset edges' corner lies c / cos(th / 2) out on the
-- bisector (apexOffset reads it as c), a chamfered corner's nodes are the
-- road's own centre there.
local function segDist(px, py, a, b, lo, hi)
  local ex, ey = b.x - a.x, b.y - a.y
  local l2 = ex * ex + ey * ey
  local t = l2 > EPS and clamp(((px - a.x) * ex + (py - a.y) * ey) / l2, lo, hi) or 0
  return sqrt((px - a.x - t * ex) ^ 2 + (py - a.y - t * ey) ^ 2)
end

local function apexDist(src, cr, R)
  local ox, oy, t1x, t1y = arcAt(cr, R)
  local worst = 0
  for q = 1, 15 do
    local qx, qy = arcPoint(cr, ox, oy, t1x, t1y, cr.ath * q / 16)
    local best = math.huge
    for j = cr.i0, cr.i1 - 1 do
      local lo = (cr.x0 and j == cr.i0) and -math.huge or 0
      local hi = (cr.x1 and j == cr.i1 - 1) and math.huge or 1
      best = min(best, segDist(qx, qy, src[j], src[j + 1], lo, hi))
    end
    worst = max(worst, best)
  end
  return worst
end

-- the raw route's point at 2D arc length lam (fields as resample's)
local function rawAt(src, cum, lam)
  local m = #src
  local j = 1
  while j < m - 1 and cum[j + 1] < lam do j = j + 1 end
  local a, b = src[j], src[j + 1]
  local len = cum[j + 1] - cum[j]
  local t = len > EPS and clamp((lam - cum[j]) / len, 0, 1) or 0
  local lp = t >= 1 and b or a
  return {z = a.z + (b.z - a.z) * t, hw = a.hw + (b.hw - a.hw) * t,
    hwGiven = (t <= 0 and a.hwGiven) or (t >= 1 and b.hwGiven) or (a.hwGiven and b.hwGiven),
    lf = lp.lf, lb = lp.lb, lam = a.lam and lam or nil}
end

-- The corner of cluster cl, or nil where it stays raw (see above).
local function cornerOf(src, cum, tau, used, cl, inset, apexMax, ca, freeExit)
  local m = #src
  local f, l = cl.f, cl.l
  local i0, i1 = f - 1, l + 1
  local p1, p2, q0, q1 = src[f], src[l], src[i0], src[i1]
  local l1, l2 = cum[f] - cum[i0], cum[i1] - cum[l]
  if l1 <= EPS or l2 <= EPS then return nil end
  local d1x, d1y = (p1.x - q0.x) / l1, (p1.y - q0.y) / l1
  local d2x, d2y = (q1.x - p2.x) / l2, (q1.y - p2.y) / l2
  local th = turnOf(d1x, d1y, d2x, d2y)
  local ath = abs(th)
  if ath < CORNER_TURN or ath > CORNER_MAX or th * cl.sg <= 0 then return nil end
  -- the legs' crossing V: p1 + e1 d1 = p2 - e2 d2
  -- the legs run on over collinear nodes (a turn under `tol`, the leg's
  -- heading within `tol` of its last segment's; not another corner's)
  local function legEnds(tol)
    local j0, j1 = i0, i1
    while j0 > 1 and not used[j0] and abs(turnOf(src[j0].x - src[j0 - 1].x, src[j0].y - src[j0 - 1].y, d1x, d1y))
      < tol do j0 = j0 - 1 end
    while j1 < m and not used[j1] and abs(turnOf(d2x, d2y, src[j1 + 1].x - src[j1].x, src[j1 + 1].y - src[j1].y))
      < tol do j1 = j1 + 1 end
    return j0, j1
  end
  -- the crossing within the legs' straight parts: an extra route point on
  -- a straight leg must not fail it (0.4.3 5c review: a 90 deg cluster 2 m
  -- long fell back to one of its 45 deg nodes, R 11.1 -> 2.4 m); a bend's
  -- legs (a ring's nodes turning a few deg) still do
  local c0, c1 = legEnds(COLLINEAR)
  local cr = d1x * d2y - d1y * d2x
  local wx, wy = p2.x - p1.x, p2.y - p1.y
  local e1, e2 = (wx * d2y - wy * d2x) / cr, -(wx * d1y - wy * d1x) / cr
  if e1 < -0.01 or e2 < -0.01 or e1 > cum[f] - cum[c0] or e2 > cum[c1] - cum[l] then return nil end
  e1, e2 = max(e1, 0), max(e2, 0)
  -- an extra route point near the car must not shorten the tangent length
  -- either (0.4.3 5c review): the legs run on over nodes under CORNER_NODE
  local j0, j1 = legEnds(CORNER_NODE)
  local hwMin = math.huge
  -- (the edge probe's nodes may lack a width: widthMarks' corners only)
  for j = i0, i1 do if finite(src[j].hw) then hwMin = min(hwMin, src[j].hw) end end
  -- none has one: the widest room (fearless/line HW_MAX), so the open legs
  -- do not fit the window's end at R 1000 m
  if hwMin == math.huge then hwMin = NO_WIDTH_HW end
  local c = max(0, hwMin - inset)
  if finite(apexMax) then c = min(c, apexMax) end
  local kMax = finite(ca and ca.kMax) and ca.kMax > 0 and ca.kMax or nil
  if c < ARC_MIN_APEX and not kMax then return nil end
  -- the tangent points stay on the legs: half of one shared with a corner;
  -- a leg that runs to the window's end is open: the arc is fitted to its
  -- line beyond it and only the finished arc is clipped to the window
  -- (cornerArcs), so its radius does not depend on where the window starts
  local open1, open2 = j0 == 1, j1 == m
  local k1, k2 = cum[f] - cum[j0], cum[j1] - cum[l]
  local a1 = used[j0] and k1 / 2 or k1
  local a2 = used[j1] and k2 / 2 or k2
  local crn = {sg = cl.sg, ath = ath, d1x = d1x, d1y = d1y, d2x = d2x, d2y = d2y, vx = p1.x + e1 * d1x,
    vy = p1.y + e1 * d1y, i0 = j0, i1 = j1, f = f, l = l, x0 = open1, x1 = open2}
  local tanh = math.tan(ath / 2)
  local inMax = open1 and math.huge or e1 + a1
  local lMax = min(inMax, open2 and math.huge or e2 + a2)
  local rLo, rHi = max(e1, e2) / tanh, min(lMax / tanh, 1000)
  local R
  if c < ARC_MIN_APEX or rHi < rLo or apexOffset(src, crn, max(rLo, 1e-3)) > c then
    R = nil -- (no road arc: raw, or the car's wide one below)
  elseif apexOffset(src, crn, rHi) <= c then
    R = rHi
  else
    local lo, hi = max(rLo, 1e-3), rHi
    for _ = 1, 40 do
      local mid = (lo + hi) / 2
      if apexOffset(src, crn, mid) <= c then lo = mid else hi = mid end
    end
    R = lo
  end
  -- the car's limit (0.4.5 PG, ca.kMax): a road-limited arc sharper than
  -- the car can steer is the turn's record crn.turn = {k (the road's), kMax,
  -- vx, vy (the legs' crossing), sg, c (the road's apex room), R, cNeed (the
  -- arc of radius 1 / kMax: its apex offset; huge where its tangent points
  -- leave the legs), line (that arc's points, for the ground probe)}; that
  -- arc in the road's place where ca.wide(turn) accepts it (turn.wide: its
  -- inner band was probed). One whose wide arc the window does not hold yet
  -- (an open outgoing leg too short) has no record: the next window's.
  -- the corner's terms for the log (path.corners, 0.4.7 d2 fix 7)
  local junction, jHw = false, nil
  for j = f, l do
    if src[j].junction == true then junction, jHw = true, finite(src[j].hw) and src[j].hw or nil end
  end
  local hws = {}
  for j = i0, i1 do hws[#hws + 1] = finite(src[j].hw) and src[j].hw or -1 end
  crn.hwMin, crn.c, crn.inset, crn.junction, crn.jHw, crn.hws = hwMin, c, inset, junction, jHw, hws
  -- a junction's mouth (see MOUTH_MAX): the legs' own hw, the node's left out
  -- (L3b) a junction's inner corner cut onto proven ground: ca.cutExt(src,
  -- crn, i0, i1) gives the m beyond both legs' given hw on the inner side
  -- that are proven drivable (vown: material + ray-flat extents, no car
  -- there); the mouth's room per leg grows by it (0: today's)
  local cutX = 0
  if junction and f == l and type(ca) == "table" and type(ca.cutExt) == "function" then
    local okCall, e = pcall(ca.cutExt, src, crn, i0, i1)
    if okCall and finite(e) and e > 0 then cutX = e end
  end
  crn.cut = cutX > 0 and cutX or nil
  if junction and f == l and ath <= MOUTH_MAX and finite(q0.hw) and finite(q1.hw) and rHi >= rLo then
    local h1, h2 = q0.hw + cutX - inset, q1.hw + cutX - inset
    if finite(apexMax) then h1, h2 = min(h1, apexMax), min(h2, apexMax) end
    local function fits(r)
      return math.acos(max(-1, 1 - h1 / r)) + math.acos(max(-1, 1 - h2 / r)) >= ath - 1e-9
    end
    if h1 >= ARC_MIN_APEX and h2 >= ARC_MIN_APEX and fits(max(rLo, 1e-3)) then
      local Rm = rHi
      if not fits(rHi) then
        local lo, hi = max(rLo, 1e-3), rHi
        for _ = 1, 40 do
          local mid = (lo + hi) / 2
          if fits(mid) then lo = mid else hi = mid end
        end
        Rm = lo
      end
      if not R or Rm > R + 1e-6 then
        -- the whole sweep (0.4.7 Codex review C1: the neighbours' hw gave a
        -- 6 m wide mouth's radius whose arc reached a stretch narrowed to
        -- 2.5 m, 1.89 m beyond both legs): every arc point within its leg's
        -- local hw - inset (the raw route's at the point's foot on that leg;
        -- the junction node's own hw left out) of one leg's line, and no bad
        -- edge record there (ca.mouthOk); else today's arc
        local mOk = type(ca) == "table" and type(ca.mouthOk) == "function" and ca.mouthOk or nil
        local function legHw(lam, q)
          if lam >= cum[i0] and lam <= cum[i1] then return q.hw end
          local j = 1
          while j < m - 1 and cum[j + 1] < lam do j = j + 1 end
          local ha, hb = src[j].hw, src[j + 1].hw
          if not (finite(ha) and finite(hb)) then return nil end
          local len = cum[j + 1] - cum[j]
          return ha + (hb - ha) * (len > EPS and clamp((lam - cum[j]) / len, 0, 1) or 0)
        end
        local function within(off, hw)
          if not finite(hw) then return false end
          local h = hw + cutX - inset
          if finite(apexMax) then h = min(h, apexMax) end
          return off <= h + 1e-6
        end
        local ox, oy, t1x, t1y = arcAt(crn, Rm)
        local Lm = Rm * tanh
        local nS = max(8, math.ceil(Rm * ath / ARC_STEP))
        local ok = true
        for q = 0, nS do
          local phi = ath * q / nS
          local x1, x2 = Lm - Rm * math.sin(phi), Lm - Rm * math.sin(ath - phi)
          local in1 = x1 >= -1e-6 and within(Rm * (1 - math.cos(phi)), legHw(cum[f] + e1 - x1, q0))
          local in2 = not in1 and x2 >= -1e-6 and within(Rm * (1 - math.cos(ath - phi)), legHw(cum[l] - e2 + x2, q1))
          if not (in1 or in2) then ok = false break end
          if mOk then
            local px, py = arcPoint(crn, ox, oy, t1x, t1y, phi)
            local okCall, res = pcall(mOk, px, py, cl.sg * d1y, -cl.sg * d1x, cl.sg * d2y, -cl.sg * d2x)
            if not (okCall and res == true) then ok = false break end
          end
        end
        if ok then R, crn.mouth = Rm, true end
      end
    end
  end
  -- (73a, 0.4.18 log 003251) the road's own radius for the car's limit: the
  -- largest arc within the room c across the road (apexDist), its room from
  -- the narrowest node its tangent span reaches (Codex review). The driving
  -- line's reference arc R above stays (its bounds and windows are tuned to
  -- it; the solved line rounds it within the bounds); a turn the road can
  -- hold within kMax gets no record, no stop, no turn_room.
  -- (Codex re-review) only where the reference arc exists: a raw corner
  -- keeps its record (no line rounds it for the car)
  local Rt = R
  if kMax and R and 1 / R > kMax * (1 + 1e-6) then
    local function arcR(cc)
      if cc < ARC_MIN_APEX or rHi < rLo or apexDist(src, crn, max(rLo, 1e-3)) > cc then return nil end
      if apexDist(src, crn, rHi) <= cc then return rHi end
      local lo, hi = max(rLo, 1e-3), rHi
      for _ = 1, 40 do
        local mid = (lo + hi) / 2
        if apexDist(src, crn, mid) <= cc then lo = mid else hi = mid end
      end
      return lo
    end
    local hT, cT = hwMin, c
    Rt = arcR(cT)
    for _ = 1, 3 do
      if not Rt then break end
      local LR = Rt * tanh
      local la, lb = cum[f] - (LR - e1), cum[l] + (LR - e2)
      local hn = hT
      for j = 1, m do
        if cum[j] >= la - 1e-6 and cum[j] <= lb + 1e-6 and finite(src[j].hw) then hn = min(hn, src[j].hw) end
      end
      -- (and the span's ends, interpolated: a narrow node just beyond them)
      for _, lam in ipairs({max(la, 0), min(lb, cum[m])}) do
        local hl = rawAt(src, cum, lam).hw
        if finite(hl) then hn = min(hn, hl) end
      end
      if hn >= hT - 1e-3 then break end
      hT = hn
      cT = max(0, hT - inset)
      if finite(apexMax) then cT = min(cT, apexMax) end
      Rt = arcR(cT)
    end
    -- (never tighter than the reference arc)
    if R and (not Rt or Rt < R) then Rt = R end
    crn.Rt = Rt
  end
  local tw, sharedExit
  if kMax and (not Rt or 1 / Rt > kMax * (1 + 1e-6)) then
    local Rk = 1 / kMax
    local Lk = Rk * tanh
    if not (open2 and Lk - e2 > k2) then
      local ok = Rk <= rHi
      -- (q88) A shallow node can belong to a downstream corner candidate
      -- that produces no arc. Its half of the straight exit is then free
      -- for a wide, ground-probed arc. Keep the tangent on the measured leg.
      if not ok and used[j1] and Rk >= rLo and Rk <= 1000 and Lk <= min(inMax, e2 + k2) then
        if freeExit == j1 then ok = true else sharedExit = j1 end
      end
      tw = {k = Rt and 1 / Rt or math.huge, kMax = kMax, vx = crn.vx, vy = crn.vy, sg = cl.sg, c = c, R = Rk, hw = hwMin,
        cNeed = ok and apexOffset(src, crn, Rk) or math.huge, d1x = d1x, d1y = d1y, d2x = d2x, d2y = d2y}
      -- the road arc's start (the corner node where it has none): a stop
      -- before a turn whose wide arc is not driven is taken there
      local LR = R and R * tanh or e1
      local ra = rawAt(src, cum, max(cum[f] - (LR - e1), 0))
      tw.ax, tw.ay, tw.az = crn.vx - LR * d1x, crn.vy - LR * d1y, ra.z
      if finite(tw.cNeed) then
        local ox, oy, t1x, t1y = arcAt(crn, Rk)
        local lam1 = cum[f] - (Lk - e1)
        local nArc = max(2, math.ceil(Rk * ath / ARC_STEP))
        tw.line = {}
        -- (ca.extIn / ca.extOut m: the band runs on along the legs, the
        -- straight leg's length at most: lineIn, lineOut, extIn, extOut)
        local xIn = min(finite(ca.extIn) and ca.extIn or 0, max(0, k1 - (Lk - e1)))
        local xOut = min(finite(ca.extOut) and ca.extOut or 0, open2 and math.huge or max(0, k2 - (Lk - e2)))
        tw.extIn, tw.extOut, tw.lineIn, tw.lineOut = xIn, xOut, {}, {}
        -- (D fix 1) the swept area's span on the route's 2D arc length
        -- (cornerArcs turns it into tw.sA / tw.sB on the raw route's s, the
        -- frame of the corner spans' sA / sB and of vown cornerClear)
        tw.lamA, tw.lamB = lam1 - xIn, lam1 + 2 * Lk + xOut
        for q = math.ceil(xIn), 1, -1 do
          local d = xIn * q / math.ceil(xIn)
          local r = rawAt(src, cum, max(lam1 - d, 0))
          tw.lineIn[#tw.lineIn + 1] = {x = t1x - d * d1x, y = t1y - d * d1y, z = r.z}
        end
        for q = 0, nArc do
          local x, y = arcPoint(crn, ox, oy, t1x, t1y, ath * q / nArc)
          local r = rawAt(src, cum, max(lam1 + 2 * Lk * q / nArc, 0))
          tw.line[#tw.line + 1] = {x = x, y = y, z = r.z}
        end
        local t2 = tw.line[#tw.line]
        for q = 1, math.ceil(xOut) do
          local d = xOut * q / math.ceil(xOut)
          local r = rawAt(src, cum, lam1 + 2 * Lk + d)
          tw.lineOut[#tw.lineOut + 1] = {x = t2.x + d * d2x, y = t2.y + d * d2y, z = r.z}
        end
        if type(ca.wide) == "function" and ca.wide(tw) == true then R, tw.wide = Rk, true end
      end
      crn.turn = tw
    end
  end
  if not R then return nil, tw, sharedExit end
  local L = R * tanh
  -- the window ends before the arc does: left as it is (the next window has it)
  if open2 and L - e2 > k2 then return nil, tw, sharedExit end
  crn.R, crn.L = R, L
  crn.lam1, crn.lam2 = cum[f] - (L - e1), cum[l] + (L - e2)
  return crn, tw, sharedExit
end


-- The corners of the route src (nodeTurns' cum, tau) for an arc inset
-- (m) and apexMax (m, optional): cornerOf's per cluster, a cluster too
-- spread for its room as its sharpest node alone (the others as its
-- neighbours' corners, half legs), in route order without overlaps.
local function cornerList(src, cum, tau, inset, apexMax, ca)
  local cls, used = cornerClusters(cum, tau, #src)
  local function buildCorner(cl, freeExit)
    local crn, tw, sharedExit = cornerOf(src, cum, tau, used, cl, inset, apexMax, ca, freeExit)
    if not crn and cl.l > cl.f then
      local sh = cl.seed
      for i = cl.f, cl.l do if abs(tau[i]) > abs(tau[sh]) then sh = i end end
      local tw2, exit2
      crn, tw2, exit2 = cornerOf(src, cum, tau, used, {f = sh, l = sh, sg = cl.sg}, inset, apexMax, ca, freeExit)
      if tw2 then tw, sharedExit = tw2, exit2 end
    end
    return crn, tw, sharedExit
  end
  -- (q88) Resolve neighbours before allowing a wide arc to use their share.
  local arcs, records, sharedExits, unused = {}, {}, {}, {}
  for i, cl in ipairs(cls) do
    local crn, tw, sharedExit = buildCorner(cl)
    arcs[i], records[i], sharedExits[i] = crn, tw, sharedExit
    if not crn and not tw then unused[cl.f] = true end
  end
  local list, lastLam, turns = {}, -math.huge, {}
  for i, cl in ipairs(cls) do
    local crn, tw = arcs[i], records[i]
    local exit = sharedExits[i]
    if exit and unused[exit] then crn, tw = buildCorner(cl, exit) end
    if tw then turns[#turns + 1] = tw end
    if crn and crn.lam1 >= lastLam then
      list[#list + 1] = crn
      lastLam = crn.lam2
    end
  end
  return list, turns
end

-- The route with its corners' nodes replaced by their arcs, and the
-- corners {uA, uB (the arc's span on the new route's 3D arc length, as
-- resample's u), i0, i1, src (the raw nodes)}; src itself and nil without one.
local function cornerArcs(src, ca)
  local m = #src
  if m < 3 or type(ca) ~= "table" or not M.CORNER_ARC then return src, nil end
  local cum, tau = nodeTurns(src)
  local list, turns = cornerList(src, cum, tau, finite(ca.inset) and ca.inset or 0, ca.apexMax, ca)
  if #turns == 0 then turns = nil end
  -- (D fix 1) the turns' swept areas on the raw route's 3D s (as raw3 below)
  for _, tw in ipairs(turns or {}) do
    if finite(tw.lamA) and finite(tw.lamB) then
      local function s3(lam)
        local s, j = 0, 1
        while j < m - 1 and cum[j + 1] < lam do
          local a, b = src[j], src[j + 1]
          s = s + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
          j = j + 1
        end
        local a, b = src[j], src[j + 1]
        local len = cum[j + 1] - cum[j]
        local d3 = sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
        return s + (len > EPS and clamp((lam - cum[j]) / len, 0, 1) or 0) * d3
      end
      tw.sA, tw.sB = s3(tw.lamA), s3(tw.lamB)
    end
  end
  if #list == 0 then return src, nil, turns end
  local out, spans = {}, {}
  local j = 1
  for _, crn in ipairs(list) do
    while j <= m and cum[j] < crn.lam1 - 1e-6 do
      out[#out + 1] = src[j]
      j = j + 1
    end
    local lamS = max(crn.lam1, 0)
    local phi0 = crn.ath * (lamS - crn.lam1) / (crn.lam2 - crn.lam1)
    local ox, oy, t1x, t1y = arcAt(crn, crn.R)
    -- the arc's points at fixed angles from its (unclipped) start, so a
    -- clipped arc keeps the rest of its points (and the samples locked to
    -- its end, resample, the same frame) whatever the window's start
    local nArc = max(2, math.ceil(crn.R * crn.ath / ARC_STEP))
    local phis = {phi0}
    for q = 1, nArc - 1 do
      local phi = crn.ath * q / nArc
      if phi > phi0 + 1e-3 * crn.ath / nArc then phis[#phis + 1] = phi end
    end
    phis[#phis + 1] = crn.ath
    local kA = #out + 1
    for _, phi in ipairs(phis) do
      local x, y = arcPoint(crn, ox, oy, t1x, t1y, phi)
      local r = rawAt(src, cum, crn.lam1 + (crn.lam2 - crn.lam1) * phi / crn.ath)
      r.x, r.y = x, y
      out[#out + 1] = r
    end
    -- the branch switches of a (cornerEnvelope): where the arc's radius
    -- through a corner node meets it (phi along the arc)
    local tips = {}
    local vx, vy = t1x - ox, t1y - oy
    for i = crn.f, crn.l do
      local wx, wy = src[i].x - ox, src[i].y - oy
      local phi = -crn.sg * math.atan2(vx * wy - vy * wx, vx * wx + vy * wy)
      if phi > phi0 and phi < crn.ath then tips[#tips + 1] = phi end
    end
    spans[#spans + 1] = {kA = kA, kB = #out, i0 = crn.i0, i1 = crn.i1, x0 = crn.x0, x1 = crn.x1, src = src, R = crn.R,
      th = crn.ath * crn.sg, tips = tips, phis = phis, lamA = lamS, lamB = crn.lam2, turn = crn.turn,
      sg = crn.sg, hwMin = crn.hwMin, c = crn.c, inset = crn.inset, junction = crn.junction, jHw = crn.jHw,
      hws = crn.hws, mouth = crn.mouth}
    while j <= m and cum[j] <= crn.lam2 + 1e-6 do j = j + 1 end
  end
  while j <= m do
    out[#out + 1] = src[j]
    j = j + 1
  end
  -- the spans on the new route's arc length (3D, as resample measures it)
  local c3 = {0}
  for i = 2, #out do
    local a, b = out[i - 1], out[i]
    local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    c3[i] = c3[i - 1] + sqrt(dx * dx + dy * dy + dz * dz)
  end
  -- and on the raw route's (3D, as a raw path's s: the anchor's, uOfRaw)
  local r3 = {0}
  for i = 2, m do
    local a, b = src[i - 1], src[i]
    local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    r3[i] = r3[i - 1] + sqrt(dx * dx + dy * dy + dz * dz)
  end
  local function raw3(lam)
    local j = 1
    while j < m - 1 and cum[j + 1] < lam do j = j + 1 end
    local len = cum[j + 1] - cum[j]
    return r3[j] + (len > EPS and clamp((lam - cum[j]) / len, 0, 1) or 0) * (r3[j + 1] - r3[j])
  end
  for _, sp in ipairs(spans) do
    sp.uA, sp.uB = c3[sp.kA], c3[sp.kB]
    sp.sA, sp.sB = raw3(sp.lamA), raw3(sp.lamB)
    -- a tip's place: along its arc piece (the points' phis)
    for q, phi in ipairs(sp.tips) do
      local ph = sp.phis
      local r = 1
      while r < #ph - 1 and ph[r + 1] < phi do r = r + 1 end
      local ua, ub = c3[sp.kA + r - 1], c3[sp.kA + r]
      sp.tips[q] = ua + (ub - ua) * (phi - ph[r]) / (ph[r + 1] - ph[r])
    end
  end
  return out, spans, turns
end

-- The arc length u on the route with the corners' arcs (cornerArcs) of a
-- place s m along the raw route: an anchor's carS, fromS and untilS are a
-- raw path's (vown anchorFor), the arc is shorter (R (2 tan(th / 2) - th),
-- 3.7 m at a 90 deg corner of R 8.7 m), so a sample ahead of the car would
-- count as behind it (0.4.3 5c review). Linear over an arc's span, as its
-- fields are taken from the raw route (rawAt); shifted by the arcs before.
local function uOfRaw(spans, s)
  local sh = 0
  for _, sp in ipairs(spans) do
    if s < sp.sA then return s + sh end
    if s <= sp.sB then
      return sp.sB > sp.sA and sp.uA + (s - sp.sA) * (sp.uB - sp.uA) / (sp.sB - sp.sA) or sp.uA
    end
    sh = sp.uB - sp.sB
  end
  return s + sh
end

-- The inverse (0.4.7 Codex review M4): the raw route's s of the place u m
-- along the route with the arcs. The samples' p.sr (path.build, set where
-- the window has corner arcs): the meeting zone, the meeting's stretch and
-- the way in are on the raw route's s (vown), an arc's p.s is shorter.
local function rawOfU(spans, x)
  local sh = 0
  for _, sp in ipairs(spans) do
    if x < sp.uA then return x - sh end
    if x <= sp.uB then
      return sp.uB > sp.uA and sp.sA + (x - sp.uA) * (sp.sB - sp.sA) / (sp.uB - sp.uA) or sp.sA
    end
    sh = sp.uB - sp.sB
  end
  return x - sh
end

-- The frame offsets a (see above) of the samples on a corner's arc: the
-- ray of their frame normal back to the raw nodes; nil without corners.
local function cornerOffsets(spans, u, rx, ry, nx, ny)
  if not spans then return nil end
  local a = {}
  for i = 1, #u do a[i] = 0 end
  for _, sp in ipairs(spans) do
    for i = 1, #u do
      if u[i] >= sp.uA - 1e-9 and u[i] <= sp.uB + 1e-9 then
        local t = rayOffset(sp.src, sp.i0, sp.i1, rx[i], ry[i], nx[i], ny[i], sp.x0, sp.x1)
        if t then a[i] = t end
      end
    end
  end
  return a
end

-- The bounds' frame offsets between the samples (0.4.3 5c review): a is
-- the ray offset from the raw polyline, which turns from one raw segment to
-- the next with a kink (its peak at a 90 deg node: R (sec 45 deg - 1))
-- wherever the frame's normal passes a raw node, and that peak falls
-- between the uniform samples at one sampling phase and on one at the
-- next. Bounds checked only at the samples let the line between them pass
-- the room by up to the peak's height (0.6 m at a 90 deg node), and the next
-- window's sample on the peak then released the anchor: the line jumped
-- under the car. aLo, aHi: a widened per sample by the most a leaves the
-- chord between two samples' a over the intervals on either side (sampled
-- at the raw nodes' crossings and at 8 points), so a line within lo - aLo
-- .. hi - aHi at the samples is within lo .. hi between them as well and
-- the bounds no longer depend on the phase. nil without corners.
local function cornerEnvelope(spans, u, rx, ry, nx, ny, a)
  if not spans then return nil, nil end
  local n = #u
  local dLo, dHi = {}, {}
  for i = 1, n do dLo[i], dHi[i] = 0, 0 end
  local function offsetAt(sp, i, t)
    local qx, qy = rx[i] + (rx[i + 1] - rx[i]) * t, ry[i] + (ry[i + 1] - ry[i]) * t
    local mx, my = nx[i] + (nx[i + 1] - nx[i]) * t, ny[i] + (ny[i + 1] - ny[i]) * t
    local l = sqrt(mx * mx + my * my)
    if l <= EPS then return nil end
    return rayOffset(sp.src, sp.i0, sp.i1, qx, qy, mx / l, my / l, sp.x0, sp.x1)
  end
  for _, sp in ipairs(spans) do
    for i = 1, n - 1 do
      if u[i] >= sp.uA - 1e-9 and u[i + 1] <= sp.uB + 1e-9 then
        local ts = {}
        for q = 1, 7 do ts[#ts + 1] = q / 8 end
        -- where the normal's line passes raw node j: (N - P(t)) x n(t) = 0,
        -- P and n linear in t (a quadratic)
        local px, py, ex, ey = rx[i], ry[i], rx[i + 1] - rx[i], ry[i + 1] - ry[i]
        local mx, my, fx, fy = nx[i], ny[i], nx[i + 1] - nx[i], ny[i + 1] - ny[i]
        for j = sp.i0 + 1, sp.i1 - 1 do
          local wx, wy = sp.src[j].x - px, sp.src[j].y - py
          local A = wx * my - wy * mx
          local B = wx * fy - wy * fx - (ex * my - ey * mx)
          local C = -(ex * fy - ey * fx)
          if abs(C) > EPS then
            local disc = B * B - 4 * A * C
            if disc >= 0 then
              local r = sqrt(disc)
              ts[#ts + 1] = (-B + r) / (2 * C)
              ts[#ts + 1] = (-B - r) / (2 * C)
            end
          elseif abs(B) > EPS then
            ts[#ts + 1] = -A / B
          end
        end
        for _, t in ipairs(ts) do
          if t > 0 and t < 1 then
            local at = offsetAt(sp, i, t)
            if at then
              local ch = a[i] + (a[i + 1] - a[i]) * t
              dHi[i] = max(dHi[i], at - ch)
              dLo[i] = max(dLo[i], ch - at)
            end
          end
        end
      end
    end
  end
  local aLo, aHi = {}, {}
  for i = 1, n do
    local hiW = max(dHi[i], i > 1 and dHi[i - 1] or 0)
    local loW = max(dLo[i], i > 1 and dLo[i - 1] or 0)
    aLo[i], aHi[i] = a[i] - loW, a[i] + hiW
  end
  return aLo, aHi
end

-- The legs of a route's corners and junctions (0.4.3 5c-B, docs/briefs/
-- v0.4.3-corners.md) for fearless/line's widths and fearless/edge: a
-- corner (cornerArcs' corners with the whole width as the room: the same
-- with or without an arc) is split at its sharpest node, a
-- junction point (junction = true, not the route's ends) is a split of its
-- own. line.narrowed's sliding minimum stays within one leg, so a narrower
-- road's hw is not carried across the split onto the other road (BOUND_SLOPE
-- still tapers the bounds into it), and a split node never widens the hw
-- of its segments (a junction node's large radius is the junction: the
-- segment's other end where narrower). A minor junction is no split (q114,
-- window flares: a side road narrower than the road driven leaves the line as
-- without it). A function of the route's nodes
-- only: path.build and the edge probe (its own resampling of the same
-- nodes) mark the same legs. Samples get leg (an index, the same on one
-- leg), hwN (the hw for the narrowing where it is less than hw), cnr (true
-- within CORNER_NEAR of a corner's nodes: no search extra, fearless/edge
-- outsideExtra) and cgeo (within NORMAL_REACH: the corner's legs
-- {split, p1x, p1y, d1x, d1y, p2x, p2y, d2x, d2y}, the incoming leg's line
-- through its last node p1, the outgoing one's through its first node p2,
-- for fearless/edge's query at the corner) with cpos (m along the route
-- from the split, + past it). nil without a corner or a
-- junction (nothing marked: bit for bit as before).
-- m: no search extra this close to a corner's nodes: the bounds' BOUND_SLOPE
-- taper gives SEARCH_EXTRA (0.65 m) back over another ~10 m, so it is gone
-- within ~20 m of the corner (case 1's approach: 0.93 on the coming turn's
-- inside, 1.58 without)
M.CORNER_NEAR = 30

function M.widthMarks(src)
  local m = type(src) == "table" and #src or 0
  if m < 2 then return nil end
  local cum, tau = nodeTurns(src)
  local bars, corners, isBar = {}, {}, {}
  if m >= 3 then
    -- cornerArcs' corners with the whole width as the room (inset 0)
    for _, crn in ipairs(cornerList(src, cum, tau, 0, nil)) do
      local f, l = crn.f, crn.l
      local p1, p2 = src[f], src[l]
      local sh = f
      for i = f, l do if abs(tau[i]) > abs(tau[sh]) then sh = i end end
      isBar[sh] = true
      bars[#bars + 1] = cum[sh]
      corners[#corners + 1] = {lo = cum[f], hi = cum[l], split = cum[sh], p1x = p1.x, p1y = p1.y, p1z = p1.z,
        d1x = crn.d1x, d1y = crn.d1y, p2x = p2.x, p2y = p2.y, d2x = crn.d2x, d2y = crn.d2y}
    end
  end
  for j = 2, m - 1 do
    if not isBar[j] and WIN.flares(src, j) then
      isBar[j] = true
      bars[#bars + 1] = cum[j]
    end
  end
  if #bars == 0 then return nil end
  table.sort(bars)
  -- a segment between two split nodes (two junction nodes in a row: a
  -- junction's radius at both ends) has no road width of its own there: the
  -- narrower of the nearest other nodes' on either side (0.4.3 5c review)
  local pairHw = {}
  for j = 1, m - 1 do
    if isBar[j] and isBar[j + 1] then
      local w = math.huge
      local a, b = j - 1, j + 2
      while a >= 1 and isBar[a] do a = a - 1 end
      while b <= m and isBar[b] do b = b + 1 end
      if a >= 1 and finite(src[a].hw) then w = min(w, src[a].hw) end
      if b <= m and finite(src[b].hw) then w = min(w, src[b].hw) end
      if w < math.huge then pairHw[j] = w end
    end
  end
  return {src = src, cum = cum, bars = bars, corners = corners, isBar = isBar, pairHw = pairHw}
end

-- The corners' arc spans of the route nodes src for the opts.cornerArc ca
-- (path.build's own, cornerArcs: lamA / lamB on widthMarks' 2D arc length,
-- sA / sB on the raw route's s), without a build: vown's closed lane
-- windows (no arc in their frame) time their corners on the same arcs as
-- an open build (stop-047 L-M1). nil without a corner.
function M.cornerSpans(src, ca)
  if type(src) ~= "table" or #src < 3 or type(ca) ~= "table" then return nil end
  local okCall, _, spans = pcall(cornerArcs, src, ca)
  return okCall and spans or nil
end

-- The turn records (cornerOf's crn.turn, see there) of the route nodes src
-- for the opts.cornerArc ca (its kMax), without a build: vown's lane
-- windows plan a sharp turn's wide arc before their line may drive it
-- (0.4.10 39b). nil without one.
function M.cornerTurns(src, ca)
  if type(src) ~= "table" or #src < 3 or type(ca) ~= "table" then return nil end
  local okCall, _, _, turns = pcall(cornerArcs, src, ca)
  return okCall and turns and #turns > 0 and turns or nil
end

-- Marks the samples pts (in route order) of widthMarks mk (see above);
-- lamOf(q) = a sample's 2D arc length along mk's route nodes (nil: left
-- unmarked).
function M.markSamples(mk, pts, lamOf)
  local src, cum, bars, isBar = mk.src, mk.cum, mk.bars, mk.isBar
  local m, j = #src, 1
  for _, q in ipairs(pts) do
    local lam = lamOf(q)
    if finite(lam) then
      local leg = 0
      for _, b in ipairs(bars) do if lam >= b - 1e-6 then leg = leg + 1 end end
      q.leg = leg
      while j < m - 1 and cum[j + 1] <= lam do j = j + 1 end
      while j > 1 and cum[j] > lam do j = j - 1 end
      if isBar[j] ~= isBar[j + 1] then
        local o = isBar[j] and src[j + 1] or src[j]
        if finite(o.hw) and finite(q.hw) and o.hw < q.hw then q.hwN = o.hw end
      elseif isBar[j] then
        local w = mk.pairHw and mk.pairHw[j]
        if w and finite(q.hw) and w < q.hw then q.hwN = w end
      end
      for _, c in ipairs(mk.corners) do
        if lam >= c.lo - M.CORNER_NEAR and lam <= c.hi + M.CORNER_NEAR then q.cnr = true end
        if lam >= c.lo - NORMAL_REACH and lam <= c.hi + NORMAL_REACH then q.cgeo, q.cpos = c, lam - c.split end
      end
    end
  end
end

-- Laplacian smoothing of one field, endpoints fixed (Jacobi iterations):
-- p_i <- p_i + 0.5 (m_i - p_i). m_i is the neighbours' average weighted by the
-- resampling parameter u, which is the plain average for the uniform spacing
-- and keeps lines and constant slopes exact next to the short last spacing.
local function smoothField(pts, u, field, iter)
  local n = #pts
  if n < 3 then return end
  local new = {}
  for _ = 1, iter do
    for i = 2, n - 1 do
      local h1, h2 = u[i] - u[i - 1], u[i + 1] - u[i]
      local c = pts[i][field]
      local m = (h2 * pts[i - 1][field] + h1 * pts[i + 1][field]) / (h1 + h2)
      new[i] = c + 0.5 * (m - c)
    end
    for i = 2, n - 1 do pts[i][field] = new[i] end
  end
end

-- Signed Menger curvature of three xy points (right-positive), 1/m.
local function mengerXY(ax, ay, bx, by, cx, cy)
  local abx, aby = bx - ax, by - ay
  local bcx, bcy = cx - bx, cy - by
  local acx, acy = cx - ax, cy - ay
  local den = sqrt((abx * abx + aby * aby) * (bcx * bcx + bcy * bcy) * (acx * acx + acy * acy))
  if den < 1e-12 then return 0 end
  local cross = abx * bcy - aby * bcx -- > 0 = left turn
  return -2 * cross / den
end

local function menger(a, b, c) return mengerXY(a.x, a.y, b.x, b.y, c.x, c.y) end

-- Per-sample weights mu_j = span_j^(-2p) of the corridor energy (see
-- solveCorridor). Where the route starts to bend by kappa, the energy rounds
-- the step in curvature off over the span and leaves the route by about
-- kappa span^2 / 4, so there the span shrinks to sqrt(4 c / kappa): the line
-- stays about within the corridor and only a few samples reach its edge
-- (each one costs a solve; a hairpin with the full span would clamp most of
-- its samples). Spans shrink only for R < ~1 km sideways (R 1.5 km keeps the
-- full span, so jitter there is smoothed as on a straight). kappa:
-- bend(a, i, b), the route's bend over
-- +-k samples, its largest within +-k (a choice of smoothing strength only;
-- the speed limits come from the smoothed line itself).
local function spanWeights(n, bend, c, span, p, k)
  local km, mu = {}, {}
  for i = 1, n do km[i] = abs(bend(max(1, i - k), i, min(n, i + k))) end
  for i = 1, n do
    local kap = 0
    for j = max(1, i - k), min(n, i + k) do if km[j] > kap then kap = km[j] end end
    local sp = kap > 0 and min(span, sqrt(4 * c / kap)) or span
    mu[i] = sp ^ (-2 * p)
  end
  return mu
end

-- Solves the symmetric banded system K x = b, K[k][i] = K(i, i + k) for
-- k = 0..q, with x_i = known[i] where given: those rows and columns become
-- the identity and their columns move to the right-hand side, so K stays
-- symmetric positive definite and a banded LDL^T (no pivoting) solves it in
-- O(m q^2). Returns nil when a pivot breaks down (a degenerate parameter,
-- e.g. samples on one xy point: the height's h steps are ~0).
local function bandSolve(m, q, K, b, known)
  local function a(i, j) -- the modified K(i, j), j >= i
    if known[i] or known[j] then return i == j and 1 or 0 end
    return K[j - i][i]
  end
  local r = {}
  for i = 1, m do
    if known[i] then
      r[i] = known[i]
    else
      local v = b[i]
      for k = 1, q do
        if i - k >= 1 and known[i - k] then v = v - K[k][i - k] * known[i - k] end
        if i + k <= m and known[i + k] then v = v - K[k][i] * known[i + k] end
      end
      r[i] = v
    end
  end
  local D, L = {}, {} -- L[k][i] = L(i, i - k)
  for k = 1, q do L[k] = {} end
  for i = 1, m do
    for k = q, 1, -1 do
      local j = i - k
      if j >= 1 then
        local v = a(j, i)
        for t = max(1, i - q), j - 1 do v = v - L[i - t][i] * L[j - t][j] * D[t] end
        L[k][i] = v / D[j]
      end
    end
    local di = a(i, i)
    for k = 1, q do if i - k >= 1 then di = di - L[k][i] * L[k][i] * D[i - k] end end
    if not (finite(di) and di > PIVOT_EPS * abs(a(i, i))) then return nil end
    D[i] = di
  end
  for i = 1, m do
    for k = 1, q do if i - k >= 1 then r[i] = r[i] - L[k][i] * r[i - k] end end
  end
  local x = {}
  for i = m, 1, -1 do
    local v = r[i] / D[i]
    for k = 1, q do if i + k <= m then v = v - L[k][i + k] * x[i + k] end end
    if not finite(v) then return nil end
    x[i] = v
  end
  return x
end

-- bandSolve for q = 2, unrolled (the line choice's active set solves it
-- up to a few hundred times per window; the generic one spends most of its
-- time in the a(i, j) closure). The same factorisation, not bit-identical.
local function bandSolve2(m, _, K, b, known)
  local K0, K1, K2 = K[0], K[1], K[2]
  local r = {}
  for i = 1, m do
    local ki = known[i]
    if ki then
      r[i] = ki
    else
      local v = b[i]
      local k1, k2 = known[i - 1], known[i - 2]
      if k1 then v = v - K1[i - 1] * k1 end
      if k2 then v = v - K2[i - 2] * k2 end
      k1, k2 = known[i + 1], known[i + 2]
      if k1 and i + 1 <= m then v = v - K1[i] * k1 end
      if k2 and i + 2 <= m then v = v - K2[i] * k2 end
      r[i] = v
    end
  end
  -- A(i, i - 1) and A(i, i - 2) of the modified matrix, L1[i] = L(i, i - 1),
  -- L2[i] = L(i, i - 2)
  local D, L1, L2 = {}, {}, {}
  for i = 1, m do
    local ki = known[i]
    local a2, a1, a0
    if i >= 3 then a2 = (ki or known[i - 2]) and 0 or K2[i - 2] end
    if i >= 2 then a1 = (ki or known[i - 1]) and 0 or K1[i - 1] end
    a0 = ki and 1 or K0[i]
    local di = a0
    if a2 then
      local l2 = a2 / D[i - 2]
      L2[i] = l2
      di = di - l2 * l2 * D[i - 2]
      a1 = a1 - l2 * L1[i - 1] * D[i - 2]
    end
    if a1 then
      local l1 = a1 / D[i - 1]
      L1[i] = l1
      di = di - l1 * l1 * D[i - 1]
    end
    if not (finite(di) and di > PIVOT_EPS * abs(a0)) then return nil end
    D[i] = di
  end
  for i = 2, m do
    local v = r[i] - L1[i] * r[i - 1]
    if i >= 3 then v = v - L2[i] * r[i - 2] end
    r[i] = v
  end
  local x = {}
  for i = m, 1, -1 do
    local v = r[i] / D[i]
    if i + 1 <= m then v = v - L1[i + 1] * x[i + 1] end
    if i + 2 <= m then v = v - L2[i + 2] * x[i + 2] end
    if not finite(v) then return nil end
    x[i] = v
  end
  return x
end

-- The energy gradient (K x - b)_i of solveCorridor's banded quadratic.
local function bandGrad(m, p, K, b, x, i)
  local g = K[0][i] * x[i] - b[i]
  for k = 1, p do
    if i - k >= 1 then g = g + K[k][i - k] * x[i - k] end
    if i + k <= m then g = g + K[k][i] * x[i + k] end
  end
  return g
end

-- The polish of a capped active set (0.4.1): a capped solve stops on an
-- intermediate step, where a sample the warm start put on a bound that
-- moved can still sit there between free neighbours (dev 1.225 -> 1.975 ->
-- 1.225 m, |k| up to 0.33 1/m: the speed profile braked for the spike).
-- sweeps: forward and backward projected Gauss-Seidel passes on the same
-- quadratic (x_i <- clamp(x_i - g_i / K_ii)), every sample but the fixed
-- ones free whatever the active set held: each update lowers the energy
-- and keeps the bounds, and a lone sample's error is the shortest
-- wavelength, the one Gauss-Seidel removes first. x (feasible) is changed
-- in place; returns the bound side per sample (-1 / 1: on that bound with
-- the gradient pointing out of it, nil: free or fixed), the next pass's
-- warm start and the samples' bnd.
local function polishCorridor(m, p, K, b, x, fixed, lo, hi, sweeps)
  local function relax(i)
    if not fixed[i] and K[0][i] > 0 then
      x[i] = clamp(x[i] - bandGrad(m, p, K, b, x, i) / K[0][i], lo[i], hi[i])
    end
  end
  for _ = 1, sweeps do
    for i = 1, m do relax(i) end
    for i = m, 1, -1 do relax(i) end
  end
  local side = {}
  for i = 1, m do
    if not fixed[i] then
      local g = bandGrad(m, p, K, b, x, i)
      if x[i] >= hi[i] - BOUND_TOL and g <= 0 then
        side[i] = 1
      elseif x[i] <= lo[i] + BOUND_TOL and g >= 0 then
        side[i] = -1
      end
    end
  end
  return side
end

-- The corridor smoothing of a deviation d (lo_j <= d_j <= hi_j) from the raw route
-- over the parameter u, with a bend energy of derivative order p (2: the
-- curvature, 3: its rate). Row i (samples i..i+p) has the residual
-- e_i = e0_i + sum_r c_r d_{i+r}: sqrt(w_i) times the p-th divided-difference
-- derivative of (raw + d), w_i = the row's arc share; e0_i is the raw
-- route's own part (d = 0). Minimised: sum_i e_i^2 + sum_j mu_j w_j d_j^2.
-- Linear in d, so a shift of d by a polynomial of degree < p costs no bend
-- energy and an arc keeps its radius anywhere in the corridor; the weak mu
-- term (its "span" mu^(-1/(2p)) is the length over which a deviation costs
-- as much as its bend) makes the minimiser unique and holds the line on the
-- route unless a bend of the route asks to leave it. Samples with fixed[j]
-- keep their d (the continuity anchor); the others, the ends included, are
-- free. A convex quadratic with box bounds, solved exactly: banded solves
-- in a primal active set (below), from the feasible start d (inside the
-- bounds; the caller makes sure). The bounds are tables, -c and c for the
-- symmetric corridor (the same arithmetic as the earlier scalar version, bit
-- for bit). Returns false (d untouched) when a solve breaks down: the caller
-- falls back to the smoothing without a corridor; else true, converged (the
-- active set settled before maxIter solves), the solves and the number of
-- samples on a bound, and side (side[i] = -1 / 1: sample i ended on its
-- lower / upper bound, nil: free or fixed). solve: the banded solver
-- (bandSolve, or bandSolve2 for p = 2). e0f(i, coef) may also change the
-- row's coefficients in place (the line choice adds its own terms and
-- weights a row). init (optional): a warm start, init[i] = -1 / 1 starts a
-- free sample on that bound and in the active set (a guess only: the active
-- set frees it again where it does not belong, so it costs solves at most).
-- polish (optional, the line choice only): the sweep pairs of
-- polishCorridor after a capped active set (converged stays false).
local function solveCorridor(u, e0f, d, fixed, lo, hi, mu, p, maxIter, solve, init, polish)
  local m = #u
  if m <= p then return true, true, 0, 0, {} end
  local K, b = {}, {}
  for k = 0, p do K[k] = {} for i = 1, m do K[k][i] = 0 end end
  for i = 1, m do K[0][i], b[i] = mu[i] * 0.5 * (u[min(m, i + 1)] - u[max(1, i - 1)]), 0 end
  local fact = p == 3 and 6 or 2
  local coef = {}
  for i = 1, m - p do
    local sw = sqrt((u[i + p] - u[i]) / p)
    for r = 0, p do
      local den = 1
      for t = 0, p do if t ~= r then den = den * (u[i + r] - u[i + t]) end end
      coef[r] = fact / den * sw
    end
    local e0 = e0f(i, coef)
    for r = 0, p do
      local cr = coef[r]
      b[i + r] = b[i + r] - cr * e0
      for t = r, p do K[t - r][i + r] = K[t - r][i + r] + cr * coef[t] end
    end
  end
  -- primal active set from the feasible start d (anchored samples fixed):
  -- solve with the clamped samples held, step towards that solution until
  -- the first free sample reaches a bound and clamp it, or, at the
  -- solution, free every clamped sample whose energy gradient points back
  -- inside. Each step lowers the energy, so it cannot cycle; it stops after
  -- maxIter solves with a feasible (if not quite optimal) line. known[i] is
  -- the value a sample is held at, side[i] which bound holds it (-1 lower,
  -- 1 upper): with asymmetric bounds the value's sign does not tell.
  local known, side, x = {}, {}, {}
  for i = 1, m do
    x[i] = d[i]
    if fixed[i] then
      known[i] = d[i]
    elseif init and (init[i] == 1 or init[i] == -1) then
      local v = init[i] == 1 and hi[i] or lo[i]
      x[i], known[i], side[i] = v, v, init[i]
    end
  end
  local converged, iters = false, 0
  for _ = 1, maxIter do
    iters = iters + 1
    local xs = solve(m, p, K, b, known)
    if not xs then return false end
    local alpha = 1
    for i = 1, m do
      if not known[i] and (xs[i] > hi[i] or xs[i] < lo[i]) then
        local t = ((xs[i] > hi[i] and hi[i] or lo[i]) - x[i]) / (xs[i] - x[i])
        if t < alpha then alpha = t end
      end
    end
    local changed = false
    if alpha < 1 then
      for i = 1, m do
        if not known[i] then
          x[i] = clamp(x[i] + alpha * (xs[i] - x[i]), lo[i], hi[i])
          if xs[i] > hi[i] or xs[i] < lo[i] then
            if x[i] >= hi[i] - BOUND_TOL then
              known[i], side[i], changed = hi[i], 1, true
            elseif x[i] <= lo[i] + BOUND_TOL then
              known[i], side[i], changed = lo[i], -1, true
            end
          end
        end
      end
    else
      x = xs
      for i = 1, m do
        if known[i] and not fixed[i] then
          local g = K[0][i] * x[i] - b[i]
          for k = 1, p do
            if i - k >= 1 then g = g + K[k][i - k] * x[i - k] end
            if i + k <= m then g = g + K[k][i] * x[i + k] end
          end
          if g * side[i] > 0 then known[i], side[i], changed = nil, nil, true end
        end
      end
    end
    if not changed then converged = true break end
  end
  if not converged and polish then
    for i = 1, m do
      if not fixed[i] then x[i] = clamp(x[i], lo[i], hi[i]) end
    end
    side = polishCorridor(m, p, K, b, x, fixed, lo, hi, polish)
    known = side
  end
  local active = 0
  for i = 1, m do
    if not fixed[i] then
      d[i] = clamp(x[i], lo[i], hi[i])
      if known[i] then active = active + 1 end
    end
  end
  return true, converged, iters, active, side
end

-- Continuity anchor (opts.anchor = {path, untilS}): the samples up to untilS
-- take the previous path's lateral position (and, with a height corridor,
-- its height) at the same world point, clamped to the corridors (loC, hiC:
-- the lateral one's per sample), and stay
-- fixed. A sample the previous path does not cover (it projects beyond its
-- ends or lies more than c + ANCHOR_REACH away) stays free.
local function anchorSamples(pts, u, rx, ry, rz, nx, ny, d, dz, fixed, c, cz, anchor, loC, hiC)
  local prev, untilS = anchor.path, anchor.untilS
  if type(prev) ~= "table" or type(prev.pts) ~= "table" or not finite(prev.n) or prev.n < 2
    or not finite(prev.length) or not finite(untilS) then return end
  local hint
  for i = 1, #pts do
    if u[i] > untilS then break end
    local pr = M.project(prev, rx[i], ry[i], hint, rz[i])
    hint = pr.i
    local covered = pr.s > EPS and pr.s < prev.length - EPS and pr.dist <= c + ANCHOR_REACH
    -- the previous path crosses r_i + t n_i at t = -lat / (n_i . its right normal)
    local nr = nx[i] * pr.ty - ny[i] * pr.tx
    if covered and nr > 0.5 then
      d[i], fixed[i] = clamp(-pr.lat / nr, loC[i], hiC[i]), true
      if cz > 0 then
        local zp = M.pointAt(prev, pr.s).z
        if finite(zp) then dz[i] = clamp(zp - rz[i], -cz, cz) end
      end
    end
  end
end

-- The height-only anchor of stage 1 under a line choice (opts.bounds): the
-- previous path is then a line that may lie anywhere on the road, so its
-- lateral position belongs to stage 2 (anchorLine) and stage 1 keeps only
-- the height continuity, or a crest's kz (and the speed over it) would
-- step between windows. A sample is covered within the road's half-width
-- + ANCHOR_REACH of the route; fixedZ fixes only the height solve.
local function anchorHeight(pts, u, rx, ry, rz, dz, fixedZ, cz, anchor)
  local prev, untilS = anchor.path, anchor.untilS
  if type(prev) ~= "table" or type(prev.pts) ~= "table" or not finite(prev.n) or prev.n < 2
    or not finite(prev.length) or not finite(untilS) then return end
  local hint
  for i = 1, #pts do
    if u[i] > untilS then break end
    local pr = M.project(prev, rx[i], ry[i], hint, rz[i])
    hint = pr.i
    if pr.s > EPS and pr.s < prev.length - EPS and pr.dist <= pts[i].hw + ANCHOR_REACH then
      local zp = M.pointAt(prev, pr.s).z
      if finite(zp) then dz[i], fixedZ[i] = clamp(zp - rz[i], -cz, cz), true end
    end
  end
end

local function uniform(n, v)
  local t = {}
  for i = 1, n do t[i] = v end
  return t
end

-- Corridor smoothing of x/y and, with cz > 0, of z (see the header). Stores
-- dev (m, right-positive) on every sample. Returns xyDone, zDone: false =
-- that solve broke down and left the raw route, M.build smooths it the
-- corridor-off way instead (finite either way); and the frame {rx, ry, nx,
-- ny, d} the line choice (solveLine) builds on. heightOnly: the anchor
-- holds only the height (anchorHeight; under a line choice).
local function smoothCorridor(pts, u, step, c, cz, anchor, heightOnly, corridorAt, spans)
  local n = #pts
  -- the lateral corridor per sample: c, or narrower where opts.corridorAt
  -- says so (a narrow road's own room, fearless/line corridor)
  local loC, hiC = uniform(n, -c), uniform(n, c)
  if corridorAt then
    local okCall, l, r = pcall(corridorAt, pts, u)
    if okCall and type(l) == "table" and type(r) == "table" then
      for i = 1, n do
        if finite(l[i]) then loC[i] = -clamp(l[i], 0, c) end
        if finite(r[i]) then hiC[i] = clamp(r[i], 0, c) end
      end
    end
  end
  local rx, ry, rz, nx, ny, d, dz, fixed = {}, {}, {}, {}, {}, {}, {}, {}
  -- the height solve's fixed samples: the same as x/y's unless heightOnly
  local fixedZ = heightOnly and {} or fixed
  for i = 1, n do rx[i], ry[i], rz[i], d[i], dz[i] = pts[i].x, pts[i].y, pts[i].z, 0, 0 end
  local frame = {rx = rx, ry = ry, nx = nx, ny = ny, d = d}
  -- the frame: normals of the chord over +-NORMAL_REACH, so they turn
  -- smoothly across the raw route's node kinks (see the header)
  local k = max(1, floor(NORMAL_REACH / step + 0.5))
  -- with corners the chord runs over +-k step of arc length, not +-k
  -- samples: the same on the uniform samples, and a sample snapped onto a
  -- branch switch (resample) gets its normal through the switch's node, not
  -- one tilted by its uneven neighbours. Beyond the window's ends it runs
  -- on along the end interval's line instead of stopping there: the
  -- normals within NORMAL_REACH of the start (the car's samples, BACK m in)
  -- then do not depend on where the window starts (0.4.3 5c review: a
  -- tight corner's line, held at other places along the previous line,
  -- moved 0.2 m at the car)
  local function along(s)
    local j = 1
    if s >= u[n] then
      j = n - 1
    elseif s > 0 then
      while u[j + 1] < s do j = j + 1 end
    end
    local t = (s - u[j]) / (u[j + 1] - u[j])
    return rx[j] + (rx[j + 1] - rx[j]) * t, ry[j] + (ry[j + 1] - ry[j]) * t
  end
  for i = 1, n do
    local tx, ty
    if spans then
      local ax, ay = along(u[i] - k * step)
      local bx, by = along(u[i] + k * step)
      tx, ty = bx - ax, by - ay
    else
      local a, b = max(1, i - k), min(n, i + k)
      tx, ty = rx[b] - rx[a], ry[b] - ry[a]
    end
    local l = sqrt(tx * tx + ty * ty)
    if l > EPS then nx[i], ny[i] = ty / l, -tx / l else nx[i], ny[i] = 0, 0 end
  end
  -- on a corner's arc: the samples' own offsets from the raw route; d is
  -- then the offset from the arc (see cornerArcs)
  local a = cornerOffsets(spans, u, rx, ry, nx, ny)
  frame.a = a
  if a then frame.aLo, frame.aHi = cornerEnvelope(spans, u, rx, ry, nx, ny, a) end
  if type(anchor) == "table" then
    if not heightOnly then
      anchorSamples(pts, u, rx, ry, rz, nx, ny, d, dz, fixed, c, cz, anchor, loC, hiC)
    elseif cz > 0 then
      anchorHeight(pts, u, rx, ry, rz, dz, fixedZ, cz, anchor)
    end
  end
  local kb = max(1, floor(BEND_REACH / step + 0.5))
  local xyDone = solveCorridor(u, function(i, cf)
    local ex = cf[0] * rx[i] + cf[1] * rx[i + 1] + cf[2] * rx[i + 2]
    local ey = cf[0] * ry[i] + cf[1] * ry[i + 1] + cf[2] * ry[i + 2]
    return nx[i + 1] * ex + ny[i + 1] * ey
  end, d, fixed, loC, hiC, spanWeights(n, function(a, i, b)
    if a == i or b == i then return 0 end
    return mengerXY(rx[a], ry[a], rx[i], ry[i], rx[b], ry[b])
  end, c, SPAN_XY, ORDER_XY, kb), ORDER_XY, ACTIVE_MAX, bandSolve)
  for i = 1, n do
    local p = pts[i]
    if not xyDone then d[i] = 0 end
    p.x, p.y, p.dev = rx[i] + d[i] * nx[i], ry[i] + d[i] * ny[i], d[i]
    if a then p.dev = a[i] + d[i] end
  end
  if cz <= 0 then return xyDone, false, frame end
  -- the height over the horizontal arc length, as computeFields takes kz
  local h = {0}
  for i = 2, n do
    local dx, dy = pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y
    h[i] = h[i - 1] + max(sqrt(dx * dx + dy * dy), EPS)
  end
  if not solveCorridor(h, function(i, cf)
    local v = 0
    for r = 0, ORDER_Z do v = v + cf[r] * rz[i + r] end
    return v
  end, dz, fixedZ, uniform(n, -cz), uniform(n, cz), spanWeights(n, function(a, i, b)
    local h1, h2 = h[i] - h[a], h[b] - h[i]
    if h1 <= EPS or h2 <= EPS then return 0 end
    return 2 * (h1 * rz[b] - (h1 + h2) * rz[i] + h2 * rz[a]) / (h1 * h2 * (h1 + h2))
  end, cz, SPAN_Z, ORDER_Z, kb), ORDER_Z, ACTIVE_MAX, bandSolve) then return xyDone, false, frame end
  for i = 1, n do pts[i].z = rz[i] + dz[i] end
  return xyDone, true, frame
end

-- Stage-2 anchor (see anchorSamples): the samples up to untilS take the
-- previous path's lateral position, as the offset x from the stage-1 line,
-- and stay fixed. A sample is covered within max(|lo|, |hi|) + ANCHOR_REACH
-- of the route; a previous position up to ANCHOR_REACH outside the bounds
-- is kept as it is and the bounds widen to it (lo, hi are changed in
-- place), narrowing back over ANCHOR_TAPER beyond the last anchored
-- sample. The bounds are offsets from the raw route, whose samples lie on
-- the chords between route nodes: the same line has offsets that differ by
-- the chords' sagitta (4 cm for nodes 5 m apart at R 80 m) in windows
-- sampled at another phase, so a line on its bound in one window is a few
-- cm beyond it in the next. Clamping those samples (0.3.6 8.1 part B) made
-- a few-cm zigzag that the next window copied again: curvature spikes of
-- +50 % under the car that braked it in every bend where the line sat on
-- a bound. A position further out cannot be kept without a jump under the
-- car. Returns false for such an anchor. A side's hard limit (the road's
-- own room where the width is given: fearless/line's p.rmL, p.rmR, or on a
-- lane sample p.hlL, p.hlR, + ANCHOR_TOL; 0.4.3 C2, 5d) is never passed:
-- neither by the widening nor by its taper; a previous position beyond it (a kerb record that appeared
-- late) releases the anchor from sqrt(4 h / ANCHOR_RELEASE_K) m before that
-- sample on (h: how far beyond; never behind fromS), so the solver bends
-- the line in from the last anchored sample, and it never returns false
-- for it. Behind anchor.fromS (where the anchor may give way, optional)
-- such a sample is left free instead. Behind anchor.carS (the car's own
-- place on the new window, optional: nil = no back hold at all; the start
-- anchor's fromS lies `ahead` m beyond it) a sample is covered ANCHOR_BACK
-- farther out, and one beyond the bounds or a hard limit is held all the
-- same, its bounds widened to it at that sample alone, where the held
-- line runs on unbroken to the car's place: GE's window starts BACK
-- metres behind the car on a straight extension of the route's first
-- segment (fearless/window), which in a bend leaves the route by about BACK^2 |k| / 2 (0.5 m at R 100), so
-- the previous line seems to be beyond bounds there that are not the
-- road's. Left free, the solver drew that part straight and met the held
-- line with a node kink 2-10 m behind the car (k 0.13 on an R 150 m bend,
-- the line 2.9 m off the extension at its edge): the speed profile's start
-- between that sample and the next took its limit (0.4.3 5b, line jump B:
-- planned 14.75 m/s at 26.6, brake 0.78). Held behind a car whose own
-- sample is free (a released anchor), the kink would sit at the car (an
-- R 25 m ring at 60 fps: 9 throttle <-> brake switches instead of 1).
-- Ahead of the car a sample beyond a hard limit is never held (0.4.3 5b
-- review: behind a start anchor's fromS but ahead of the car it was, 1.125 m
-- off a 0.5 m limit).
-- (a lane sample carries no rmL, rmR: its hard limits are fearless/line's
-- p.hlL, p.hlR, the lane bounds' final clamp, 0.4.3 5d review)
-- (accepted, 5d review 2: a sample behind the car may be held past p.hlR
-- while the hold runs on to the car, as it is not driven; the fade after
-- the hold and an mwide sample may pass the limit by ANCHOR_TOL at most)
local function hardLoOf(p)
  local m = finite(p.rmL) and p.rmL or p.hlL
  return finite(m) and -(m + ANCHOR_TOL) or -math.huge
end

local function hardHiOf(p)
  local m = finite(p.rmR) and p.rmR or p.hlR
  return finite(m) and m + ANCHOR_TOL or math.huge
end

-- Where r + t n crosses the previous path's polyline near its segment i
-- (the projection's): t, or dp where none of i - 1 .. i + 1 is crossed.
-- -lat / nr is exact on the projection's segment only, and a frame
-- point ~2 m off a kinked line (a tight corner's exit) can project onto the
-- segment before the crossing: its line's extension put the held sample
-- 7 cm off the previous line (0.4.3 5c review).
local function crossing(prev, i, px, py, nx, ny, dp)
  local best = nil
  for j = max(1, i - 1), min(prev.n - 1, i + 1) do
    local a, b = prev.pts[j], prev.pts[j + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    -- p + t n = a + w e
    local den = nx * ey - ny * ex
    if abs(den) > EPS then
      local wx, wy = a.x - px, a.y - py
      local t = (wx * ey - wy * ex) / den
      local w = (wx * ny - wy * nx) / den
      if w >= -1e-9 and w <= 1 + 1e-9 and (not best or abs(t - dp) < abs(best - dp)) then best = t end
    end
  end
  return best or dp
end

local function anchorLine(pts, u, fr, x, fixed, lo, hi, anchor)
  if type(anchor) ~= "table" then return true end
  local prev, untilS = anchor.path, anchor.untilS
  if type(prev) ~= "table" or type(prev.pts) ~= "table" or not finite(prev.n) or prev.n < 2
    or not finite(prev.length) or not finite(untilS) then return true end
  local fromS = finite(anchor.fromS) and anchor.fromS or -math.huge
  local carS = finite(anchor.carS) and min(anchor.carS, fromS) or -math.huge
  local rx, ry, nx, ny, d1 = fr.rx, fr.ry, fr.nx, fr.ny, fr.d
  -- the hard limits as frame offsets (a corner's arc, see cornerArcs)
  local fa = fr.a
  local function hardLo(p, i) return fa and hardLoOf(p) - fa[i] or hardLoOf(p) end
  local function hardHi(p, i) return fa and hardHiOf(p) - fa[i] or hardHiOf(p) end
  -- the previous line's offset per covered sample, and where a side's hard
  -- limit releases the anchor (relS: from there on nothing is held)
  local hint, dps, relS = nil, {}, math.huge
  for i = 1, #pts do
    if u[i] > untilS then break end
    -- with the stage-1 height: the projection only needs it to pick the
    -- level where the route passes over itself
    local pr = M.project(prev, rx[i], ry[i], hint, pts[i].z)
    hint = pr.i
    local reach = max(abs(lo[i]), abs(hi[i])) + ANCHOR_REACH + (u[i] < carS and ANCHOR_BACK or 0)
    local covered = pr.s > EPS and pr.s < prev.length - EPS and pr.dist <= reach
    local nr = nx[i] * pr.ty - ny[i] * pr.tx
    if covered and nr > 0.5 then
      local dp = crossing(prev, pr.i, rx[i], ry[i], nx[i], ny[i], -pr.lat / nr)
      dps[i] = dp
      -- beyond the road's own room (a kerb that appeared late, 0.4.3 C2):
      -- never held there; released inside the bounds over the stretch an
      -- S-curve of ANCHOR_RELEASE_K needs, so the solver bends the line in
      -- (no centre fallback for it)
      local h = max(hardLo(pts[i], i) - dp, dp - hardHi(pts[i], i))
      if h > 0 and u[i] >= fromS then relS = min(relS, max(fromS, u[i] - sqrt(4 * h / ANCHOR_RELEASE_K))) end
    end
  end
  -- (0.4.5 PG fix 3: inside a wide turn's probed band, p.tbL, the driven
  -- line is the probed line's: the anchor holds nothing from TURN_BLEND m
  -- before the band's first sample on, so the line merges onto it before
  -- the band and the car's envelope there is the probed one; fromS does not
  -- extend it. A band behind the car: nothing held from the car on)
  local bandRel = math.huge
  for i = 1, #pts do
    if pts[i].tbL then bandRel = max(carS, u[i] - M.TURN_BLEND) break end
  end
  local last, eLo, eHi
  local back = {} -- behind carS, held off the bounds: {lo, hi} before
  for i = 1, #pts do
    if u[i] > untilS or (u[i] >= relS and u[i] >= fromS) or u[i] >= bandRel then break end
    local dp = dps[i]
    if dp then
      local inHard = dp >= hardLo(pts[i], i) and dp <= hardHi(pts[i], i)
      if inHard and dp >= lo[i] - ANCHOR_REACH and dp <= hi[i] + ANCHOR_REACH then
        last, eLo, eHi = i, max(0, lo[i] - dp), max(0, dp - hi[i])
        lo[i], hi[i] = lo[i] - eLo, hi[i] + eHi
        x[i], fixed[i] = dp - d1[i], true
      elseif u[i] < carS then
        -- behind the car: held where the car came by, the bounds widened
        -- to it at this sample alone (no taper)
        back[i] = {lo[i], hi[i]}
        lo[i], hi[i] = min(lo[i], dp), max(hi[i], dp)
        x[i], fixed[i] = dp - d1[i], true
      elseif inHard and u[i] >= fromS then
        return false
      end
    end
  end
  -- those only where the held line runs on unbroken to the car's place:
  -- else held behind and free at the car (a released or uncovered
  -- anchor) would put the kink at the car instead
  local chain = false
  for i = 1, #pts do
    if u[i] >= carS then chain = fixed[i] == true break end
  end
  for i = #pts, 1, -1 do
    if u[i] < carS then
      if not fixed[i] then
        chain = false
      elseif back[i] and not chain then
        lo[i], hi[i], fixed[i] = back[i][1], back[i][2], nil
        x[i] = clamp(0, lo[i] - d1[i], hi[i] - d1[i]) -- (solveLine's start)
      end
    end
  end
  if last and (eLo > 0 or eHi > 0) then
    for i = last + 1, #pts do
      local f = 1 - (u[i] - u[last]) / ANCHOR_TAPER
      if f <= 0 then break end
      if not fixed[i] and not pts[i].tbL then
        -- the taper never widens a side past its hard limit either (nor
        -- on a wide turn's band)
        lo[i] = max(lo[i] - eLo * f, min(lo[i], hardLo(pts[i], i)))
        hi[i] = min(hi[i] + eHi * f, max(hi[i], hardHi(pts[i], i)))
      end
    end
  end
  return true
end

-- The lap-time proxy of the line at the offsets d1 + x (see the header):
-- the time of a speed profile v_i = min(sqrt(LINE_ALAT / |k_i|), LINE_VMAX)
-- limited forward and backward to LINE_A of acceleration and braking, k by
-- Menger as computeFields takes it. The window's ends are free (the speed
-- there is the corner speed). Fills kap[i] = |k| and returns T.
local function lineTime(fr, x, n, kap)
  local rx, ry, nx, ny, d1 = fr.rx, fr.ry, fr.nx, fr.ny, fr.d
  local px, py = {}, {}
  for i = 1, n do
    local dv = d1[i] + x[i]
    px[i], py[i] = rx[i] + dv * nx[i], ry[i] + dv * ny[i]
  end
  for i = 2, n - 1 do
    kap[i] = abs(mengerXY(px[i - 1], py[i - 1], px[i], py[i], px[i + 1], py[i + 1]))
  end
  kap[1], kap[n] = kap[2] or 0, kap[n - 1] or 0
  local v2, ds, vmax2 = {}, {}, LINE_VMAX * LINE_VMAX
  for i = 1, n do
    v2[i] = kap[i] > EPS and min(LINE_ALAT / kap[i], vmax2) or vmax2
  end
  for i = 1, n - 1 do
    local dx, dy = px[i + 1] - px[i], py[i + 1] - py[i]
    ds[i] = sqrt(dx * dx + dy * dy)
    v2[i + 1] = min(v2[i + 1], v2[i] + 2 * LINE_A * ds[i])
  end
  for i = n - 1, 1, -1 do v2[i] = min(v2[i], v2[i + 1] + 2 * LINE_A * ds[i]) end
  local T = 0
  for i = 1, n - 1 do
    T = T + 2 * ds[i] / max(sqrt(v2[i]) + sqrt(v2[i + 1]), EPS)
  end
  return T
end

-- The next pass's row weights (their square roots, rw[i] for the row
-- centred on sample i + 1) from |k| of the last pass: w = 1 + (k_s /
-- LINE_KREF)^2, at most LINE_WMAX, k_s = |k| smoothed over +-reach samples
-- (a weight per sample would let the line trade curvature between
-- neighbours and kink; over the bend's reach the whole high-curvature part
-- costs more against its lead-in and exit, which then take a larger share
-- of the turn: the peak drops).
local function lineWeights(kap, n, reach, rw)
  local acc = {0}
  for i = 1, n do acc[i + 1] = acc[i] + kap[i] end
  for i = 1, n - 2 do
    local a, b = max(1, i + 1 - reach), min(n, i + 1 + reach)
    local ks = (acc[b + 1] - acc[a]) / (b - a + 1)
    rw[i] = sqrt(min(1 + (ks / LINE_KREF) ^ 2, LINE_WMAX))
  end
end

-- The warm start of the first pass (solveCorridor's init): the bound side
-- (bnd) the previous window's line had at its sample nearest to each raw
-- sample, where one lies within the bounds' reach + step and on that same
-- bound of the new window (its offset along the new normal within
-- WARM_TOL of lo or hi). Consecutive windows overlap over most of their
-- length and choose nearly the same line, so the active set is mostly
-- known instead of being walked up one bound per solve. A side whose bound
-- moved is no guess: the local solution of an evasion (fearless/evader,
-- 0.3.6 8.4) sat on an obstacle's cut 1.87 m right at a sample the window
-- sampled just before the cut, where the same side is the road's edge 2.2 m
-- left; started there, the active set walked 400 solves per pass without
-- settling and left a capped S through the whole road (test_vown_evade #1).
-- nil without a previous line.
local function warmSides(prev, fr, n, lo, hi, step)
  if type(prev) ~= "table" or type(prev.pts) ~= "table" or not finite(prev.n) or prev.n < 2 then
    return nil
  end
  local pp, m, rx, ry = prev.pts, prev.n, fr.rx, fr.ry
  local j = M.project(prev, rx[1], ry[1]).i
  local init = {}
  for i = 1, n do
    local x, y = rx[i], ry[i]
    local q = pp[j]
    local dj = (q.x - x) ^ 2 + (q.y - y) ^ 2
    while j < m do
      q = pp[j + 1]
      local dn = (q.x - x) ^ 2 + (q.y - y) ^ 2
      if dn > dj then break end
      j, dj = j + 1, dn
    end
    local sd = pp[j].bnd
    if (sd == 1 or sd == -1) and dj <= (max(abs(lo[i]), abs(hi[i])) + step) ^ 2 then
      local off = (pp[j].x - x) * fr.nx[i] + (pp[j].y - y) * fr.ny[i]
      if abs(off - (sd == 1 and hi[i] or lo[i])) <= WARM_TOL then init[i] = sd end
    end
  end
  return init
end

-- The line choice (stage 2, see the header) on the stage-1 path pts with
-- its frame fr; lo, hi: the bounds of the whole offset from the raw route
-- per sample; step: the sample spacing. On success moves the samples and
-- their dev, stores bnd (the first pass's bound side per sample: -1 / 0 /
-- 1, the next window's warm start) and returns {ok = true, converged (every
-- pass), iters (solves in all passes), active (samples on a bound in the
-- chosen line), passes, pass (the chosen one, 0 = the stage-1 line), T, T0
-- (the proxy of the chosen and the stage-1 line)}; else leaves pts and
-- returns {ok = false, why = "bounds" | "empty" | "anchor" | "numeric"}.
local function solveLine(pts, u, fr, lo, hi, anchor, step)
  local n = #pts
  if type(lo) ~= "table" or type(hi) ~= "table" then return {ok = false, why = "bounds"} end
  local d1 = fr.d
  local xlo, xhi, x, fixed = {}, {}, {}, {}
  for i = 1, n do
    local l, h = lo[i], hi[i]
    if not (finite(l) and finite(h)) then return {ok = false, why = "bounds"} end
    if l > h then return {ok = false, why = "empty"} end
    -- on a corner's arc the frame's offsets are dev - a (see cornerArcs),
    -- the bounds' with a's extremes between the samples (cornerEnvelope)
    if fr.a then
      local a = fr.a[i]
      local el, eh = l - fr.aLo[i], h - fr.aHi[i]
      -- a room narrower than a's swing between the samples crosses the
      -- widened pair (0.4.3 5c review: rmL = rmR = 0, the line 0.12 m
      -- beyond them): the room is then the sample's own, at the crossed
      -- pair's middle, never beyond lo .. hi there
      if el > eh then
        el = clamp((el + eh) / 2, l - a, h - a)
        eh = el
      end
      l, h = el, eh
      lo[i], hi[i] = l, h
    end
    xlo[i], xhi[i] = l - d1[i], h - d1[i]
    -- the feasible start: the stage-1 line, or the nearest bound where the
    -- bounds leave it out (they need not contain the inner corridor)
    x[i] = clamp(0, xlo[i], xhi[i])
  end
  if not anchorLine(pts, u, fr, x, fixed, lo, hi, anchor) then return {ok = false, why = "anchor"} end
  -- the anchor may have widened the bounds (see anchorLine)
  for i = 1, n do xlo[i], xhi[i] = lo[i] - d1[i], hi[i] - d1[i] end
  local rx, ry, nx, ny = fr.rx, fr.ry, fr.nx, fr.ny
  local bx, by, k2, rw = {}, {}, {}, {}
  for i = 1, n do
    bx[i], by[i] = rx[i] + d1[i] * nx[i], ry[i] + d1[i] * ny[i]
    local k = pts[i].k
    k2[i], rw[i] = finite(k) and k * k or 0, 1
  end
  -- row i, centred on sample i + 1: sqrt(w_i) (k_b + k^2 x + x''), the
  -- curvature of the line offset by x from the stage-1 line b, to first
  -- order (see the header). b's second difference projected on the normal
  -- is k_r + d1'' - k^2 d1 (the normal turns with the route), and the
  -- offset's shorter arc inside a bend (longer outside) scales the
  -- curvature by (1 - k d)^-2, + 2 k^2 d: so + 2 k^2 d1 on b's part, and on
  -- x's, whose coefficients are the plain x'' (without the projection's
  -- - k^2 x), + k^2. Checked against computeFields on a circle at a
  -- constant offset of 2 m (R 100 m): the energy's k matches 1 / (R -+ 2)
  -- to 4e-6 (second order), the other sign would miss by 4e-4. k^2: the
  -- stage-1 line's, smooth where the raw route's kinks are not.
  local function e0f(i, cf)
    local ex = cf[0] * bx[i] + cf[1] * bx[i + 1] + cf[2] * bx[i + 2]
    local ey = cf[0] * by[i] + cf[1] * by[i + 1] + cf[2] * by[i + 2]
    local sw, kq, w = sqrt((u[i + 2] - u[i]) / 2), k2[i + 1], rw[i]
    local e0 = nx[i + 1] * ex + ny[i + 1] * ey + 2 * sw * kq * d1[i + 1]
    cf[0], cf[1], cf[2] = cf[0] * w, (cf[1] + sw * kq) * w, cf[2] * w
    return e0 * w
  end
  local mu = uniform(n, SPAN_LINE ^ (-2 * ORDER_XY))
  local reach = max(1, floor(BEND_REACH / step + 0.5))
  local kap = {}
  -- the candidates: the stage-1 line and every pass; the least proxy T
  -- wins, so the line is never slower than the centre by it. Not with an
  -- anchor: the feasible start is then the previous line up to untilS
  -- spliced onto the stage-1 line beyond, a step where the previous line
  -- sat off the centre (and on a straight, where the proxy is flat at
  -- LINE_VMAX, it won the tie and put a one-sample kink under the speed
  -- profile every window). The passes start from the anchored samples and
  -- join them smoothly, so there the first pass is the baseline.
  local T0 = lineTime(fr, x, n, kap)
  local bestX, bestT, bestPass, bestActive = x, T0, 0, 0
  if next(fixed) ~= nil then bestT = math.huge end
  local start, init = x, warmSides(type(anchor) == "table" and anchor.path or nil, fr, n, lo, hi, step)
  local iters, converged, passes, sides1 = 0, true, 0, {}
  for pass = 1, LINE_PASSES do
    local xp = {}
    for i = 1, n do xp[i] = start[i] end
    local ok, conv, it, act, side = solveCorridor(u, e0f, xp, fixed, xlo, xhi, mu, ORDER_XY,
      M.ACTIVE_MAX_LINE, bandSolve2, init, M.LINE_POLISH > 0 and M.LINE_POLISH or nil)
    if ok then
      for i = 1, n do
        if not finite(xp[i]) then ok = false break end
      end
    end
    if not ok then
      if pass == 1 then return {ok = false, why = "numeric"} end
      break -- keep the passes so far
    end
    passes, iters, converged = pass, iters + it, converged and conv
    if pass == 1 then sides1 = side end
    local T = lineTime(fr, xp, n, kap)
    -- a pass that does not beat the best so far ends the passes: its
    -- weights would only grow further from a line that already lost
    -- (flattening the curvature lengthens its high part, which the proxy
    -- charges more than the lower peak saves; measured on the test roads)
    if T >= bestT then break end
    bestX, bestT, bestPass, bestActive = xp, T, pass, act
    if pass < LINE_PASSES then lineWeights(kap, n, reach, rw) end
    -- the next pass starts from this one's line and active set
    start, init = xp, side
  end
  for i = 1, n do
    local p, dv = pts[i], d1[i] + bestX[i]
    p.x, p.y, p.dev, p.bnd = rx[i] + dv * nx[i], ry[i] + dv * ny[i], dv, sides1[i] or 0
    p.held = fixed[i] or nil -- (the anchor held it: the log's k_held)
    if fr.a then p.dev = fr.a[i] + dv end
  end
  return {ok = true, converged = converged, iters = iters, active = bestActive, passes = passes,
    pass = bestPass, T = bestT, T0 = T0}
end

local function computeFields(pts)
  local n = #pts
  -- 3D arc length s and horizontal arc length h (h is used for the vertical curvature).
  local h = {0}
  pts[1].s = 0
  for i = 2, n do
    local a, b = pts[i - 1], pts[i]
    local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    local dh2 = dx * dx + dy * dy
    pts[i].s = a.s + sqrt(dh2 + dz * dz)
    h[i] = h[i - 1] + sqrt(dh2)
  end
  local lastTx, lastTy = 1, 0
  for i = 1, n do
    local p = pts[i]
    local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
    local tx, ty = b.x - a.x, b.y - a.y
    local len = sqrt(tx * tx + ty * ty)
    if len > EPS then
      tx, ty = tx / len, ty / len
      lastTx, lastTy = tx, ty
    else
      tx, ty = lastTx, lastTy
    end
    p.tx, p.ty = tx, ty
    -- grade = dz/ds (sine of the slope), clamped
    local ds = b.s - a.s
    p.grade = ds > EPS and clamp((b.z - a.z) / ds, -1, 1) or 0
    if i > 1 and i < n then
      p.k = menger(a, p, b)
      local h1, h2 = h[i] - h[i - 1], h[i + 1] - h[i]
      if h1 > EPS and h2 > EPS then
        local zpp = 2 * (h1 * b.z - (h1 + h2) * p.z + h2 * a.z) / (h1 * h2 * (h1 + h2))
        local zp = (b.z - a.z) / (h1 + h2)
        local q = 1 + zp * zp
        p.kz = -zpp / (q * sqrt(q))
      else
        p.kz = 0
      end
    else
      p.k, p.kz = 0, 0
    end
  end
  if n >= 3 then
    pts[1].k, pts[1].kz = pts[2].k, pts[2].kz
    pts[n].k, pts[n].kz = pts[n - 1].k, pts[n - 1].kz
  end
end

-- Builds a path from route points {x, y, z, hw} (world metres, hw = road
-- half-width). opts: hw (default half-width, 3 m), step (2 m), smoothIter (4),
-- smoothZIter (8), corridor (m, 0 = off: x/y get smoothIter Laplacian sweeps;
-- > 0: corridor smoothing instead, see the header), corridorZ (m, with a
-- corridor only; > 0: the height's corridor smoothing instead of the
-- smoothZIter sweeps), anchor ({path, untilS, fromS, carS}: with a corridor, the
-- samples up to s = untilS keep the previous path's lateral position and,
-- with corridorZ, its height, so consecutive windows join without a jump;
-- fromS, optional: where the anchor may give way, carS, optional: the car's
-- place, see anchorLine), corridorAt
-- (function(pts, u) -> left, right: with a corridor, per-sample magnitudes
-- of the lateral corridor on the resampled raw route pts (u: their arc
-- length), clamped to [0, corridor]; a non-finite entry or a failing call
-- keeps corridor; fearless/line corridor),
-- bounds (function(pts) -> lo, hi: with a corridor, the line choice of
-- stage 2, see the header; pts = the stage-1 samples with s, x, y, hw,
-- hwGiven, lf, lb (the input's lane counts, nil when not given), dev and
-- k; lo, hi = per-sample bounds of the offset from the raw route,
-- right-positive; the anchor then applies to stage 2). Returns
-- {pts, n, length, step} (+ corridor when on, + line with bounds: {ok =
-- true, converged, iters, active, passes, pass, T, T0, ms} (see solveLine;
-- the samples then carry bnd) or {ok = false, why, ms}, the stage-1 path
-- then) or nil if < 2 distinct points.
-- A wide turn's band (0.4.5 PG): on the samples of a corner whose arc is
-- the car's own (its turn record wide: cornerOf, its inner band accepted by
-- the ground probe) the inner side's bound and the road's room (rmL / rmR:
-- the anchor's hard limit and the passage cap's clearance) reach the arc's
-- offset a (its envelope aLo / aHi between the samples) and TURN_PAD beyond,
-- so the line follows the arc over the probed ground; p.twide = that reach
-- (m, a magnitude from the raw route: the edge guard and the off-road
-- check read it). Other samples unchanged. The probed band (0.4.5 PG
-- fix: tw.bandL / bandR, the probe's reach left / right of its line, set
-- where the probe accepted it; the arc and its legs' runs tw.extIn before
-- and tw.extOut after it): p.tbL / p.tbR, its edges' offsets from the raw
-- route (right-positive), on the samples it covers; per sample where
-- tw.bands = {d, l, r} gives the reach by the distance d from the arc's
-- start (0.4.5 PG fix 2: the probe's width follows the car's envelope
-- along the line, back to the half-width and the pads on the runs). On the
-- runs the line keeps within TURN_PAD of the probed line, as on the arc
-- (0.4.5 PG fix 3).
M.TURN_PAD = 0.3 -- m
-- m before a wide turn's band where the continuity anchor gives way (0.4.5
-- PG fix 3, anchorLine): the line's merge onto the probed line, a 0.6 m
-- offset in 5 m at k <= ~0.12 1/m (below the turn's own kMax); vown applies
-- the wide arc only while the car is at least this (and its own length)
-- before the band (VEH.turnWide)
M.TURN_BLEND = 5
local function bandAt(b, d)
  local bd, n = b.d, #b.d
  if d <= bd[1] then return b.l[1], b.r[1] end
  if d >= bd[n] then return b.l[n], b.r[n] end
  for j = 1, n - 1 do
    if d <= bd[j + 1] then
      local t = bd[j + 1] > bd[j] and (d - bd[j]) / (bd[j + 1] - bd[j]) or 1
      return b.l[j] + (b.l[j + 1] - b.l[j]) * t, b.r[j] + (b.r[j + 1] - b.r[j]) * t
    end
  end
  return b.l[n], b.r[n]
end
-- An empty corner (0.4.7 d2 fix 7): the lane mode's build (opts.cornerOpen
-- = function(span) -> true where no tracked oncoming or crossing car can
-- reach the corner before the car has cleared it, vown VEH.cornerClear;
-- span: path.corners' fields, sA / sB its arc's ends on the raw route's s)
-- takes the whole road's bounds (opts.boundsOpen: the full mode's bounds
-- function) instead of the own lane's over the arc and opts.cornerOpenExt
-- m (the car's length) before and after it; sp.open, p.copen there. The
-- spans whose callback says true, or nil.
function M.openSpans(spans, opts)
  if type(opts.cornerOpen) ~= "function" or type(opts.boundsOpen) ~= "function" then return nil end
  local list = nil
  for _, sp in ipairs(spans) do
    local okCall, res = pcall(opts.cornerOpen, {sA = sp.sA, sB = sp.sB, R = sp.R, th = sp.th, junction = sp.junction})
    if okCall and res == true then
      sp.open = true
      list = list or {}
      list[#list + 1] = sp
    end
  end
  return list
end
function M.openCorners(pts, u, open, lo, hi, flo, fhi, ext)
  ext = finite(ext) and ext > 0 and ext or 0
  for _, sp in ipairs(open) do
    for i = 1, #pts do
      if u[i] >= sp.uA - ext - 1e-6 and u[i] <= sp.uB + ext + 1e-6 and finite(flo[i]) and finite(fhi[i]) then
        local p = pts[i]
        lo[i], hi[i], p.blo, p.bhi, p.copen = flo[i], fhi[i], flo[i], fhi[i], true
      end
    end
  end
end
-- A junction's mouth (cornerOf, crn.mouth): on its arc's samples the inner
-- side's bound and the road's room reach the arc's offset a (the arc is
-- inside both legs' inset edge lines), not beyond it; a sample whose inner
-- side the edge probe capped (p.bcpL / p.bcpR) keeps its bound. In the lane
-- mode (lane true) only on an open corner (the own lane's bounds elsewhere).
function M.widenMouths(pts, u, frame, spans, lo, hi, lane)
  local a, aLo, aHi = frame.a, frame.aLo or frame.a, frame.aHi or frame.a
  for _, sp in ipairs(spans) do
    if sp.mouth and not (sp.turn and sp.turn.wide) and (sp.open or not lane) then
      for i = 1, #pts do
        if u[i] >= sp.uA - 1e-6 and u[i] <= sp.uB + 1e-6 and finite(a[i]) then
          local p = pts[i]
          if sp.sg > 0 and not finite(p.bcpR) then
            local need = max(a[i], aHi[i] or a[i])
            if need > hi[i] then hi[i], p.bhi = need, need end
            if finite(p.rmR) then p.rmR = max(p.rmR, need) end
          elseif sp.sg < 0 and not finite(p.bcpL) then
            local need = -min(a[i], aLo[i] or a[i])
            if -need < lo[i] then lo[i], p.blo = -need, -need end
            if finite(p.rmL) then p.rmL = max(p.rmL, need) end
          end
        end
      end
    end
  end
end
function M.widenTurns(pts, u, frame, spans, lo, hi, lane)
  local a, aLo, aHi = frame.a, frame.aLo or frame.a, frame.aHi or frame.a
  for _, sp in ipairs(spans) do
    local tw = sp.turn
    -- (D fix 1) the lane mode's wide arc only on a corner its own open
    -- check (opts.cornerOpen) found clear: else the lane's line
    if lane and sp.open ~= true then tw = nil end
    if tw and tw.wide and finite(tw.bandL) and finite(tw.bandR) then
      local uA, uB = sp.uA - (tw.extIn or 0), sp.uB + (tw.extOut or 0)
      local b = type(tw.bands) == "table" and type(tw.bands.d) == "table" and #tw.bands.d > 0 and tw.bands or nil
      for i = 1, #pts do
        if u[i] >= uA - 1e-6 and u[i] <= uB + 1e-6 and finite(a[i]) then
          local bl, br = tw.bandL, tw.bandR
          if b then bl, br = bandAt(b, u[i] - sp.uA) end
          pts[i].tbL, pts[i].tbR = a[i] - bl, a[i] + br
          -- (0.4.5 PG fix 3: on the band's runs, too, the line is the probed
          -- line's, within TURN_PAD of it: the probe's reach there follows
          -- the car's envelope on that line, so a line elsewhere in the
          -- road swung the body past it on the exit run)
          if (u[i] < sp.uA - 1e-6 or u[i] > sp.uB + 1e-6) and tw.wide then
            local p = pts[i]
            local nlo, nhi = a[i] - M.TURN_PAD, a[i] + M.TURN_PAD
            local l2, h2 = max(lo[i], nlo), min(hi[i], nhi)
            if l2 > h2 then l2, h2 = nlo, nhi end
            lo[i], hi[i], p.blo, p.bhi = l2, h2, l2, h2
          end
        end
      end
    end
    if tw and tw.wide then
      for i = 1, #pts do
        if u[i] >= sp.uA - 1e-6 and u[i] <= sp.uB + 1e-6 and finite(a[i]) then
          local p = pts[i]
          if tw.sg > 0 then
            local need = max(a[i], aHi[i] or a[i]) + M.TURN_PAD
            if need > hi[i] then hi[i], p.bhi = need, need end
            -- (and the outer side within TURN_PAD of it: the road's own
            -- line there is sharper than the car, and a line held straight
            -- by the anchor at a standing start ran into it: 0.4.5 PG fix)
            local cap = min(a[i], aLo[i] or a[i]) - M.TURN_PAD
            if cap > lo[i] and cap < hi[i] then lo[i], p.blo = cap, cap end
            if finite(p.rmR) then p.rmR = max(p.rmR, need) end
            p.twide = need
          else
            local need = -min(a[i], aLo[i] or a[i]) + M.TURN_PAD
            if -need < lo[i] then lo[i], p.blo = -need, -need end
            local cap = max(a[i], aHi[i] or a[i]) + M.TURN_PAD
            if cap < hi[i] and cap > lo[i] then hi[i], p.bhi = cap, cap end
            if finite(p.rmL) then p.rmL = max(p.rmL, need) end
            p.twide = need
          end
        end
      end
    end
  end
end

function M.build(pts, opts)
  opts = opts or {}
  if type(pts) ~= "table" then return nil end
  local bounds = opts.bounds
  local t0 = bounds ~= nil and os.clock() or nil
  local step = finite(opts.step) and opts.step > 0.05 and opts.step or 2
  local src = cleanInput(pts, finite(opts.hw) and opts.hw or 3)
  if #src < 2 then return nil end
  local corridor = finite(opts.corridor) and opts.corridor > 0 and opts.corridor or 0
  -- the legs of corners and junctions (fearless/line's widths; nil without)
  local marks = M.widthMarks(src)
  if marks then for j = 1, #src do src[j].lam = marks.cum[j] end end
  -- a sharp corner's arc as the frame (corridor smoothing only)
  local spans = nil
  local turns = nil
  if corridor > 0 and opts.cornerArc ~= nil then src, spans, turns = cornerArcs(src, opts.cornerArc) end
  -- the anchor's places on the arc's arc length (a copy: the caller's stay
  -- raw); the arcs' branch switches as samples (cornerEnvelope)
  local snaps, refs, anchor = nil, nil, opts.anchor
  if spans then
    snaps, refs = {}, {}
    for _, sp in ipairs(spans) do
      for _, t in ipairs(sp.tips) do snaps[#snaps + 1] = t end
      refs[#refs + 1] = sp.uB
    end
    table.sort(snaps)
  end
  if spans and type(anchor) == "table" then
    anchor = {}
    for key, v in pairs(opts.anchor) do anchor[key] = v end
    for _, key in ipairs({"untilS", "fromS", "carS"}) do
      if finite(anchor[key]) then anchor[key] = uOfRaw(spans, anchor[key]) end
    end
  end
  local out, u = resample(src, step, snaps, refs)
  if spans then for i = 1, #out do out[i].sr = rawOfU(spans, u[i]) end end
  if marks then
    M.markSamples(marks, out, function(q) return q.lam end)
    for i = 1, #out do out[i].lam = nil end
  end
  local xyDone, zDone, frame = false, false, nil
  if corridor > 0 then
    local cz = finite(opts.corridorZ) and opts.corridorZ > 0 and opts.corridorZ or 0
    -- with bounds stage 1 is only the reference: the anchor holds its
    -- height, the lateral position belongs to stage 2
    local cAt = type(opts.corridorAt) == "function" and opts.corridorAt or nil
    xyDone, zDone, frame = smoothCorridor(out, u, step, corridor, cz, anchor, bounds ~= nil, cAt, spans)
  end
  if not xyDone then
    smoothField(out, u, "x", opts.smoothIter or 4)
    smoothField(out, u, "y", opts.smoothIter or 4)
  end
  if not zDone then smoothField(out, u, "z", opts.smoothZIter or 8) end
  computeFields(out)
  local path = {pts = out, n = #out, length = out[#out].s, step = step}
  if corridor > 0 then path.corridor = corridor end
  if spans then
    -- the corners' arcs, for the log and the tests
    path.corners = {}
    for i, sp in ipairs(spans) do
      path.corners[i] = {uA = sp.uA, uB = sp.uB, sA = sp.sA, sB = sp.sB, R = sp.R, th = sp.th, hwMin = sp.hwMin,
        c = sp.c, inset = sp.inset, junction = sp.junction, jHw = sp.jHw, hws = sp.hws, mouth = sp.mouth,
        open = sp.open}
      -- (D fix 1) a wide turn's swept area on the raw route's s (vown
      -- cornerShut: the lane mode's arc shut when its area is no longer clear)
      local tw = sp.turn
      if tw and tw.wide and finite(tw.sA) and finite(tw.sB) then path.corners[i].tA, path.corners[i].tB = tw.sA, tw.sB end
    end
  end
  path.turns = turns
  if bounds ~= nil then
    local line
    if corridor <= 0 or type(bounds) ~= "function" then
      line = {ok = false, why = "bounds"}
    elseif not xyDone then
      line = {ok = false, why = "numeric"}
    else
      -- an open corner's full-road bounds (opts.cornerOpen, see M.openCorners)
      local open = spans and M.openSpans(spans, opts) or nil
      local okF, flo, fhi = true, nil, nil
      if open then okF, flo, fhi = pcall(opts.boundsOpen, out) end
      local okCall, lo, hi = pcall(bounds, out)
      if not okCall then
        line = {ok = false, why = "bounds"}
      else
        if open and okF and type(flo) == "table" and type(fhi) == "table" then
          M.openCorners(out, u, open, lo, hi, flo, fhi, opts.cornerOpenExt)
          for i, sp in ipairs(spans) do if path.corners[i] then path.corners[i].open = sp.open end end
        end
        if spans and frame and frame.a then
          M.widenTurns(out, u, frame, spans, lo, hi, opts.cornerOpen ~= nil)
          M.widenMouths(out, u, frame, spans, lo, hi, opts.cornerOpen ~= nil)
        end
        line = solveLine(out, u, frame, lo, hi, anchor, step)
        if line.ok then
          computeFields(out)
          path.length = out[#out].s
        end
      end
    end
    line.ms = (os.clock() - t0) * 1000
    path.line = line
  end
  return path
end

-- A copy of path with every sample moved d(s) m (right-positive) along its
-- right normal, s = the sample's arc length on path; dev grows by the same
-- (the place on the road stays measured from the raw route). The fields
-- (s, tangents, k, kz, grade) are computed anew; path.line is dropped (the
-- copy is not a line choice). nil for a path with fewer than 2 samples.
function M.shift(path, d)
  if type(path) ~= "table" or type(path.pts) ~= "table" or #path.pts < 2 or type(d) ~= "function" then return nil end
  local out = {}
  for i, p in ipairs(path.pts) do
    local q = {}
    for k, v in pairs(p) do q[k] = v end
    local o = d(p.s)
    o = finite(o) and o or 0
    q.x, q.y = p.x + o * p.ty, p.y - o * p.tx
    q.dev = (finite(p.dev) and p.dev or 0) + o
    if o ~= 0 then q.mxL, q.mxR, q.sxL, q.sxR = nil, nil, nil, nil end
    out[i] = q
  end
  computeFields(out)
  local r = {}
  for k, v in pairs(path) do r[k] = v end
  r.pts, r.n, r.length, r.line = out, #out, out[#out].s, nil
  return r
end

-- Index i of the segment [i, i+1] containing arc length s (binary search).
local function segmentAt(path, s)
  local pts, lo, hi = path.pts, 1, path.n - 1
  -- uniform spacing gives a near guess; the binary search makes it exact
  local guess = clamp(floor(s / path.step) + 1, 1, hi)
  if pts[guess].s <= s and pts[guess + 1].s >= s then return guess end
  while lo < hi do
    local mid = floor((lo + hi + 1) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid - 1 end
  end
  return lo
end

local FIELDS = {"x", "y", "z", "hw", "k", "kz", "grade"}

-- Sample interpolated at arc length s (m, clamped to [0, length]); returns a
-- new table with the sample fields and a renormalised tangent.
function M.pointAt(path, s)
  local pts = path.pts
  s = finite(s) and clamp(s, 0, path.length) or 0
  local i = segmentAt(path, s)
  local a, b = pts[i], pts[i + 1]
  local len = b.s - a.s
  local t = len > EPS and clamp((s - a.s) / len, 0, 1) or 0
  local r = {s = s}
  for _, f in ipairs(FIELDS) do r[f] = a[f] + (b[f] - a[f]) * t end
  local tx, ty = a.tx + (b.tx - a.tx) * t, a.ty + (b.ty - a.ty) * t
  local tl = sqrt(tx * tx + ty * ty)
  if tl > EPS then
    r.tx, r.ty = tx / tl, ty / tl
  else
    r.tx, r.ty = a.tx, a.ty
  end
  return r
end

-- Squared distance from (x, y) to segment i, and the horizontal parameter t.
-- With z, the height above the segment counts too: where the route passes
-- over itself (a bridge over an earlier part), the level the car is on wins.
local function segDist2(pts, i, x, y, z)
  local a, b = pts[i], pts[i + 1]
  local ex, ey = b.x - a.x, b.y - a.y
  local l2 = ex * ex + ey * ey
  local t = 0
  if l2 > EPS then t = clamp(((x - a.x) * ex + (y - a.y) * ey) / l2, 0, 1) end
  local qx, qy = a.x + ex * t, a.y + ey * t
  local d = (x - qx) * (x - qx) + (y - qy) * (y - qy)
  if z then
    local dz = z - (a.z + (b.z - a.z) * t)
    d = d + dz * dz
  end
  return d, t
end

local function bestIn(pts, lo, hi, x, y, z)
  local best, bestT, bestD = lo, 0, math.huge
  for i = lo, hi do
    local d, t = segDist2(pts, i, x, y, z)
    if d < bestD then best, bestT, bestD = i, t, d end
  end
  return best, bestT
end

-- Nearest point of the polyline to (x, y), horizontally. hint = segment index
-- from the previous call (searched +-25 segments first). z (optional) picks
-- the segment by 3D distance; lat and dist stay horizontal. Returns
-- {s, lat, i, hw, tx, ty, dist}: lat right-positive (m), dist >= 0 (m, the
-- distance to the end point beyond the ends), tx, ty = segment direction.
function M.project(path, x, y, hint, z)
  local pts, nSeg = path.pts, path.n - 1
  if not finite(z) then z = nil end
  local i, t
  if finite(hint) then
    local c = clamp(floor(hint), 1, nSeg)
    local lo, hi = max(1, c - HINT_WINDOW), min(nSeg, c + HINT_WINDOW)
    i, t = bestIn(pts, lo, hi, x, y, z)
    if (i == lo and lo > 1) or (i == hi and hi < nSeg) then i, t = bestIn(pts, 1, nSeg, x, y, z) end
  else
    i, t = bestIn(pts, 1, nSeg, x, y, z)
  end
  local a, b = pts[i], pts[i + 1]
  local ex, ey = b.x - a.x, b.y - a.y
  local el = sqrt(ex * ex + ey * ey)
  local tx, ty
  if el > EPS then tx, ty = ex / el, ey / el else tx, ty = a.tx, a.ty end
  local qx, qy = a.x + ex * t, a.y + ey * t
  local dx, dy = x - qx, y - qy
  local dist = sqrt(dx * dx + dy * dy)
  local side = dx * ty - dy * tx -- dot with the right vector (ty, -tx)
  local beyond = (i == 1 and t <= 0) or (i == nSeg and t >= 1)
  local lat
  if beyond then
    lat = side
  else
    lat = side >= 0 and dist or -dist
  end
  return {
    s = a.s + (b.s - a.s) * t,
    lat = lat,
    i = i,
    hw = a.hw + (b.hw - a.hw) * t,
    tx = tx,
    ty = ty,
    dist = dist,
  }
end

return M
