-- fearless/cons: static obstacles as constraints of the own driver's line
-- (docs/v0.3.6-line-plan.md 3.5, 10; 0.3.6 subtask 8.4). Pure maths, no game
-- globals; loaded with require("fearless/cons").
--
-- An obstacle is not a frozen manoeuvre (0.3.3: evade.plan / line / stitch)
-- but a constraint of the line choice's corridor: path.build's stage 2 makes
-- the way round it with the least curvature, and the speed profile brakes
-- for it with the learned grip like for a bend.
--
-- A constraint (M.make builds one from the decision window):
--   {id, side = "left" | "right" (the side the car passes on: "left" = the
--    car left of the obstacle), footprint = {quad, ...} (evade.footprint:
--    world quads {{x, y} x 4} of the occupied runs), far = nil | {quad, ...}
--    (optional: the occupied runs beyond the chosen gap on the other side,
--    which cut the other bound), front = {x, y}, back = {x, y} (the centres
--    of the footprint's front and back faces), lat = {l, r} (the obstacle's
--    left and right edge on the decision window, for the log only),
--    shoulder = bool, shoulderMax = nil | m (the 0.3.3 limit of a shoulder
--    candidate: the gap's outer edge less halfWidth and MARGIN, as a
--    magnitude from the raw route; nil = hw + probe.P_MAX - halfWidth -
--    MARGIN, the cell probe's reach), reach = m (the evasion corridor's
--    reach before and after the influence interval, M.rampReach of the
--    decision speed), strip = nil | {pts = {{x, y, z}, ...}, side, outer}
--    (the accepted shoulder strip: the ground-probed line's points in world
--    coordinates, the shoulder's side ("left" | "right", default = side),
--    outer = m the swept probe covered beyond the line (log only)),
--    from = nil | {x, y} (the car's rear axle at the decision, world: the
--    evasion corridor reaches back to it when it lies before influence -
--    reach, so a decision's line may turn from where the car is),
--    returning = nil | true, retEnd = nil | {x, y} (a passed constraint
--    while the driving path comes back: no cut, its corridor from the
--    window's start to retEnd, M.returnEnd; fearless/evader prune),
--    edgeExtra = nil | m (q134b: a shoulder candidate's corners may exceed its
--    allowance by this much, M.EDGE_EXTRA or at level 3 M.EDGE_EXTRA3; validate only),
--    margin = nil | m (0.4.3: the side margin to the footprint in place of
--    EV.MARGIN, apply's cut and validate's clearance; a squeeze past a
--    standing car, fearless/evader ctx.squeeze), vCap = nil | m/s (the
--    planned speed's cap over the influence interval: M.caps),
--    over = nil | true (q134c: a copy of a movable static obstacle's constraint that the car
--    may drive over at level 3 of a standstill, fearless/evader over twin: apply, validate and
--    cutStart ignore it (no cut, no clearance), M.caps still applies its vCap)}.
--
-- What path.build's opts.bounds function receives (the stage-1 frame): the
-- stage-1 samples {s, x, y, z, hw, hwGiven, dev, k, kz, grade, tx, ty};
-- (x, y) is the stage-1 line, dev its offset from the raw route along the
-- frame normal, so the raw route's point is (x, y) - dev * n. The frame's
-- own normals (path.lua smoothCorridor: the raw chord over +-8 m) are not on
-- the samples; like fearless/edge.sideLimits this module uses the stage-1
-- tangent's normal n = (ty, -tx) instead (the stage-1 line is the route
-- without its node jitter: the two differ by a few mrad), or p.nx, p.ny
-- when a sample carries them. lo, hi are offsets of the whole line from the
-- raw route along n, right-positive.
--
-- M.apply(pts, lo, hi, list, car, track, opts) narrows bounds for the
-- constraints in list; one call for both line modes:
--   full   - lo, hi = the line's bounds (line.bounds' function of pts),
--            changed in place;
--   centre - lo, hi = nil: the bounds start at +-line.CENTRE (the 0.3.5
--            centre line), new tables.
-- For every constraint:
--   1. the evasion corridor: over its influence interval +- reach (back
--      to c.from where that lies before it; the window's start for a
--      c.from before the window) the bounds are at least the 0.3.3 road
--      corridor +-(hw - halfWidth - line.EDGE_MARGIN) (hw of the sample, given or the window's assumed
--      3 m, capped at line.hwMax(p)), also in the centre mode and on an
--      unprobed edge (the solved line is ground-probed like in 0.3.3). A
--      side the edge map (opts.edgeMap, fearless/edge) found bad is not
--      widened, the inside of a tight bend keeps line's INNER_GAP cap, and
--      the widening holds its full width over all of influence +- reach and
--      tapers at line.BOUND_SLOPE outside it (over (wantMax - line.CENTRE) /
--      BOUND_SLOPE, wantMax the constraint's largest wanted magnitude; it
--      never narrows the bounds it started from). A shoulder constraint
--      without a strip also widens its side to shoulderMax; with a strip
--      that side reaches the strip's line (+ STRIP_SLACK) where it lies off
--      the road (the line may only come back towards the road);
--   2. the cut over the influence interval [front face - car.front -
--      FACE_GAP, back face + car.rear + FACE_GAP] (rear-axle arc length,
--      the samples just outside it included): passing left hi <= the
--      footprint's left edge - MARGIN - halfWidth - track, passing right
--      lo >= its right edge + MARGIN + halfWidth + track (far cuts the
--      other bound the same way). Each footprint (and far) quad cuts over
--      its own interval [its front - car.front - FACE_GAP, its back +
--      car.rear + FACE_GAP] with its own edge (0.3.6 8.5: a long
--      obstacle's footprint has a quad per length step, so the line follows
--      a narrowing or widening obstacle; BOUND_SLOPE keeps it smooth); a
--      single quad gives the whole interval. The edges are the extremes of
--      the quads' corners, each projected onto the window at its own
--      place (where the sample normals through it cross), so they come
--      from the world coordinates in every window and a window shifted by
--      metres gives the same cut.
-- Returns true, lo, hi, info ({spans = {{id, sA, sB, i0, i1, cap, reach, s0,
-- taper}}}) or
-- false, why, info: "empty" (lo > hi at a sample: info.i, info.s, its lo,
-- hi, hw, x, y and faceLo / gapLo, faceHi / gapHi: the cut faces' lateral
-- and gap that set its bounds, nil for a corridor bound),
-- "unprojected" (a footprint corner does not lie on the window: before its
-- start, beyond its end or farther than LAT_MAX from the route; or the
-- influence interval misses the window), "pts" | "car" | "bounds" |
-- "constraint" (bad input). The samples get blo, bhi (the log's bounds)
-- and nlo, nhi (the bounds apply started from: the line mode's own).
--
-- path.build wiring (part B): M.bounds(lineFn, list, car, track, opts)
-- returns the opts.bounds function and a result table: lineFn = the line
-- mode's bounds function (line.bounds("full", ...)) or nil (centre). The
-- function raises on a failure, so path.build reports line {ok = false, why
-- = "bounds"}; res.why then holds apply's reason. A failed build with
-- constraints never falls back to an unbounded line: the caller keeps the
-- validated path (docs/v0.3.6-line-plan.md 10.1, 10.3).
--
-- The other functions: validate (a solved path against the constraints),
-- feasible / brakeNeed (the braking envelope at the car), passTime (the
-- side choice's measure), localPts (the decision's local window), passed,
-- make, rampReach, stripProfile(pts, world) (a world polyline {{x, y}, ...},
-- e.g. a probed strip's line, as a lateral profile {s = {...}, lat = {...}}
-- on the samples pts (s, x, y, dev and their normals), or nil; fearless/meet
-- reads it: line cannot require cons).
local EV = require("fearless/evade")
local LN = require("fearless/line")
local P = require("fearless/path")
local SP = require("fearless/speed")
local PR = require("fearless/probe")
local ED = require("fearless/edge")

local M = {}

local sqrt, abs, min, max, floor, huge = math.sqrt, math.abs, math.min, math.max, math.floor, math.huge

-- m: the evasion corridor's least reach before and after the influence
-- interval, and s of the decision speed beyond it (max(RAMP_MIN, RAMP_T *
-- v): 100 m at 40 m/s). The widening tapers in before it and out after it
-- over (wantMax - CENTRE) / BOUND_SLOPE (~ 25 m on a road corridor).
M.RAMP_MIN = 40
M.RAMP_T = 2.5
-- s of reaction before the braking envelope applies (evader.REACT)
M.REACT = 0.25
-- m: validate's tolerance on the clearance (MARGIN - CLEAR_TOL) and on the
-- corners beyond the road edge (hw + EDGE_TOL)
M.CLEAR_TOL = 0.1
M.EDGE_TOL = 0.1
-- m: the most a standstill's escalation (q134b, fearless/evader ctx.escalate level 2) lets a
-- shoulder candidate's corners exceed the shoulder allowance (c.edgeExtra)
M.EDGE_EXTRA = 0.4
-- m: the same at escalation level 3 (q156: the 0.4.33 drive stood 60 s behind a queue on a
-- narrow road, its corners 0.12 m over the level-2 allowance; the ground probe still decides)
M.EDGE_EXTRA3 = 1.0
-- m between validate's car rectangles
M.VALIDATE_STEP = 1
-- m/s: passTime's speed floor (a profile that stops costs time, not infinity)
M.V_FLOOR = 0.5
-- m: passTime is measured to the influence interval's end + PASS_AFTER
M.PASS_AFTER = 100
-- m: the decision's local solve, from LOCAL_BACK behind the car to
-- LOCAL_REACH ahead (docs/v0.3.6-line-plan.md 10.7)
M.LOCAL_REACH = 400
M.LOCAL_BACK = 20
-- m: the farthest a footprint corner may lie from the route (a farther one
-- is on another part of the road: the route changed)
M.LAT_MAX = 15
-- m: the half-width of a sample without one (path's and the window's default)
M.HW_DEFAULT = 3
-- m: the swept ground probe's margin beyond the car's sides (probe.newGround
-- opts.swept); validate lets the corners that far beyond an accepted strip
M.SWEPT_PAD = 0.3
-- m: an accepted strip's line may be left by this much towards the
-- shoulder (the line touched the cut where it passed the obstacle, and a
-- later window's projection differs by millimetres to centimetres; the
-- swept probe covered SWEPT_PAD beyond the car's side)
M.STRIP_SLACK = 0.1
-- samples searched around a projection hint before the whole window
local HINT = 30
local EPS = 1e-9

local function finite(x)
  return type(x) == "number" and x == x and x > -huge and x < huge
end

local function num(x, default)
  if finite(x) then return x end
  return default
end

local function sideOf(x)
  if x == "left" or x == "L" then return "left" end
  if x == "right" or x == "R" then return "right" end
  return nil
end

-- The car's halfWidth, front, rear (m from the rear axle), or nil.
-- The side margin (m) a constraint keeps to its footprint: its own (a
-- squeeze past a standing car, fearless/evader ctx.squeeze) or EV.MARGIN.
local function marginOf(c)
  local m = type(c) == "table" and c.margin
  return finite(m) and m >= 0 and m or EV.MARGIN
end

local function carDims(car)
  if type(car) ~= "table" then return nil end
  local h, f, r = car.halfWidth, car.front, car.rear
  if not (finite(h) and h > 0 and finite(f) and f >= 0 and finite(r) and r >= 0) then return nil end
  return h, f, r
end

-- The evasion corridor's reach (m) for decision speed v (m/s).
function M.rampReach(v)
  return max(M.RAMP_MIN, M.RAMP_T * max(num(v, 0), 0))
end

-- Same as line's: the magnitudes b may grow by at most slope per m of s.
local function limitSlope(pts, b, slope)
  for i = 2, #pts do b[i] = min(b[i], b[i - 1] + slope * (pts[i].s - pts[i - 1].s)) end
  for i = #pts - 1, 1, -1 do b[i] = min(b[i], b[i + 1] + slope * (pts[i + 1].s - pts[i].s)) end
end

-- Frame --------------------------------------------------------------------

-- The raw route under the samples and its normals (see the header).
local function frameOf(pts)
  local n = #pts
  local fr = {n = n, s = {}, rx = {}, ry = {}, nx = {}, ny = {}}
  for i = 1, n do
    local p = pts[i]
    local nx, ny
    if finite(p.nx) and finite(p.ny) then
      nx, ny = p.nx, p.ny
    else
      local tx, ty = p.tx, p.ty
      if not (finite(tx) and finite(ty)) or tx * tx + ty * ty < EPS then
        local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
        tx, ty = b.x - a.x, b.y - a.y
      end
      local l = sqrt(tx * tx + ty * ty)
      if l < EPS then tx, ty, l = 1, 0, 1 end
      nx, ny = ty / l, -tx / l
    end
    local dev = num(p.dev, 0)
    fr.s[i], fr.nx[i], fr.ny[i] = p.s, nx, ny
    fr.rx[i], fr.ry[i] = p.x - dev * nx, p.y - dev * ny
  end
  return fr
end

local function along(fr, i, x, y) return -(x - fr.rx[i]) * fr.ny[i] + (y - fr.ry[i]) * fr.nx[i] end
local function across(fr, i, x, y) return (x - fr.rx[i]) * fr.nx[i] + (y - fr.ry[i]) * fr.ny[i] end

-- Where the normals of samples i and i+1 enclose (x, y): s, lat, else nil.
local function crossing(fr, i, x, y)
  local a0, a1 = along(fr, i, x, y), along(fr, i + 1, x, y)
  if a0 >= 0 and (a1 < 0 or (i == fr.n - 1 and a1 <= 0)) then
    local t = a0 > a1 and a0 / (a0 - a1) or 0
    local l0 = across(fr, i, x, y)
    return fr.s[i] + (fr.s[i + 1] - fr.s[i]) * t, l0 + (across(fr, i + 1, x, y) - l0) * t
  end
  return nil
end

-- The point's place on the window: s, lat (right-positive, from the raw
-- route), segment i; or nil, "before" | "after" | "far". hint: a segment
-- near it (the previous corner's): searched first.
local function frameProject(fr, x, y, hint)
  local n = fr.n
  local bestI, bestS, bestLat
  local function scan(lo, hi)
    for i = lo, hi do
      local s, l = crossing(fr, i, x, y)
      if s and (not bestLat or abs(l) < abs(bestLat)) then bestI, bestS, bestLat = i, s, l end
    end
  end
  if finite(hint) then scan(max(1, hint - HINT), min(n - 1, hint + HINT)) end
  if not bestLat or abs(bestLat) > M.LAT_MAX then scan(1, n - 1) end
  if bestLat and abs(bestLat) <= M.LAT_MAX then return bestS, bestLat, bestI end
  if along(fr, 1, x, y) < 0 then return nil, "before" end
  if along(fr, n, x, y) > 0 then return nil, "after" end
  return nil, "far"
end

-- The extremes of quads' corners on the window: sMin, sMax, latMin, latMax,
-- or nil, why.
local function quadsOn(fr, quads, extra)
  if type(quads) ~= "table" or #quads == 0 then return nil, "constraint" end
  local sMin, sMax, latMin, latMax, hint = huge, -huge, huge, -huge, nil
  local function add(q)
    if type(q) ~= "table" or not (finite(q.x) and finite(q.y)) then return "constraint" end
    local s, l, i = frameProject(fr, q.x, q.y, hint)
    if not s then return "unprojected" end
    hint = i
    sMin, sMax, latMin, latMax = min(sMin, s), max(sMax, s), min(latMin, l), max(latMax, l)
    return nil
  end
  for _, quad in ipairs(quads) do
    if type(quad) ~= "table" or #quad < 3 then return nil, "constraint" end
    for _, q in ipairs(quad) do
      local why = add(q)
      if why then return nil, why end
    end
  end
  for _, q in ipairs(extra or {}) do
    -- the face centres place the faces only (they lie on the footprint)
    if type(q) == "table" and finite(q.x) and finite(q.y) then
      local s = frameProject(fr, q.x, q.y, hint)
      if not s then return nil, "unprojected" end
      sMin, sMax = min(sMin, s), max(sMax, s)
    end
  end
  return sMin, sMax, latMin, latMax
end

-- Each quad's own cut interval and edges on the window: {{sA, sZ, latL,
-- latR}, ...} (the quads already projected by quadsOn).
local function quadParts(fr, quads, front, rear, faceGap)
  local out = {}
  for k, quad in ipairs(quads) do
    local s0, s1, l, r = quadsOn(fr, {quad})
    out[k] = {sA = s0 - front - faceGap, sZ = s1 + rear + EV.FACE_GAP, latL = l, latR = r}
  end
  return out
end

-- A world polyline's lateral profile on the window: {s = {...}, lat = {...}}
-- of its points that lie on it (in s order), or nil.
local function profileOn(fr, pts)
  if type(pts) ~= "table" then return nil end
  local out, hint = {s = {}, lat = {}}, nil
  for _, q in ipairs(pts) do
    if type(q) == "table" and finite(q.x) and finite(q.y) then
      local s, l, i = frameProject(fr, q.x, q.y, hint)
      if s and (#out.s == 0 or s > out.s[#out.s] + 1e-6) then
        out.s[#out.s + 1], out.lat[#out.lat + 1], hint = s, l, i
      end
    end
  end
  if #out.s < 2 then return nil end
  return out
end

-- A world polyline's lateral profile on the samples pts (see the header).
function M.stripProfile(pts, world)
  if type(pts) ~= "table" or #pts < 2 then return nil end
  return profileOn(frameOf(pts), world)
end

-- The profile's lat at s, or nil outside it.
local function profileAt(pf, s)
  local ss = pf.s
  if s < ss[1] - 1e-6 or s > ss[#ss] + 1e-6 then return nil end
  local lo, hi = 1, #ss
  while hi - lo > 1 do
    local mid = floor((lo + hi) / 2)
    if ss[mid] <= s then lo = mid else hi = mid end
  end
  local span = ss[hi] - ss[lo]
  local t = span > EPS and min(1, max(0, (s - ss[lo]) / span)) or 0
  return pf.lat[lo] + (pf.lat[hi] - pf.lat[lo]) * t
end

-- Where the evasion corridor of c starts (arc length): s0 = sA - reach,
-- or the place of c.from (the car's rear axle at the decision, world
-- {x, y}) when it lies before that (the corridor reaches back to the car,
-- so the line may start the way round from where the car decided; the
-- ground probe covers the line from the car). projectFn(x, y) -> s | nil,
-- "before" | ...; a place before the window's start gives sFirst.
local function corridorStart(c, s0, projectFn, sFirst)
  local f = c.from
  if type(f) ~= "table" or not (finite(f.x) and finite(f.y)) then return s0 end
  local s, why = projectFn(f.x, f.y)
  if not s and why == "before" then s = sFirst end
  if finite(s) and s < s0 then return s end
  return s0
end

-- One constraint on the window: its spans and edges, or nil, why.
local function project(fr, c, front, rear)
  if type(c) ~= "table" then return nil, "constraint" end
  local side = sideOf(c.side)
  if not side then return nil, "constraint" end
  local sF, sB, latL, latR = quadsOn(fr, c.footprint, {c.front, c.back})
  if not sF then return nil, sB end
  -- At crawl speed the sidestep can finish as the bumper reaches the
  -- padded face. validate still checks the swept body over FACE_GAP.
  local faceGap = (c.queueSqueeze or c.crawl) and 0 or EV.FACE_GAP
  local pj = {c = c, side = side, sF = sF, sB = sB, latL = latL, latR = latR,
    sA = sF - front - faceGap, sZ = sB + rear + EV.FACE_GAP,
    reach = finite(c.reach) and c.reach > 0 and c.reach or M.RAMP_MIN}
  pj.s0 = corridorStart(c, pj.sA - pj.reach, function(x, y) return frameProject(fr, x, y) end, fr.s[1])
  pj.parts = quadParts(fr, c.footprint, front, rear, faceGap)
  if c.far ~= nil then
    local _, _, fL, fR = quadsOn(fr, c.far)
    if not fL then return nil, fR end
    pj.farParts = quadParts(fr, c.far, front, rear, EV.FACE_GAP)
  end
  if type(c.strip) == "table" then
    pj.strip = profileOn(fr, c.strip.pts)
    pj.stripSide = sideOf(c.strip.side) or side
  end
  return pj
end

-- A returning constraint on the window (0.3.6 8.4: its cut is passed, its
-- evasion corridor stays while the driving path comes back within the line
-- mode's own bounds, see M.returnEnd): the corridor from the window's start
-- to c.retEnd (world, the corridor's end when the cut was passed), no cut;
-- nil once that end lies before the window.
local function returningOn(fr, c)
  local side, e = sideOf(c.side), c.retEnd
  if not side or type(e) ~= "table" or not (finite(e.x) and finite(e.y)) then return nil end
  local s, why = frameProject(fr, e.x, e.y)
  if not s then
    if why ~= "after" then return nil end
    s = fr.s[fr.n]
  end
  local reach = finite(c.reach) and c.reach > 0 and c.reach or M.RAMP_MIN
  local pj = {c = c, side = side, returning = true, sF = -huge, sB = -huge, sA = -huge, sZ = s - reach,
    reach = reach, s0 = fr.s[1]}
  if type(c.strip) == "table" then
    pj.strip = profileOn(fr, c.strip.pts)
    pj.stripSide = sideOf(c.strip.side) or side
  end
  return pj
end

-- True when the edge map found the side (-1 left, 1 right) of sample i bad.
local function badAt(map, fr, i, hw, dir)
  local e = hw - LN.EDGE_MARGIN
  if e < ED.EDGE_MIN then return false end
  local nx, ny = dir * fr.nx[i], dir * fr.ny[i]
  return ED.query(map, fr.rx[i] + e * nx, fr.ry[i] + e * ny, nx, ny) == "bad"
end

-- The least c.edge (m, negative: the body beyond the paved edge) a
-- constraint may ask (0.4.7 S, fearless/pass SHOULDER).
M.SHOULDER_MAX = 0.5

-- True when the edge map accepts a shoulder sh m beyond the paved edge on
-- side dir (-1 left, 1 right) over the samples of pts (path samples) within
-- [s0, s1] (0.4.7 S, fearless/pass SHOULDER; fearless_vown passShoulder):
-- at every sample with a given width the outer survey's flat extent
-- (fearless/edge outerLaterals fL / fR: no kerb, no bad record) reaches at
-- least hw + sh, and its edge point is not bad. A sample not yet surveyed
-- refuses it ("probed and accepted" only). Returns ok, why ("ground" |
-- "survey"), s. (0.4.7 pass-047 6, Codex M3) No sample with a given width
-- in [s0, s1] (an empty survey: every point hwGiven false) refuses it
-- ("survey"): nothing was surveyed.
function M.shoulderGround(map, pts, s0, s1, dir, sh)
  if type(map) ~= "table" or type(pts) ~= "table" or #pts < 2 then return false, "survey" end
  local i0, i1 = nil, nil
  for i = 1, #pts do
    local q = pts[i].s
    if q >= s0 and q <= s1 then
      i0, i1 = i0 or i, i
    end
  end
  if not i0 then return false, "survey" end
  i0, i1 = max(1, i0 - 1), min(#pts, i1 + 1)
  local sub = {}
  for i = i0, i1 do sub[#sub + 1] = pts[i] end
  local out = ED.outerLaterals(map, sub)
  local fr = frameOf(sub)
  local flat = dir < 0 and out.fL or out.fR
  local n = 0
  for i = 1, #sub do
    local p = sub[i]
    if p.s >= s0 and p.s <= s1 and p.hwGiven ~= false and finite(p.hw) then
      n = n + 1
      local hw = min(p.hw, LN.hwMax(p))
      if badAt(map, fr, i, hw, dir) then return false, "ground", p.s end
      local f = flat[i]
      if not f then return false, "survey", p.s end
      if f < p.hw + sh then return false, "ground", p.s end
    end
  end
  if n == 0 then return false, "survey" end
  return true
end

-- Bounds -------------------------------------------------------------------

-- (q134c) list without its over constraints (a copy of an obstacle the car drives over,
-- fearless/evader over twin): their footprint is neither cut nor kept clear of. The list
-- itself when it has none, so a list without one behaves as before. M.caps is the one use
-- that keeps them (their speed cap).
local function clearing(list)
  if type(list) ~= "table" then return list end
  local any = false
  for _, c in ipairs(list) do
    if type(c) == "table" and c.over == true then any = true break end
  end
  if not any then return list end
  local out = {}
  for _, c in ipairs(list) do
    if not (type(c) == "table" and c.over == true) then out[#out + 1] = c end
  end
  return out
end

-- See the header. opts: {edgeMap = fearless/edge map} (optional).
function M.apply(pts, lo, hi, list, car, track, opts)
  list = clearing(list)
  if type(pts) ~= "table" or #pts < 2 then return false, "pts" end
  local n = #pts
  for i = 1, n do
    local p = pts[i]
    if type(p) ~= "table" or not (finite(p.x) and finite(p.y) and finite(p.s)) then return false, "pts" end
  end
  local half, front, rear = carDims(car)
  if not half then return false, "car" end
  track = finite(track) and track >= 0 and track or LN.TRACK_FLOOR
  if lo == nil and hi == nil then
    lo, hi = {}, {}
    for i = 1, n do lo[i], hi[i] = -LN.CENTRE, LN.CENTRE end
  elseif type(lo) ~= "table" or type(hi) ~= "table" then
    return false, "bounds"
  end
  for i = 1, n do
    if not (finite(lo[i]) and finite(hi[i])) then return false, "bounds" end
    -- the line mode's own bounds, before the constraints: where a solved
    -- line lies outside them only the ground probe proves the ground
    pts[i].nlo, pts[i].nhi = lo[i], hi[i]
  end
  local info = {spans = {}}
  if type(list) ~= "table" or #list == 0 then
    for i = 1, n do pts[i].blo, pts[i].bhi = lo[i], hi[i] end
    return true, lo, hi, info
  end
  local fr = frameOf(pts)
  local projs = {}
  for k, c in ipairs(list) do
    if type(c) == "table" and c.returning then
      projs[#projs + 1] = returningOn(fr, c)
    else
      local pj, why = project(fr, c, front, rear)
      if not pj then return false, why, {k = k, id = type(c) == "table" and c.id or nil} end
      if pj.sZ < fr.s[1] or pj.sA > fr.s[n] then return false, "unprojected", {k = k, id = c.id} end
      projs[#projs + 1] = pj
    end
  end
  local map = type(opts) == "table" and type(opts.edgeMap) == "table" and opts.edgeMap or nil

  -- 1. the evasion corridors: wanted magnitudes, then the slope
  local magL, magR = {}, {}
  for i = 1, n do magL[i], magR[i] = -lo[i], hi[i] end
  -- the wanted magnitudes of constraint c at sample i. The edge map's bad
  -- records within an edge cell (edge.CELL) of the obstacle (its front and
  -- back faces) are not the road's: the edge probe's centre and mid rays
  -- land on the obstacle itself there (a pole in the middle reads as a
  -- kerb on both sides). The corridor widens there regardless; the solved
  -- line, outside the line mode's bounds, is ground-probed (fearless/evader,
  -- 0.3.6 8.4 part B).
  -- A shoulder candidate's side widens unless the edge map found it bad
  -- (0.4.5 PF 1): a merely narrow road (no room, hw - half - EDGE_MARGIN
  -- <= 0, an island's nose) is not a closed side; the evader's swept ground
  -- probe decides the ground (c.kerbProbe set: densely, probe KERB_H).
  -- bads[i]: the bad sides at sample i ("L", "R").
  local bads = {}
  local function wanted(c, side, strip, i, pj)
    local p = pts[i]
    local hw = min(finite(p.hw) and p.hw > 0 and p.hw or M.HW_DEFAULT, LN.hwMax(p))
    local road = max(hw - half - LN.EDGE_MARGIN, 0)
    local wL, wR = road, road
    if c.way then
      wL = max(wL, (p.wl or 0) - half - LN.EDGE_MARGIN)
      wR = max(wR, (p.wr or 0) - half - LN.EDGE_MARGIN)
    end
    -- (an overtake's passing side: its own edge margin, c.edge, the pass
    -- fit's (fearless/pass edge: NARROW_EDGE_MARGIN + the tracking floor);
    -- 0.4.6 E: EDGE_MARGIN 0.4 refused "empty" a pass the fit had accepted,
    -- 0.02 m short; the line off the lane mode's bounds is ground-probed as
    -- before)
    if c.edge then
      local re = max(hw - half - c.edge, 0)
      if side == "left" then wL = re elseif side == "right" then wR = re end
    end
    local badL, badR = false, false
    local own = pj and p.s >= pj.sF - ED.CELL and p.s <= pj.sB + ED.CELL
    if map and not own then
      badL, badR = badAt(map, fr, i, hw, -1), badAt(map, fr, i, hw, 1)
      if badL then wL = 0 end
      if badR then wR = 0 end
      if badL or badR then bads[i] = (badL and "L" or "") .. (badR and "R" or "") end
    end
    if c.shoulder == true and not strip then
      local sh = finite(c.shoulderMax) and c.shoulderMax or hw + PR.P_MAX - half - EV.MARGIN
      if side == "left" and not badL then wL = max(wL, sh) end
      if side == "right" and not badR then wR = max(wR, sh) end
      -- (PF fix 2) a side opened with no road room there: the evader's
      -- swept probe of it casts the low kerb chords (probe KERB_H)
      if road <= 0 and ((side == "left" and not badL) or (side == "right" and not badR)) then c.kerbProbe = true end
    end
    -- the inside of a tight bend keeps line's cap (k > 0 bends right)
    local k = num(p.k, 0)
    if k ~= 0 then
      local inner = max(1 / abs(k) - half - LN.INNER_GAP, LN.CENTRE)
      if k > 0 then wR = min(wR, inner) else wL = min(wL, inner) end
    end
    return wL, wR
  end
  for _, pj in ipairs(projs) do
    local c = pj.c
    local s0, s1 = pj.s0, pj.sZ + pj.reach
    -- the full width holds over all of [s0, s1]: the taper in runs before
    -- s0 and the taper out after s1, each over the constraint's largest
    -- wanted widening at BOUND_SLOPE
    local wantMax = 0
    for i = 1, n do
      if pts[i].s >= s0 and pts[i].s <= s1 then
        local wL, wR = wanted(c, pj.side, pj.strip, i, pj)
        wantMax = max(wantMax, wL, wR)
      end
    end
    local taper = max(wantMax - LN.CENTRE, 0) / LN.BOUND_SLOPE
    pj.taper = taper
    for i = 1, n do
      local s = pts[i].s
      if s >= s0 - taper and s <= s1 + taper then
        local wL, wR = wanted(c, pj.side, pj.strip, i, pj)
        local drop = LN.BOUND_SLOPE * max(s0 - s, s - s1, 0)
        if wL > 0 then magL[i] = max(magL[i], wL - drop) end
        if wR > 0 then magR[i] = max(magR[i], wR - drop) end
      end
    end
  end
  limitSlope(pts, magL, LN.BOUND_SLOPE)
  limitSlope(pts, magR, LN.BOUND_SLOPE)
  for i = 1, n do lo[i], hi[i] = -magL[i], magR[i] end
  -- an accepted strip: its side reaches the strip's line (a proven line,
  -- not slope-limited: it touches the cut where it passes the obstacle)
  for _, pj in ipairs(projs) do
    if pj.strip then
      local s0, s1 = pj.sA - pj.reach, pj.sZ + pj.reach
      for i = 1, n do
        local s = pts[i].s
        if s >= s0 and s <= s1 then
          local l = profileAt(pj.strip, s)
          if l then
            if pj.stripSide == "left" then
              lo[i] = min(lo[i], l - M.STRIP_SLACK)
            else
              hi[i] = max(hi[i], l + M.STRIP_SLACK)
            end
          end
        end
      end
    end
  end

  -- 2. the cuts over the influence intervals (none for a returning one)
  local cuts = {}
  for _, pj in ipairs(projs) do
    if not pj.returning then cuts[#cuts + 1] = pj end
  end
  -- the samples of [sA, sZ], those just outside it included
  local function span(sA, sZ)
    local i0, i1 = 1, n
    for i = 1, n do
      if pts[i].s <= sA then i0 = i else break end
    end
    for i = n, 1, -1 do
      if pts[i].s >= sZ then i1 = i else break end
    end
    return i0, i1
  end
  -- (the face that set each sample's cut bound and its gap, for the
  -- "empty" info: 0.4.7 pass-047 1)
  local faceL, faceR = {}, {}
  for _, pj in ipairs(cuts) do
    local i0, i1 = span(pj.sA, pj.sZ)
    local gap = marginOf(pj.c) + half + track
    local left = pj.side == "left"
    local cap = left and pj.latL - gap or pj.latR + gap
    -- each quad over its own interval: the passed side's bound
    for _, q in ipairs(pj.parts) do
      local q0, q1 = span(q.sA, q.sZ)
      for i = q0, q1 do
        if left then
          if q.latL - gap < hi[i] then hi[i], faceR[i] = q.latL - gap, {q.latL, gap} end
        elseif q.latR + gap > lo[i] then
          lo[i], faceL[i] = q.latR + gap, {q.latR, gap}
        end
      end
    end
    -- and the far quads the other bound
    for _, q in ipairs(pj.farParts or {}) do
      local q0, q1 = span(q.sA, q.sZ)
      for i = q0, q1 do
        if left then
          if q.latR + gap > lo[i] then lo[i], faceL[i] = q.latR + gap, {q.latR, gap} end
        elseif q.latL - gap < hi[i] then
          hi[i], faceR[i] = q.latL - gap, {q.latL, gap}
        end
      end
    end
    info.spans[#info.spans + 1] = {id = pj.c.id, sA = pj.sA, sB = pj.sZ, i0 = i0, i1 = i1, cap = cap,
      reach = pj.reach, taper = pj.taper, s0 = pj.s0}
  end
  -- Start near the clearance bound. For the wider retry, shift toward the
  -- outside beside the car, leaving the full corridor for the approach.
  for _, pj in ipairs(cuts) do
    if pj.c.queueSqueeze then
      local i0, i1 = span(pj.c.wideRight and pj.sF or pj.sA, pj.sZ)
      for i = i0, i1 do
        if pj.c.wideRight then
          lo[i] = max(lo[i], hi[i] - 0.1)
        else
          hi[i] = min(hi[i], lo[i] + 0.05)
        end
      end
    end
  end
  for i = 1, n do
    pts[i].blo, pts[i].bhi = lo[i], hi[i]
    if lo[i] > hi[i] + EPS then
      -- the failing sample (0.4.5 PF 1: logged by the evader's reject) and
      -- the nearest sample with an edge-map bad side (its sides and s)
      info.i, info.s, info.lo, info.hi, info.hw = i, pts[i].s, lo[i], hi[i], pts[i].hw
      -- (0.4.7 pass-047 1) the sample's world place, and the cut faces that
      -- set its bounds (the obstacle's face lateral on the window and the
      -- gap kept to it: margin + halfWidth + track; nil = a corridor bound)
      info.x, info.y = pts[i].x, pts[i].y
      local fl, fh = faceL[i], faceR[i]
      info.faceLo, info.gapLo = fl and fl[1], fl and fl[2]
      info.faceHi, info.gapHi = fh and fh[1], fh and fh[2]
      for d = 0, n do
        local j = bads[i - d] and i - d or bads[i + d] and i + d or nil
        if j then
          info.bad, info.badS = bads[j], pts[j].s
          break
        end
      end
      return false, "empty", info
    end
  end
  return true, lo, hi, info
end

-- The opts.bounds function for path.build (see the header) and its result
-- {ok, why, info}, overwritten by every call.
function M.bounds(lineFn, list, car, track, opts)
  local res = {}
  return function(pts)
    local lo, hi
    if lineFn then lo, hi = lineFn(pts) end
    local ok, a, b, info = M.apply(pts, lo, hi, list, car, track, opts)
    res.ok = ok
    if not ok then
      res.why, res.info = a, b
      error("cons: " .. tostring(a), 0)
    end
    res.why, res.info = nil, info
    return a, b
  end, res
end

-- Validation ---------------------------------------------------------------

-- The path's dev (offset from the raw route) at segment i, arc length s.
local function devAt(path, i, s)
  local a, b = path.pts[i], path.pts[i + 1] or path.pts[i]
  local da, db = num(a.dev, 0), num(b.dev, 0)
  local len = b.s - a.s
  local t = len > EPS and min(1, max(0, (s - a.s) / len)) or 0
  return da + (db - da) * t
end

-- A point's place on a built path: s, raw-route lat, hw, segment; nil when
-- it lies beyond the path's ends or farther than LAT_MAX.
local function onPath(path, x, y, hint)
  local pr = P.project(path, x, y, hint)
  local i, nSeg = pr.i, path.n - 1
  local a, b = path.pts[i], path.pts[i + 1]
  if (i == 1 and pr.s <= a.s + 1e-9 and pr.dist > 1e-6 and (x - a.x) * a.tx + (y - a.y) * a.ty < 0)
    or (i == nSeg and pr.s >= b.s - 1e-9 and (x - b.x) * b.tx + (y - b.y) * b.ty > 0)
    or pr.dist > M.LAT_MAX then
    return nil
  end
  return pr.s, pr.lat + devAt(path, i, pr.s), pr.hw, i
end

-- validate's view of a returning constraint (see returningOn): its
-- corridor from the path's start to c.retEnd, no clearance check; nil once
-- that end lies before the path.
local function onPathReturning(path, c)
  local side, e = sideOf(c.side), c.retEnd
  if not side or type(e) ~= "table" or not (finite(e.x) and finite(e.y)) then return nil end
  local s = onPath(path, e.x, e.y)
  if not s then
    if P.project(path, e.x, e.y).s <= 1e-6 then return nil end
    s = path.length
  end
  local reach = finite(c.reach) and c.reach > 0 and c.reach or M.RAMP_MIN
  local r = {c = c, side = side, quads = {}, sA = huge, sZ = s - reach, reach = reach, s0 = 0}
  if type(c.strip) == "table" and type(c.strip.pts) == "table" then
    local pf, h = {s = {}, lat = {}}, nil
    for _, q in ipairs(c.strip.pts) do
      if type(q) == "table" and finite(q.x) and finite(q.y) then
        local qs, l, _, i = onPath(path, q.x, q.y, h)
        if qs and (#pf.s == 0 or qs > pf.s[#pf.s] + 1e-6) then pf.s[#pf.s + 1], pf.lat[#pf.lat + 1], h = qs, l, i end
      end
    end
    if #pf.s >= 2 then r.strip, r.stripSide = pf, sideOf(c.strip.side) or side end
  end
  return r
end

-- validate's view of one constraint on the path, or nil, why.
local function onPathCons(path, c, front, rear)
  if type(c) ~= "table" or not sideOf(c.side) or type(c.footprint) ~= "table" or #c.footprint == 0 then
    return nil, "constraint"
  end
  local sMin, sMax, hint = huge, -huge, nil
  local quads = {}
  for _, set in ipairs({c.footprint, c.far or {}}) do
    for _, quad in ipairs(set) do
      if type(quad) ~= "table" or #quad < 3 then return nil, "constraint" end
      quads[#quads + 1] = quad
      if set == c.footprint then
        for _, q in ipairs(quad) do
          if type(q) ~= "table" or not (finite(q.x) and finite(q.y)) then return nil, "constraint" end
          local s, _, _, i = onPath(path, q.x, q.y, hint)
          if not s then return nil, "unprojected" end
          hint = i
          sMin, sMax = min(sMin, s), max(sMax, s)
        end
      end
    end
  end
  local r = {c = c, side = sideOf(c.side), quads = quads, sA = sMin - front - EV.FACE_GAP,
    sZ = sMax + rear + EV.FACE_GAP, reach = finite(c.reach) and c.reach > 0 and c.reach or M.RAMP_MIN}
  r.s0 = corridorStart(c, r.sA - r.reach, function(x, y)
    local s = onPath(path, x, y)
    if s then return s end
    if P.project(path, x, y).s <= 1e-6 then return nil, "before" end
    return nil
  end, 0)
  if type(c.strip) == "table" and type(c.strip.pts) == "table" then
    local pf, h = {s = {}, lat = {}}, nil
    for _, q in ipairs(c.strip.pts) do
      if type(q) == "table" and finite(q.x) and finite(q.y) then
        local s, l, _, i = onPath(path, q.x, q.y, h)
        if s and (#pf.s == 0 or s > pf.s[#pf.s] + 1e-6) then pf.s[#pf.s + 1], pf.lat[#pf.lat + 1], h = s, l, i end
      end
    end
    if #pf.s >= 2 then r.strip, r.stripSide = pf, sideOf(c.strip.side) or r.side end
  end
  return r
end

-- How far (m, a magnitude from the raw route) a corner may lie on side
-- ("left" | "right") at s with road half-width hw.
-- A shoulder side without a strip also covers apply's taper outside the
-- corridor (the bounds there come down from shoulderMax at BOUND_SLOPE).
-- room: the paved room of a one-way carriageway there (q113, c.way; nil: none).
local function allowance(regions, side, s, hw, cap, half, room)
  local allow = min(hw, cap) + M.EDGE_TOL
  for _, r in ipairs(regions) do
    local s0, s1 = r.s0, r.sZ + r.reach
    if r.c.way and room then allow = max(allow, room + M.EDGE_TOL) end
    if r.strip and r.stripSide == side then
      if s >= s0 and s <= s1 then
        local l = profileAt(r.strip, s)
        if l then allow = max(allow, abs(l) + half + M.SWEPT_PAD + M.EDGE_TOL) end
      end
    elseif r.c.shoulder == true and not r.strip and r.side == side then
      local sh = finite(r.c.shoulderMax) and r.c.shoulderMax or hw + PR.P_MAX - half - EV.MARGIN
      local drop = LN.BOUND_SLOPE * max(s0 - s, s - s1, 0)
      allow = max(allow, (r.c.shoulderEdge or sh + half) - drop + M.EDGE_TOL + (r.c.edgeExtra or 0))
    end
    -- (0.4.7 S) an overtake's shoulder edge (c.edge < 0) on its passing
    -- side: the corners up to the shoulder's cap SHOULDER_MAX beyond hw (the
    -- bound keeps the line's centre -c.edge beyond with the tracking floor;
    -- a yawed body's corners reach farther: test_vown_pass_fit S, 3.21 for 3.20)
    if finite(r.c.edge) and r.c.edge < 0 and r.side == side then
      local drop = LN.BOUND_SLOPE * max(s0 - s, s - s1, 0)
      allow = max(allow, min(hw, cap) + M.SHOULDER_MAX - drop)
    end
  end
  return allow
end

-- Checks a solved path against the constraints (see the header): the car's
-- rectangle (evade.corners along the path) every VALIDATE_STEP m over each
-- constraint's influence interval keeps quadGap >= MARGIN - CLEAR_TOL from
-- its footprint and far quads ("clear"), and over its evasion corridor its
-- corners stay within hw + EDGE_TOL of the raw route ("edge"; beyond it on
-- an accepted strip or a shoulder candidate's side, see allowance). opts:
-- {from = s (the checks start there: the car's place; default the path's
-- start), step = m, edge = false (no edge check), feasible = {popts, sCar,
-- v, stopA, react} (M.feasible must hold: "speed")}. Returns true, info
-- {minGap} or false, why, info {id, s, gap | lat}; "unprojected" when a
-- footprint corner is not on the path.
function M.validate(path, list, car, opts)
  opts = type(opts) == "table" and opts or {}
  if type(path) ~= "table" or type(path.pts) ~= "table" or not (path.n and path.n >= 2) then
    return false, "path"
  end
  local half, front, rear = carDims(car)
  if not half then return false, "car" end
  local info = {minGap = huge}
  local regions = {}
  list = clearing(list)
  for _, c in ipairs(type(list) == "table" and list or {}) do
    if type(c) == "table" and c.returning then
      regions[#regions + 1] = onPathReturning(path, c)
    else
      local r, why = onPathCons(path, c, front, rear)
      if not r then return false, why, {id = type(c) == "table" and c.id or nil} end
      regions[#regions + 1] = r
    end
  end
  local step = finite(opts.step) and opts.step > 0.05 and opts.step or M.VALIDATE_STEP
  local from = finite(opts.from) and opts.from or 0
  local endS = path.length
  for _, r in ipairs(regions) do
    local a = max(from, opts.edge == false and r.sA or r.s0, 0)
    local b = min(endS, r.sZ + (opts.edge == false and 0 or r.reach))
    local hint
    local s = a
    while s <= b + 1e-9 do
      local p = P.pointAt(path, s)
      local quad = EV.corners(p.x, p.y, p.tx, p.ty, front, rear, half)
      for _, o in ipairs(regions) do
        if s >= o.sA and s <= o.sZ then
          for _, q in ipairs(o.quads) do
            local g = EV.quadGap(quad, q)
            info.minGap = min(info.minGap, g)
            if g < marginOf(o.c) - M.CLEAR_TOL then return false, "clear", {id = o.c.id, s = s, gap = g} end
          end
        end
      end
      if opts.edge ~= false then
        for _, q in ipairs(quad) do
          local cs, lat, hw, i = onPath(path, q.x, q.y, hint)
          if cs then
            hint = i
            local a = path.pts[i]
            local room = a.wr
            if lat < 0 then room = a.wl end
            local allow = allowance(regions, lat < 0 and "left" or "right", cs, hw, LN.hwMax(a), half, room)
            if abs(lat) > allow then return false, "edge", {id = r.c.id, s = s, lat = lat, allow = allow} end
          end
        end
      end
      if s >= b then break end
      s = min(s + step, b)
    end
  end
  local f = opts.feasible
  if type(f) == "table" then
    local ok, fi = M.feasible(path, f.popts, f.sCar, f.v, f.stopA, f.react)
    info.feasible = fi
    if not ok then return false, "speed", info end
  end
  return true, info
end

-- Speed --------------------------------------------------------------------

-- The hardest braking (m/s^2) a check may plan on popts' ground: stopA,
-- capped by popts.stopMax when given (a shoulder's grip, fearless_vown
-- evadePopts: the road's stopping capability does not hold off the road).
-- Never above stopA.
function M.stopOf(popts, stopA)
  local cap = type(popts) == "table" and popts.stopMax
  if finite(cap) and finite(stopA) and cap > 0 then return min(stopA, cap) end
  return stopA
end

-- The braking envelope: the speed profile with every braking at stopA.
local function envelope(path, popts, stopA)
  popts = type(popts) == "table" and popts or {}
  return SP.profile(path, {aLat = popts.aLat, aBrake = SP.const(stopA), aAccel = popts.aAccel,
    vMax = popts.vMax, g = popts.g, stopS = popts.stopS, minDecel = popts.minDecel, caps = popts.caps})
end

-- The envelope's lowest speed over [s0, s1] and where.
local function lowest(path, env, s0, s1)
  local v, at = SP.at(path, env, s0), s0
  local v1 = SP.at(path, env, s1)
  if v1 < v then v, at = v1, s1 end
  for i = 1, path.n do
    local s = path.pts[i].s
    if s > s0 and s < s1 then
      local vs = SP.at(path, env, s)
      if vs < v then v, at = vs, s end
    end
  end
  return v, at
end

-- Can the car at sCar with speed v (m/s) stay within the path's limits
-- braking at most stopA (m/s^2) after react s (default REACT)? The braking
-- envelope is speed.profile with aBrake = stopA and popts' other limits
-- (popts = the speed.profile opts of the solution's driving profile: aLat,
-- aAccel, vMax, g, stopS, minDecel; its aBrake, v0 and sStart are not
-- used; its stopMax caps stopA, M.stopOf): the car's v must not exceed it
-- anywhere over its reaction
-- distance [sCar, sCar + v * react] (the friction ellipse, the bends and
-- the crests from the profile; the forward pass alone only limits the
-- acceleration, docs/v0.3.6-line-plan.md 10.2). Returns ok, info {vEnv,
-- at (the binding s), margin = vEnv - v}.
function M.feasible(path, popts, sCar, v, stopA, react)
  if type(path) ~= "table" or not (path.n and path.n >= 2) or not (finite(sCar) and finite(v)
    and finite(stopA) and stopA > 0) then
    return false, {why = "args"}
  end
  v = max(v, 0)
  react = finite(react) and react >= 0 and react or M.REACT
  stopA = M.stopOf(popts, stopA)
  local env = envelope(path, popts, stopA)
  local vEnv, at = lowest(path, env, sCar, sCar + v * react)
  return v <= vEnv + 1e-6, {vEnv = vEnv, at = at, margin = vEnv - v}
end

-- The least constant braking (m/s^2, <= M.stopOf(popts, stopA)) with which
-- feasible holds (bisection, ~0.05 m/s^2), or nil when that does not. For
-- the braking headroom kept while the car passes (vown's aNeed).
function M.brakeNeed(path, popts, sCar, v, stopA, react)
  if not M.feasible(path, popts, sCar, v, stopA, react) then return nil end
  local lo, hi = 0, M.stopOf(popts, stopA)
  for _ = 1, 8 do
    local mid = 0.5 * (lo + hi)
    if M.feasible(path, popts, sCar, v, mid, react) then hi = mid else lo = mid end
  end
  return hi
end

-- The driving time (s) from sCar to sEnd on profile prof (speed.profile of
-- path): the integral of ds / v with v floored at V_FLOOR, sEnd clamped to
-- the path. The side choice's measure (sEnd = the influence interval's end
-- + PASS_AFTER).
function M.passTime(path, prof, sCar, sEnd)
  if type(path) ~= "table" or type(prof) ~= "table" or not (finite(sCar) and finite(sEnd)) then return huge end
  sEnd = min(sEnd, path.length)
  if sEnd <= sCar then return 0 end
  local t, sPrev = 0, sCar
  local vPrev = max(SP.at(path, prof, sCar), M.V_FLOOR)
  local function to(s)
    local vs = max(SP.at(path, prof, s), M.V_FLOOR)
    t = t + (s - sPrev) / max(0.5 * (vPrev + vs), M.V_FLOOR)
    sPrev, vPrev = s, vs
  end
  for i = 1, path.n do
    local s = path.pts[i].s
    if s > sCar and s < sEnd then to(s) end
  end
  to(sEnd)
  return t
end

-- Windows ------------------------------------------------------------------

-- The decision's local window: the part of the window's raw points srcPts
-- ({x, y, z, hw, hwGiven}, as given to path.build) from back (LOCAL_BACK)
-- behind the car's place sCar on path (built from them) to reach
-- (LOCAL_REACH) ahead, its ends interpolated. Returns the points (>= 2) or nil.
function M.localPts(srcPts, path, sCar, reach, back)
  if type(srcPts) ~= "table" or #srcPts < 2 or type(path) ~= "table" or not finite(sCar) then return nil end
  reach = finite(reach) and reach > 0 and reach or M.LOCAL_REACH
  back = finite(back) and back >= 0 and back or M.LOCAL_BACK
  local cum, src = {}, {}
  for _, p in ipairs(srcPts) do
    if type(p) ~= "table" or not (finite(p.x) and finite(p.y)) then return nil end
    local last = src[#src]
    local d = last and sqrt((p.x - last.x) ^ 2 + (p.y - last.y) ^ 2) or 0
    if not last or d > 1e-6 then
      src[#src + 1] = p
      cum[#src] = last and cum[#src - 1] + d or 0
    end
  end
  if #src < 2 then return nil end
  local q = P.pointAt(path, sCar)
  -- the car's place on the raw polyline
  local bestD, sRaw = huge, 0
  for i = 1, #src - 1 do
    local a, b = src[i], src[i + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    local l2 = ex * ex + ey * ey
    local t = l2 > EPS and min(1, max(0, ((q.x - a.x) * ex + (q.y - a.y) * ey) / l2)) or 0
    local dx, dy = q.x - (a.x + ex * t), q.y - (a.y + ey * t)
    local d = dx * dx + dy * dy
    if d < bestD then bestD, sRaw = d, cum[i] + (cum[i + 1] - cum[i]) * t end
  end
  local s0, s1 = max(0, sRaw - back), min(cum[#src], sRaw + reach)
  local function at(s)
    local i = 1
    while i < #src - 1 and cum[i + 1] < s do i = i + 1 end
    local a, b = src[i], src[i + 1]
    local len = cum[i + 1] - cum[i]
    local t = len > EPS and min(1, max(0, (s - cum[i]) / len)) or 0
    local lp = t >= 1 and b or a
    local out = {x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t,
      z = num(a.z, 0) + (num(b.z, 0) - num(a.z, 0)) * t, hwGiven = a.hwGiven ~= false and b.hwGiven ~= false}
    -- Keep the wider cap at a clipped end without changing legacy lane entry there.
    if LN.hwMax(lp) > LN.HW_MAX then out.lf, out.lb = lp.lf, lp.lb end
    if finite(a.hw) and finite(b.hw) then out.hw = a.hw + (b.hw - a.hw) * t else out.hw = a.hw or b.hw end
    if out.hw == nil then out.hwGiven = nil end
    if a.wl and b.wl then out.wl = min(a.wl, b.wl) end
    if a.wr and b.wr then out.wr = min(a.wr, b.wr) end
    return out
  end
  local out = {at(s0)}
  for i = 1, #src do
    if cum[i] > s0 + 1e-6 and cum[i] < s1 - 1e-6 then out[#out + 1] = src[i] end
  end
  out[#out + 1] = at(s1)
  if #out < 2 or s1 - s0 < 1e-3 then return nil end
  return out
end

-- True when the car (pose {x, y (rear axle), fx, fy (unit forward), rear =
-- m from the rear axle to the rear bumper}) has passed c: its rear bumper
-- is FACE_GAP beyond the footprint's farthest corner along the obstacle's
-- direction (front -> back; the car's heading when the faces coincide).
function M.passed(c, pose)
  if type(c) ~= "table" or type(pose) ~= "table" or not (finite(pose.x) and finite(pose.y)) then return false end
  local ux, uy
  if type(c.front) == "table" and type(c.back) == "table" and finite(c.front.x) and finite(c.back.x) then
    ux, uy = c.back.x - c.front.x, c.back.y - c.front.y
  end
  local l = ux and sqrt(ux * ux + uy * uy) or 0
  if l < 1e-3 then ux, uy, l = num(pose.fx, 0), num(pose.fy, 0), 1 end
  if sqrt(ux * ux + uy * uy) < 1e-6 then return false end
  ux, uy = ux / l, uy / l
  local ox, oy = num(c.front and c.front.x, pose.x), num(c.front and c.front.y, pose.y)
  local far = 0
  for _, quad in ipairs(type(c.footprint) == "table" and c.footprint or {}) do
    for _, q in ipairs(quad) do far = max(far, (q.x - ox) * ux + (q.y - oy) * uy) end
  end
  return (pose.x - ox) * ux + (pose.y - oy) * uy - num(pose.rear, 0) >= far + EV.FACE_GAP
end

-- The end of c's evasion corridor on path (its influence interval's end
-- + reach, world {x, y}): where a returning constraint's corridor ends
-- (0.3.6 8.4: once its cut is passed the constraint keeps the corridor
-- without the cut until the driving path is back within the line mode's
-- own bounds; fearless/evader prune). nil when c does not project on path.
function M.returnEnd(c, path, car)
  local _, front, rear = carDims(car)
  if not front or type(path) ~= "table" or type(path.pts) ~= "table" or not (path.n and path.n >= 2) then return nil end
  local r = onPathCons(path, c, front, rear)
  if not r then return nil end
  local p = P.pointAt(path, min(r.sZ + r.reach, path.length))
  return {x = p.x, y = p.y}
end

-- The arc length on the polyline pts (world {x, y}, its own chord length
-- from pts[1]) where the first influence interval of list begins: the
-- nearest footprint front face less car.front and FACE_GAP (rear-axle s);
-- nil when none projects. The decision's continuity anchor ends before it
-- (fearless_vown solveCons).
function M.cutStart(pts, list, car)
  local _, front = carDims(car)
  if type(pts) ~= "table" or #pts < 2 or not front then return nil end
  local best = nil
  list = clearing(list)
  for _, c in ipairs(type(list) == "table" and list or {}) do
    local f = type(c) == "table" and not c.returning and c.front
    if type(f) == "table" and finite(f.x) and finite(f.y) then
      local bd, bs, acc = huge, nil, 0
      for i = 1, #pts - 1 do
        local a, b = pts[i], pts[i + 1]
        local ex, ey = b.x - a.x, b.y - a.y
        local l2 = ex * ex + ey * ey
        local l = sqrt(l2)
        local t = l2 > 1e-12 and min(1, max(0, ((f.x - a.x) * ex + (f.y - a.y) * ey) / l2)) or 0
        local dx, dy = f.x - a.x - t * ex, f.y - a.y - t * ey
        local dd = dx * dx + dy * dy
        if dd < bd then bd, bs = dd, acc + t * l end
        acc = acc + l
      end
      if bs and bd <= M.LAT_MAX * M.LAT_MAX then
        local s = bs - front - EV.FACE_GAP
        best = best and min(best, s) or s
      end
    end
  end
  return best
end

-- A constraint from the decision window win (see the header). o: {id, side
-- ("left" | "right" | "L" | "R"; "C" or nil = away from the obstacle), sFront,
-- sBack (the faces on win), runs ({lo, hi} lateral on win, the footprint's
-- occupied runs), far (runs beyond the gap on the other side, optional), v
-- (the decision speed), shoulder, shoulderMax, margin, vCap, edge (m, optional:
-- the passing side's road edge margin of the evasion corridor in place of
-- line.EDGE_MARGIN; an overtake's, fearless/pass probe obs.edge), way (q113, a
-- pass in the own direction's lanes: the corridor may use a one-way
-- carriageway's paved room, the samples' wl, wr)}. Returns it or nil, why.
function M.make(win, o)
  if type(win) ~= "table" or type(o) ~= "table" or not (finite(o.sFront) and finite(o.sBack)) then
    return nil, "args"
  end
  local fp = EV.footprint(win, o.sFront, o.sBack, o.runs)
  if #fp == 0 then return nil, "runs" end
  local l, r = huge, -huge
  for _, run in ipairs(o.runs) do l, r = min(l, run.lo), max(r, run.hi) end
  local side = sideOf(o.side) or ((l + r) / 2 > 0 and "left" or "right")
  local function face(s)
    local p = P.pointAt(win, s)
    local m = (l + r) / 2
    return {x = p.x + m * p.ty, y = p.y - m * p.tx}
  end
  local far = nil
  if type(o.far) == "table" and #o.far > 0 then far = EV.footprint(win, o.sFront, o.sBack, o.far) end
  return {id = o.id, side = side, footprint = fp, far = far, front = face(o.sFront), back = face(o.sBack),
    lat = {l = l, r = r}, shoulder = o.shoulder == true,
    shoulderMax = finite(o.shoulderMax) and o.shoulderMax or nil, reach = M.rampReach(o.v), v = o.v,
    margin = finite(o.margin) and o.margin >= 0 and o.margin or nil, way = o.way == true or nil,
    -- (0.4.7 S: an overtake's shoulder edge down to -SHOULDER_MAX, fearless/pass shoulderEdge)
    edge = finite(o.edge) and o.edge >= -M.SHOULDER_MAX and o.edge or nil,
    vCap = finite(o.vCap) and o.vCap > 0 and o.vCap or nil}
end

-- The speed caps of the constraints in list on path (speed.profile opts.caps
-- {{s0, s1, v}, ...}): a squeeze's vCap over its influence interval (the
-- rear axle's [front face - car.front - FACE_GAP, back face + car.rear +
-- FACE_GAP], as validate's); a returning one has none. nil when none.
function M.caps(path, list, car)
  if type(path) ~= "table" or type(path.pts) ~= "table" or type(list) ~= "table" then return nil end
  local _, front, rear = carDims(car)
  if not front then return nil end
  local out = nil
  for _, c in ipairs(list) do
    if type(c) == "table" and not c.returning and finite(c.vCap) then
      local r = onPathCons(path, c, front, rear)
      if r then
        out = out or {}
        -- (q134c) an over constraint (driven over, no corridor) caps the speed over the rear axle's
        -- influence interval [sA, sZ] like a squeeze: the obstacle's own range, not its corridor
        out[#out + 1] = {c.crawl and r.s0 or r.sA, r.sZ, c.vCap}
      end
    end
  end
  return out
end

return M
