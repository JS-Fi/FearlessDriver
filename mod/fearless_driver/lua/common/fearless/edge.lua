-- fearless/edge: the road edge check of the full-road line (docs/v0.3.6-
-- line-plan.md 3.3, 10.6; 0.3.6 subtask 8.3). Pure maths, no game globals;
-- loaded with require("fearless/edge").
--
-- A node's radius does not prove a road edge (a wrong radius on Earth and
-- other maps: v0.3 12). The full-road line therefore widens only where this
-- probe has seen a drivable road edge; untested ground, a ditch, a kerb, a
-- step and missing ground keep that side at line.CENTRE.
--
-- The probe (newProbe / stepProbe / probeResult, the shape of fearless/
-- probe's ground probe): samples every STEP m of the window's raw route
-- ahead of the car, up to max(REACH, REACH_T * v). At each sample RAYS
-- downward rays (the caller's cast, the budget per frame its own): the
-- route's centre and, on each side, a midpoint and the edge point. The edge
-- point is the car's outer side at the full bound without the tracking
-- allowance: min(hwE, line.hwMax(p)) - line.EDGE_MARGIN to that side, hwE =
-- line.narrowed's half-width (the one the bounds use). One fixed place per
-- sample, not the line's: the line does not feed back into the probe. A
-- sample without a given width (hwGiven false) is not probed: its bound is
-- CENTRE anyway.
--
-- A side is bad when
--   no_ground - the midpoint or the edge point (or the centre: both sides)
--               has no ground within CAST_UP above to CAST_LEN below,
--   ditch/kerb - the edge point lies more than EDGE_DZ below/above the
--               straight line through the centre and the midpoint (a banked
--               bend or a crowned road is linear across and passes), or
--               the midpoint more than MID_DZ off the chord from the centre
--               to the edge point,
--   step      - the edge point's height relative to the centre changed by
--               more than STEP_DZ from the previous sample (the hill's own
--               slope is in the centre and cancels), unless the midpoint's
--               change shares it linearly (a cross-fall change: STEP_LIN_TOL).
--
-- The map (newMap) keeps the results for the run in world coordinates:
-- point records at the edge points with the side's outward normal, so the
-- same physical edge matches whichever way the road is driven and a new
-- window keeps what the old one probed. bad wins over ok: a record once bad
-- stays bad, and a bad record within SWEEP of a query vetoes it.
--
-- sideLimits(map, pts, hwE) cuts the bounds (line.bounds opts.sideLimit):
-- per sample the largest allowed magnitude on each side, math.huge where
-- the edge was accepted (an ok record within OK_REACH not more than LAT_TOL
-- inside the queried edge point, and no bad one within SWEEP), CENTRE
-- elsewhere; line's limitSlope then tapers into and out of it.
-- sideLimits(map, pts, hwE, floor) (floor = {rhd, halfWidth}: an oncoming
-- car met in lane mode, 0.4.3 L1 item 4) keeps the own side (rhd: left,
-- else right) at least at the own lane's centre (next to the lanes'
-- divider, fearless/lanes on hwE; hwE / 2 without lane counts) where the
-- width is given: an untested edge there gets the lane's centre; a bad one
-- gets min(that centre, its innermost bad record's lateral (queryBad) -
-- halfWidth - EDGE_BAD_PAD), never below CENTRE (the record sits at the
-- probe's edge point, but the hazard may start anywhere inside it).
-- sideLimits(map, pts, hwE, nil, car) (the full road, 0.4.3 C2; car = the
-- halfWidth or {halfWidth, track}): a step side, or a kerb's or a ditch's
-- with a located face, gets that rule without the lane's centre, not
-- CENTRE: max(CENTRE, a step record's lateral - halfWidth - EDGE_BAD_PAD, a
-- located face's - halfWidth - tracking - FACE_MARGIN, the innermost); an
-- untested side, a no_ground one or a face-less kerb or ditch stays
-- CENTRE. A kerb's or a ditch's record seen at the edge point keeps
-- its face located by bisection (faceIn, FACE_RAYS within the frame's
-- budget; the start probe's on top of it, START_FACE_BUDGET) and its
-- height (dz); queryBad and kerbLaterals use the face, both measured from
-- the raw route's own frame under the samples (rawFrame). A step is no
-- step where the midpoint shares the edge's change linearly (a cross-fall
-- change, STEP_LIN_TOL).
local LN = require("fearless/line")
local LANES = require("fearless/lanes")
local PATH = require("fearless/path")

local M = {}

local abs, min, max, sqrt, floor, huge = math.abs, math.min, math.max, math.sqrt, math.floor, math.huge

-- m between the probe's samples along the raw route
M.STEP = 5
-- m ahead of the car the probe covers at least, and s of speed beyond it
-- (max(REACH, REACH_T * v)): 200 m up to 40 m/s
M.REACH = 200
M.REACH_T = 5
-- (q124c) a pass on the near side over the shoulder at the owner's 60-70 m/s lasts 400 m and wants the survey that
-- far ahead. Only on request (stepProbe's far, fearless_vobstacle edgeFar: the near plan found the ground unknown
-- beyond the survey): the far reach is REACH_FAR_T s of speed up to REACH_MAX m. The records farther ahead than the
-- ordinary reach change what the line and the meeting caps know of the road, so every other driver keeps the
-- ordinary reach. The rays per frame are the budget's whatever the reach: only the first fill is longer (12
-- frames at 40 rays for 450 m). FAR_HOLD s: the request's life.
M.REACH_FAR_T = 10 -- (a 40 m/s car behind a 15 m/s one needs the ground ~400 m ahead; at 20 m/s this is the ordinary reach)
M.REACH_MAX = 450
M.FAR_HOLD = 2
-- rays per frame the probe may use (fearless_vobstacle gives it
-- min(BUDGET, its probe budget left) after the obstacle probes)
M.BUDGET = 40
-- rays per sample: centre + midpoint and edge point on each side
M.RAYS = 5
-- m the one start frame's probe (probeStart) covers ahead of the car, and
-- its rays: the first window is built with its edges already probed. A
-- bend's line depends on the bounds after it (the taper back to CENTRE at
-- the coverage's end bends its exit: test_vown_countersteer's curve, 156 m
-- from the start, binds the car's slip at 200 m of coverage), and the
-- window's first coverage rebuild comes at START_REACH - REBUILD_AHEAD
-- driven: 400 m keeps it out of the pull-away. (START_REACH / STEP + 1) *
-- RAYS = 405 rays, once (castRayStatic is cheap: the scan's own frames
-- cast ~100 rays); at most REACH_T * v ahead of a moving start too.
M.START_REACH = 400
M.START_BUDGET = (M.START_REACH / M.STEP + 1) * M.RAYS
-- downward rays from z + CAST_UP, CAST_LEN long (as fearless/probe's)
M.CAST_UP, M.CAST_LEN = 2, 4
-- m: the edge point's largest offset from the straight line through the
-- centre and the midpoint. A kerb (0.15 m) and a ditch (-0.4 m) exceed it;
-- a 6 % banked bend and a crowned road (2 % to the edge, linear or
-- parabolic: <= 0.03 m off at a 5.6 m edge) do not.
M.EDGE_DZ = 0.12
-- m: the midpoint's largest offset from the chord centre - edge point. On
-- three points it equals half the edge point's offset above, so it only
-- adds anything if EDGE_DZ is ever raised above 2 * MID_DZ; kept as the
-- plan's separate check.
M.MID_DZ = 0.08
-- m: the largest change of the edge point's height relative to the centre
-- between consecutive samples (STEP m apart). A banking transition (6 %
-- over ~5.6 m = 0.34 m, built up over >= 25 m) changes it <= 0.07 m.
M.STEP_DZ = 0.08
-- m: a change of the edge point's relative height that the midpoint shares
-- linearly (the edge's change within this of e / (e / 2) = 2 x the
-- midpoint's) is a cross-fall change, not a step (0.4.3 C2, the roundabout's
-- 12 step records at +-3.4 m): a crown of 2 % (parabolic) turning into a
-- 6 % banking at once leaves 0.005 e (0.03 m at the widest edge point 5.6
-- m), a kerb or a drop at the edge its whole height (>= STEP_DZ)
M.STEP_LIN_TOL = 0.04
-- rays per side that locate a kerb's or a ditch's face between the midpoint
-- and the edge point (bisection, 0.4.3 C2: the face to e / 16), within the
-- frame's budget left over the sample's RAYS; and the height off the
-- reference line (centre - midpoint) that counts as the hazard there
M.FACE_RAYS = 3
M.FACE_DZ = M.EDGE_DZ / 2
-- rays the start probe may spend on the faces on top of START_BUDGET
-- (0.4.3 C2): FACE_RAYS on both sides of every sample START_BUDGET covers
-- (486), so a street kerbed on both sides keeps the whole START_REACH (out
-- of START_BUDGET alone the faces' bisection left 180 m) and every record
-- its face (a face-less one is taken EDGE_BAD_PAD inside); at most 891
-- rays in the start frame, once
M.START_FACE_BUDGET = 2 * M.FACE_RAYS * (M.START_REACH / M.STEP + 1)
-- m kept between the body's outer edge and a located face beyond the
-- tracking allowance (badCap): on test_line_edge's R 60 bend the car's
-- swept inside corners left a line capped at face - halfWidth - TRACK_FLOOR
-- by 0.27 m, 0.07 m over the face
M.FACE_MARGIN = 0.1
-- m: the smallest edge offset worth probing (a narrower road is CENTRE)
M.EDGE_MIN = 0.5
-- m kept between the body's outer edge and a known bad record under
-- sideLimits' floor (0.4.3 review: the hazard can start inside the record's
-- edge point; a ditch from 2.2 m with the record at 2.4 m)
M.EDGE_BAD_PAD = 0.3
-- The map: m per hash cell (a query looks at the 3 x 3 cells around it,
-- so CELL >= SWEEP)
M.CELL = 10
-- m: an ok record accepts a queried edge point this close (half the STEP
-- spacing + the stage-1 line's frame vs the raw route's)
M.OK_REACH = 3.5
-- m: an ok record does not accept an edge point further out than itself
-- by more than this (a wider hwE in a later window is not proven)
M.LAT_TOL = 0.5
-- m: a bad record narrows its side within this radius (the +-10 m sweep)
M.SWEEP = 10
-- m: a new result this close to a record of the same edge updates it
-- (bad wins) instead of adding one (an overlapping window's re-probe)
M.MERGE = 1.5
-- the smallest dot product of two outward normals of the same edge
M.SAME_EDGE = 0.5
-- the most undrained events the map keeps (the log's edge events)
M.EVENTS_MAX = 64

local function finite(x)
  return type(x) == "number" and x == x and x > -huge and x < huge
end

local function num(x, default)
  if finite(x) then return x end
  return default
end

local DOWN = {x = 0, y = 0, z = -1}

-- Ground height under (x, y) near z, or nil without a hit.
local function ground(cast, x, y, z)
  local d = cast({x = x, y = y, z = z + M.CAST_UP}, DOWN, M.CAST_LEN)
  if finite(d) and d >= 0 and d < M.CAST_LEN then return z + M.CAST_UP - d end
  return nil
end

-- Map -----------------------------------------------------------------------

-- The surveyed edge beyond hw (0.4.3 5j-A, docs/briefs/v0.4.3-narrow-room.md;
-- a map from newMap({outer = true}), fearless_vown's): on a sample whose
-- side is ok and whose narrowed half-width hwE is under the cap, two
-- more downward rays per side at q = (e + o) / 2 and o = hwE + OUTER_REACH
-- (e: the edge point), read against the chord from the centre through the
-- edge point (extended): flat (both within EDGE_DZ: "flat" to o; o off or
-- below it: "flat" to q), a kerb (a point EDGE_DZ to OUTER_KERB_DZ above
-- it: its face bisected with OUTER_FACE_RAYS between the last clear point
-- and it, "kerb" at the last clear lateral; a bisection ray in a ditch
-- makes the side bad) or bad (q missing or below, or a point more than
-- OUTER_KERB_DZ above it: a wall or a step is no kerb that borders the
-- carriageway). First of all one level ray from the edge point outward to
-- o at OUTER_WALL_H over the edge point's ground: a hit (a thin wall, a
-- fence, a rail the downward rays step over) is a bad record at the hit.
-- The outer records live in map.outer (their own cells: an outer bad never
-- vetoes the edge point's verdict); the records keep the sample's z
-- (another level's never apply, LEVEL_DZ). The survey takes what the
-- frame's budget leaves after the edge points (stepProbe's outer queue):
-- the probe's samples per frame are today's, the survey may lag behind (no
-- record: no widening, no clearance).
M.OUTER_REACH = 1.0
M.OUTER_KERB_DZ = 0.3
M.OUTER_FACE_RAYS = 5
-- m over the edge point's ground of the survey's level ray: above a kerb
-- (OUTER_KERB_DZ 0.3) and a cross-fall's rise over OUTER_REACH + EDGE_MARGIN
-- (4 % over 1.4 m: 0.06), within a guard rail's beam (0.45-0.75 m) and a
-- wall's or a fence's face
M.OUTER_WALL_H = 0.5
-- m: records of another level (a bridge over the road, a road under it)
-- than a sample's z this far off never apply to it (the outer survey's;
-- the edge points' in known, M.record's merge, baseBad's veto). Compared
-- with the route's z, not the surface's: drivable stacked roads lie >= ~4 m
-- apart, so two surfaces 2-2.5 m apart passing it are accepted (re-review 2)
M.LEVEL_DZ = 2
-- m: an ok record of an edge point this far laterally off a new edge point
-- of another window (its hw changed: hw 7 -> 5.5 moves it 0.5 m in) does
-- not make that point known (re-review 10: a ditch between the two points):
-- the point is probed again and its verdict narrows as any (bad wins); an
-- ok result merges into the old record and keeps its place (fix round 2:
-- as its own record it proved a moved route's edge points beyond the old
-- ones, test_vown_linejump's sideways fallback windows widened and braked)
M.MOVE_TOL = 0.3
-- m: a surveyed kerb face widens the room at most this far along the road
-- from its record (half the probe's STEP: consecutive records cover the
-- road between them), and only where it is the nearest outer record
-- (outerLaterals)
M.OUTER_WIDEN_REACH = M.STEP / 2
-- The flat extent beyond the outer survey (L3a, docs/learning-plan.md 3 L3,
-- 11 row 1): where both downward rays read flat to o, more downward rays
-- every OUTER_EXT_STEP from o out to hwE + line.EXT_MAX (against the same
-- chord, EDGE_DZ either way) follow the flat run; its last point before the
-- first non-flat one (or no ground) is the side's flat extent, kept on the
-- "flat" record (rec.ext: m beyond the record along its normal; a flat
-- record to q keeps its own place). Then OUTER_LEVEL_H rays from the edge
-- point along the chord out to the extent: a hit (a pole, a sign, a wall
-- beyond the old reach) caps the extent POLE_PAD inside it. The old
-- reach's verdicts are today's bit for bit (no ray of the extension makes a
-- record bad or kerb). Downward rays see no material: the extension runs
-- only on a sample's side whose material extent (fearless/matext, GE's
-- terrain groundmodel lookup: p.mxL, p.mxR from the window's points)
-- reaches beyond o, and only out to it (L3a-2): the extent is ground of
-- the road's own groundmodel. Without it the side's flat record carries no
-- extent and never widens (and the probe casts what it cast before L3a).
-- m between the extension's downward rays: ~a wheel's footprint, a ditch
-- narrower than it between two rays is not seen (as the face bisection's)
M.OUTER_EXT_STEP = 0.5
-- m over the edge point's ground (along the chord) of the extension's level
-- rays: a low post, a kerb stone's block, a guard rail's beam, a sign's
-- board (OUTER_WALL_H 0.5 stays the old reach's own)
M.OUTER_LEVEL_H = {0.3, 0.6, 1.0, 1.4}
-- m kept off a level ray's hit: the hit is the object's near face at one
-- height, its foot and the body's sweep along the road reach nearer
M.POLE_PAD = 0.5
-- the extension's most rays (downward and level)
M.OUTER_EXT_RAYS = math.ceil((LN.EXT_MAX - M.OUTER_REACH) / M.OUTER_EXT_STEP - 1e-9) + #M.OUTER_LEVEL_H
-- A side's flat extent widens a sample's room (outerLaterals xL, xR) only
-- where the flat records of that side within +-STEP along the road (within
-- FLAT_GAP_TOL more) are >= FLAT_MIN of them, reach both ends and leave no
-- gap over STEP + FLAT_GAP_TOL, no other outer record lies among them and
-- no bad base record (a kerb, a ditch, a mixed contact, a hit) lies within
-- SWEEP: one flat sample alone never widens, and the window's min extent
-- covers the body's length
M.FLAT_MIN = 3
M.FLAT_GAP_TOL = 1.0
-- the kill switch: false = no flat extent (no extension rays, no xL, xR)
-- even with material extents: the 0.4.3 5j-A survey bit for bit
M.FLAT_WIDEN = true

-- The run's edge map: {cells, n = records, bad = bad sides found, events,
-- badCells (the bad records alone in their cells: kerbLaterals and baseBad
-- walk only these, on a clean road nearly every record is ok), ver (bumped
-- on every change of a record, a merge into one too: a cache keyed on n
-- alone kept a merged mark's old verdict, stop-047 P-m1)};
-- opts.outer = true: with the surveyed edge beyond hw (map.outer, its own ver).
function M.newMap(opts)
  local map = {cells = {}, n = 0, bad = 0, events = {}, badCells = {}, ver = 0}
  if type(opts) == "table" and opts.outer == true then map.outer = {cells = {}, n = 0, ver = 0} end
  return map
end

local OFF = 2 ^ 20
local function cellKey(cx, cy) return (cx + OFF) * 2 ^ 21 + (cy + OFF) end

-- Calls fn(rec) for the records of the 3 x 3 cells (of the hash cells)
-- around (x, y) until it returns true; returns that record or nil.
local function aroundIn(cells, x, y, fn)
  local cx, cy = floor(x / M.CELL), floor(y / M.CELL)
  for ix = cx - 1, cx + 1 do
    for iy = cy - 1, cy + 1 do
      local list = cells[cellKey(ix, iy)]
      if list then
        for k = 1, #list do
          if fn(list[k]) then return list[k] end
        end
      end
    end
  end
  return nil
end

-- (the map's records)
local function around(map, x, y, fn) return aroundIn(map.cells, x, y, fn) end

-- Adds a record that became bad to map.badCells (its place never moves).
local function addBad(map, rec)
  local bc = map.badCells
  if not bc then return end
  local key = cellKey(floor(rec.x / M.CELL), floor(rec.y / M.CELL))
  local list = bc[key]
  if not list then
    list = {}
    bc[key] = list
  end
  list[#list + 1] = rec
end

-- (read only: fearless_vdraw draws the records near the route window)
M.around = around

local function sameEdge(r, nx, ny) return r.nx * nx + r.ny * ny > M.SAME_EDGE end

-- Whether a record of height rz (nil: unknown) is of the level z (nil:
-- any): within LEVEL_DZ.
local function sameLevel(rz, z)
  return not (finite(rz) and finite(z)) or abs(rz - z) <= M.LEVEL_DZ
end

-- The record of the same edge (and level z, optional) within MERGE of
-- (x, y), or nil. aligned: an ok record more than MOVE_TOL laterally off
-- (x, y) is none (a bad one is: it vetoes its side within SWEEP anyway).
local function nearRecord(map, x, y, nx, ny, z, aligned)
  local r2 = M.MERGE * M.MERGE
  return around(map, x, y, function(r)
    return sameEdge(r, nx, ny) and sameLevel(r.z, z) and (r.x - x) ^ 2 + (r.y - y) ^ 2 <= r2
      and not (aligned and r.ok and abs((r.x - x) * nx + (r.y - y) * ny) > M.MOVE_TOL)
  end)
end

-- A result at edge point (x, y) with outward normal (nx, ny): ok, or bad
-- with reason; s and side for the event; info (optional, a bad side's):
-- {faceIn (m: the located face of a kerb or a ditch this far inside the
-- edge point; nil = not located), dz (m: the hazard's measured height off
-- the reference line, + kerb, - ditch; kept for a later package, no
-- behaviour from it), spans (true: the bisection found no lateral clear,
-- the hazard spans the outer half: no face, badCap keeps CENTRE)}. A result
-- merged into a near record keeps that record's place and normal: a
-- located face is moved into its frame (faceIn). z (optional, 5j-A): the
-- sample's height, kept on a new record; a record of another level
-- (LEVEL_DZ) is none to merge into. Returns true when it made a side newly
-- bad (an event).
function M.record(map, x, y, nx, ny, ok, reason, s, side, info, z)
  if type(map) ~= "table" or not (finite(x) and finite(y) and finite(nx) and finite(ny)) then return false end
  z = num(z, nil)
  local rec = nearRecord(map, x, y, nx, ny, z)
  local fi = not ok and type(info) == "table" and info or nil
  if rec then
    -- the located face (faceIn inside (x, y) along (nx, ny)) as a distance
    -- inside rec along rec's normal: another window's edge point lies up to
    -- MERGE off rec (0.4.3 C2 review: copied as is, a face measured from an
    -- edge point 0.99 m further in read 0.99 m outward)
    local f = fi and finite(fi.faceIn)
      and (rec.x - (x - fi.faceIn * nx)) * rec.nx + (rec.y - (y - fi.faceIn * ny)) * rec.ny or nil
    if ok or not rec.ok then
      -- bad wins; an old bad stays and keeps the innermost face of the two
      -- (a face beyond its own place is none it can vouch for)
      if f and not rec.ok and f >= 0 and not (finite(rec.faceIn) and rec.faceIn >= f) then
        rec.faceIn, rec.dz, rec.spans = f, fi.dz, nil
        map.ver = (map.ver or 0) + 1
      end
      return false
    end
    map.ver = (map.ver or 0) + 1
    rec.ok, rec.reason = false, reason
    addBad(map, rec)
    -- (an ok record's place was clear: a face beyond it lies at it at most)
    if fi then rec.faceIn, rec.dz, rec.spans = f and max(0, f) or nil, fi.dz, fi.spans end
  else
    rec = {x = x, y = y, nx = nx, ny = ny, ok = ok == true, reason = not ok and reason or nil,
      faceIn = fi and fi.faceIn or nil, dz = fi and fi.dz or nil, spans = fi and fi.spans or nil, z = z}
    local key = cellKey(floor(x / M.CELL), floor(y / M.CELL))
    local list = map.cells[key]
    if not list then
      list = {}
      map.cells[key] = list
    end
    list[#list + 1] = rec
    map.n, map.ver = map.n + 1, (map.ver or 0) + 1
    if ok then return false end
    addBad(map, rec)
  end
  map.bad = map.bad + 1
  if #map.events < M.EVENTS_MAX then
    map.events[#map.events + 1] = {x = x, y = y, s = s, side = side, reason = reason,
      dz = fi and fi.dz or nil, face = fi and fi.faceIn or nil}
  end
  return true
end

-- The map's verdict at edge point (x, y), outward normal (nx, ny): "bad"
-- (a bad record of that edge within SWEEP), "ok" (an accepting ok record,
-- see the header) or nil (untested).
function M.query(map, x, y, nx, ny)
  if type(map) ~= "table" or map.n == 0 then return nil end
  local ok = false
  local sweep2, ok2 = M.SWEEP * M.SWEEP, M.OK_REACH * M.OK_REACH
  local bad = around(map, x, y, function(r)
    if not sameEdge(r, nx, ny) then return false end
    local dx, dy = x - r.x, y - r.y
    local d2 = dx * dx + dy * dy
    if not r.ok then return d2 <= sweep2 end
    if d2 <= ok2 and dx * nx + dy * ny <= M.LAT_TOL then ok = true end
    return false
  end)
  if bad then return "bad" end
  return ok and "ok" or nil
end

-- The innermost bad record of the edge (outward normal (nx, ny)) within
-- SWEEP of (x, y): its lateral along that normal from (ox, oy) (the raw
-- route's point; a located face's, faceIn inside the record), or nil
-- without one.
function M.queryBad(map, x, y, nx, ny, ox, oy)
  if type(map) ~= "table" or map.n == 0 then return nil end
  local sweep2, lat = M.SWEEP * M.SWEEP, nil
  around(map, x, y, function(r)
    if r.ok or not sameEdge(r, nx, ny) then return false end
    if (x - r.x) ^ 2 + (y - r.y) ^ 2 <= sweep2 then
      local l = (r.x - ox) * nx + (r.y - oy) * ny - (finite(r.faceIn) and r.faceIn or 0)
      lat = lat and min(lat, l) or l
    end
    return false
  end)
  return lat
end

-- The new bad sides since the last drain ({x, y, s, side, reason}), cleared.
function M.drainEvents(map)
  if type(map) ~= "table" then return {} end
  local ev = map.events
  map.events = {}
  return ev
end

-- Samples --------------------------------------------------------------------

-- The edge point's offset (m) for a narrowed half-width, or nil (not worth
-- probing: no given width, or too narrow).
local function edgeOffset(hwE, given, cap)
  if not (given and finite(hwE)) then return nil end
  local e = min(hwE, cap) - LN.EDGE_MARGIN
  if e < M.EDGE_MIN then return nil end
  return e
end

-- Unit tangents (tx, ty) of samples from their neighbours (kept where the
-- samples carry finite ones).
local function tangents(pts)
  local n = #pts
  for i = 1, n do
    local p = pts[i]
    if not (finite(p.tx) and finite(p.ty)) then
      local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
      local tx, ty = b.x - a.x, b.y - a.y
      local l = sqrt(tx * tx + ty * ty)
      if l > 1e-9 then p.tx, p.ty = tx / l, ty / l else p.tx, p.ty = 1, 0 end
    end
  end
end

-- The window's raw route points ({x, y, z, hw, hwGiven}: hwGiven false = a
-- filled-in width, as path.build reads it) resampled every STEP m:
-- {s, x, y, z, hw, given, tx, ty, e (the edge offset or nil)}, or nil (< 2
-- distinct points).
-- A sample's material extent between two points' (L3a-2): an end's own,
-- else the nearer of both (none if either has none).
local function mxBetween(a, b, t)
  if t <= 0 then return a end
  if t >= 1 then return b end
  return a and b and min(a, b) or nil
end

local function resample(pts)
  local src, cum = {}, {}
  for i = 1, #pts do
    local p = pts[i]
    if type(p) == "table" and finite(p.x) and finite(p.y) then
      local hw = finite(p.hw) and p.hw > 0 and p.hw or nil
      local q = {x = p.x, y = p.y, z = num(p.z, 0), hw = hw, given = hw ~= nil and p.hwGiven ~= false,
        hwGiven = p.hwGiven, lf = p.lf, lb = p.lb, junction = p.junction == true or nil, jlegs = p.jlegs,
        mxL = finite(p.mxL) and p.mxL or nil, mxR = finite(p.mxR) and p.mxR or nil,
        sxL = finite(p.sxL) and p.sxL or nil, sxR = finite(p.sxR) and p.sxR or nil}
      local last = src[#src]
      local d = last and sqrt((q.x - last.x) ^ 2 + (q.y - last.y) ^ 2) or 0
      if not last or d > 1e-6 then
        src[#src + 1] = q
        cum[#src] = last and cum[#src - 1] + d or 0
      end
    end
  end
  if #src < 2 then return nil end
  local total, out, seg = cum[#src], {}, 1
  for k = 0, floor(total / M.STEP + 1e-9) do
    local s = k * M.STEP
    while seg < #src - 1 and cum[seg + 1] < s do seg = seg + 1 end
    local a, b = src[seg], src[seg + 1]
    local len = cum[seg + 1] - cum[seg]
    local t = len > 1e-9 and min(1, max(0, (s - cum[seg]) / len)) or 0
    local hw
    if a.hw and b.hw then hw = a.hw + (b.hw - a.hw) * t else hw = a.hw or b.hw end
    -- the width between two given ones is given (path.lua's rule)
    local given = (t <= 0 and a.given) or (t >= 1 and b.given) or (a.given and b.given)
    local lp = t >= 1 and b or a
    out[#out + 1] = {s = s, x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t,
      hw = hw or 0, given = given and hw ~= nil, lf = lp.lf, lb = lp.lb}
    if given and hw then
      local q = out[#out]
      q.mxL, q.mxR = mxBetween(a.mxL, b.mxL, t), mxBetween(a.mxR, b.mxR, t)
      q.sxL, q.sxR = mxBetween(a.sxL, b.sxL, t), mxBetween(a.sxR, b.sxR, t)
    end
  end
  if #out < 2 then return nil end
  tangents(out)
  -- the legs of the route's corners and junctions, as path.build marks its
  -- samples (s = the 2D arc length along the same nodes): the same hwE
  local mk = PATH.widthMarks(src)
  if mk then PATH.markSamples(mk, out, function(q) return q.s end) end
  local hwE = LN.narrowed(out, LN.NARROW_REACH)
  for i = 1, #out do
    local q = out[i]
    local cap = LN.hwMax(q)
    q.e = edgeOffset(hwE[i], q.given, cap)
    -- A computed lane cap can round just above the same mapped width.
    local surveyCap = cap > LN.HW_MAX and cap - 1e-9 or cap
    q.oe = q.e and hwE[i] < surveyCap and hwE[i] + M.OUTER_REACH or nil
  end
  return out
end

-- Probe ----------------------------------------------------------------------

-- A new edge probe of a window: pts = its raw route points (see resample),
-- map = the run's map (results go in as they come). Returns nil for bad
-- input.
function M.newProbe(pts, map)
  if type(pts) ~= "table" or type(map) ~= "table" then return nil end
  local samples = resample(pts)
  if not samples then return nil end
  return {map = map, samples = samples, length = samples[#samples].s, i = 1, rays = 0, bad = 0,
    front = nil, prev = nil, state = "probing", iCar = 1}
end

-- The s (m along the probe's raw route) nearest to world (x, y), or nil.
function M.project(pr, x, y)
  if type(pr) ~= "table" or not (finite(x) and finite(y)) then return nil end
  local sm = pr.samples
  local best, bi = huge, 1
  for i = 1, #sm do
    local d = (sm[i].x - x) ^ 2 + (sm[i].y - y) ^ 2
    if d < best then best, bi = d, i end
  end
  local p = sm[bi]
  local s = p.s + (x - p.x) * p.tx + (y - p.y) * p.ty
  return min(pr.length, max(0, s))
end

-- One side of a sample: the reason it is bad, or nil (ok), and the
-- hazard's height off the reference line (dz) and whether it was seen at
-- the edge point (atEdge: its face lies between the midpoint and the edge
-- point). prev: the previous sample's accepted {e (the edge point's height
-- relative to the centre), m (the midpoint's)} of that side, or nil.
local function classify(zc, zm, ze, prev)
  if not (zm and ze) then return "no_ground" end
  local dEdge = ze - (2 * zm - zc)
  if abs(dEdge) > M.EDGE_DZ then return dEdge < 0 and "ditch" or "kerb", dEdge, true end
  local dMid = zm - (zc + ze) / 2
  if abs(dMid) > M.MID_DZ then return dMid < 0 and "ditch" or "kerb", dMid, false end
  if prev then
    local de, dm = (ze - zc) - prev.e, (zm - zc) - prev.m
    -- a cross-fall change moves the edge point twice the midpoint (linear
    -- across): not a step (0.4.3 C2)
    if abs(de) > M.STEP_DZ and abs(de - 2 * dm) > M.STEP_LIN_TOL then return "step", de - 2 * dm, true end
  end
  return nil
end

-- The face of a hazard seen at the edge point (classify's atEdge): bisects
-- between the midpoint (e / 2) and the edge point (e) along the normal (nx,
-- ny) with up to rays downward rays; a lateral is the hazard's where the
-- ground lies more than FACE_DZ off the reference line through the centre
-- and the midpoint (to the hazard's side, sign of dz) or is missing.
-- Returns the face's distance inside the edge point (m, the last lateral
-- found clear: the face lies beyond it) or nil (no ray, or none found
-- clear), the rays cast and whether none was found clear (spans). A
-- bracket with no clear lateral is no face: the reference line itself is
-- off where the hazard spans the whole outer half (a raised centre, e.g.
-- an obstacle on the road's middle, which the radar owns: test_vown's box
-- at the scan edge read a "kerb" on both sides with its face at the
-- midpoint, a passage cap at the box; test_vown_evade's poles on the
-- centre line, a bound past CENTRE beside them).
local function locateFace(cast, p, nx, ny, e, zc, zm, dz, rays)
  if not (rays and rays >= 1) then return nil, 0 end
  local a, b, used, clear = 0.5 * e, e, 0, false
  local sg = dz < 0 and -1 or 1
  for _ = 1, rays do
    local m = 0.5 * (a + b)
    local zq = ground(cast, p.x + m * nx, p.y + m * ny, p.z)
    used = used + 1
    local ref = zc + (zm - zc) * m / (0.5 * e)
    if not zq or sg * (zq - ref) > M.FACE_DZ then
      b = m
    else
      a, clear = m, true
    end
  end
  if clear then return e - a, used, false end
  return nil, used, true
end

-- the outer records' kinds, the worse winning a merge
local OUTER_RANK = {flat = 1, kerb = 2, bad = 3}

-- An outer record (map.outer) of kind at (x, y), outward normal (nx, ny),
-- of the sample's height z: one of the same edge and level within MERGE
-- takes the worse kind, or of the same kind the inner place.
-- ext (a flat record's, L3a): its flat extent, m beyond (x, y) along the
-- normal; two flat ones merged keep the nearer extent (bad wins).
-- sh (q136, a flat record's shoulder survey: {x, lim, brk}, from (x, y) along the normal): the shoulder extent x (nil:
-- the ext's) of a survey that went on beyond the material's, the limit lim it was aimed at (rec.sx, rec.sl) and
-- whether it ended at a real break (brk, rec.sb: a ground step, a ditch, no ground, a pole or level ray) rather than at
-- its aim (the 0.5 m step grid ending short of lim, or the reach). It never touches ext: the normal line reads only
-- ext, the shoulder room rec.sx. Two surveys merge by their breaks: the nearest real break wins, else the farther (a
-- survey that reached its limit says nothing beyond it); sl keeps the farthest limit.
local function mergeShoulder(rec, off, ext, sh)
  if not sh then return false end
  local xOld = rec.sx or rec.ext -- (in rec's frame)
  local lOld = rec.sl or xOld
  local xNew = (sh.x or ext) and off + (sh.x or ext) or nil
  local lNew = off + sh.lim
  local brkO = xOld and rec.sb == true
  local brkN = xNew and sh.brk == true
  local x
  if brkO and brkN then x = min(xOld, xNew)
  elseif brkO then x = xOld
  elseif brkN then x = xNew
  else x = xOld and xNew and max(xOld, xNew) or xNew or xOld end
  local l = lOld and max(lOld, lNew) or lNew
  local b = (brkO or brkN) and true or nil
  local changed = x ~= rec.sx or l ~= rec.sl or b ~= rec.sb
  rec.sx, rec.sl, rec.sb = x, l, b
  return changed
end

local function outerRecord(om, x, y, nx, ny, kind, z, ext, sh)
  local r2 = M.MERGE * M.MERGE
  local rec = around(om, x, y, function(r)
    return sameEdge(r, nx, ny) and sameLevel(r.z, z) and (r.x - x) ^ 2 + (r.y - y) ^ 2 <= r2
  end)
  if rec then
    local off = (x - rec.x) * rec.nx + (y - rec.y) * rec.ny
    local inner = off < 0
    -- (the flat extents as laterals from rec's place along its normal)
    local xNew = kind == "flat" and finite(ext) and off + ext or nil
    local xOld = rec.kind == "flat" and finite(rec.ext) and rec.ext or nil
    local changed = false
    if kind == "flat" and rec.kind == "flat" and mergeShoulder(rec, off, ext, sh) then changed = true end
    if OUTER_RANK[kind] > OUTER_RANK[rec.kind] or (kind == rec.kind and inner) then
      rec.x, rec.y, rec.kind = x, y, kind
      if kind == "flat" then
        local xm = xOld and xNew and min(xOld, xNew) or xNew or xOld
        rec.ext = xm and xm - off or nil
        -- (the shoulder's laterals moved with the place)
        if rec.sx then rec.sx = rec.sx - off end
        if rec.sl then rec.sl = rec.sl - off end
      else
        rec.ext, rec.sx, rec.sl, rec.sb = nil, nil, nil, nil
      end
      om.ver = (om.ver or 0) + 1
    elseif kind == "flat" and rec.kind == "flat" and xNew and not (xOld and xOld <= xNew) then
      rec.ext = xNew
      om.ver = (om.ver or 0) + 1
    elseif changed then
      om.ver = (om.ver or 0) + 1
    end
    return
  end
  local key = cellKey(floor(x / M.CELL), floor(y / M.CELL))
  local list = om.cells[key]
  if not list then
    list = {}
    om.cells[key] = list
  end
  local isFlat = kind == "flat"
  list[#list + 1] = {x = x, y = y, nx = nx, ny = ny, kind = kind, z = z, ext = isFlat and ext or nil,
    sx = isFlat and sh and (sh.x or ext) or nil, sl = isFlat and sh and sh.lim or nil,
    sb = isFlat and sh and sh.brk or nil}
  om.n, om.ver = om.n + 1, (om.ver or 0) + 1
end

-- The outer survey of an ok side of sample p (see OUTER_REACH): normal
-- (nx, ny), edge point e (ground ze), outer offset o, centre ground zc.
-- Returns the rays cast (at most OUTER_RAYS; with mx, the side's material
-- extent beyond o (queueOuter), OUTER_EXT_EXTRA more).
-- The ground at lateral m off the chord from the centre (zc) through the
-- edge point e (ze), extended (outerSide's), or nil without ground. (No
-- closure: it keeps LuaJIT's traces through the probe.)
local function outerOff(cast, p, nx, ny, e, zc, ze, m)
  local z = ground(cast, p.x + m * nx, p.y + m * ny, p.z)
  return z and z - (zc + (ze - zc) * m / e) or nil
end

-- The flat extent beyond o of a side read flat to o (OUTER_EXT_STEP) out
-- to its material extent mx (> o): the lateral of the flat run's last
-- point, capped POLE_PAD inside a level ray's hit. Returns it and the rays
-- cast.
-- (q136) wx (> mx, or without mx the shoulder's alone): the flat run goes on to wx when it reached mx; the
-- second result is that shoulder extent (flat to wx or to where it broke, capped by the same level rays), the
-- first is exactly the run to mx alone (nil without mx): a pole beyond mx's proof never narrows it.
-- The third result: whether the shoulder run ended at a real break (a ground step, a ditch, no ground, a level ray's
-- hit) and not at its aim (the step grid ended short of wx, or the reach): only a real break says anything about what
-- lies beyond (mergeShoulder). The last: the rays cast.
local function flatExtent(cast, p, nx, ny, e, o, zc, ze, mx, wx)
  local reach = o + LN.EXT_MAX - M.OUTER_REACH
  local limM = mx and min(reach, mx) + 1e-9 or nil
  local lim = wx and min(reach, max(wx, mx or wx)) + 1e-9 or limM
  local x, xm, used, brk = o, limM and o or nil, 0, false
  local m = o + M.OUTER_EXT_STEP
  while m <= lim do
    local d = outerOff(cast, p, nx, ny, e, zc, ze, m)
    used = used + 1
    if not d or abs(d) > M.EDGE_DZ then
      brk = true
      break
    end
    x = m
    if limM and m <= limM then xm = m end
    m = m + M.OUTER_EXT_STEP
  end
  -- (to o too: the body now goes where the old reach's single OUTER_WALL_H
  -- ray was the only one) along the chord (its slope per m of lateral)
  local sl = (ze - zc) / e
  local dl = sqrt(1 + sl * sl)
  local dir = {x = nx / dl, y = ny / dl, z = sl / dl}
  local xw = x
  for _, h in ipairs(M.OUTER_LEVEL_H) do
    local len = ((xm or xw) - e) * dl
    local lenW = (xw - e) * dl
    if len <= 0 or lenW <= 0 then break end
    local hit = cast({x = p.x + e * nx, y = p.y + e * ny, z = ze + h}, dir, math.max(len, lenW))
    used = used + 1
    if finite(hit) and hit >= 0 then
      local hx = e + hit / dl - M.POLE_PAD
      if xm and hit < len then xm = min(xm, hx) end
      if hit < lenW then xw, brk = min(xw, hx), true end
    end
  end
  -- (the shoulder's extent is never less than the material's: that proof stands)
  if xm then xw = max(xw, xm) end
  return xm, xw, brk, used
end

-- (q136) mx: the material extent beyond o to survey the flat extent to, wx: the shoulder extent beyond it to survey
-- the shoulder's flat extent to (queueOuter): the record's ext is the material's alone, its sx the shoulder's.
local function outerSide(om, cast, p, nx, ny, e, o, zc, ze, mx, wx)
  local used, kind, lat, a, b, ext, ex, brk = 2, nil, nil, nil, nil, nil, nil, true
  -- the level ray first: a thin wall, a fence or a rail between the edge
  -- point and o (the downward rays step over it) is bad at its face
  local len = o - e
  local hit = cast({x = p.x + e * nx, y = p.y + e * ny, z = ze + M.OUTER_WALL_H}, {x = nx, y = ny, z = 0}, len)
  if finite(hit) and hit >= 0 and hit < len then
    kind, lat, used = "bad", e + hit, 1
  else
    local q = 0.5 * (e + o)
    local d1 = outerOff(cast, p, nx, ny, e, zc, ze, q)
    if not d1 or d1 < -M.EDGE_DZ or d1 > M.OUTER_KERB_DZ then
      kind, lat = "bad", e
    elseif d1 > M.EDGE_DZ then
      a, b = e, q
    else
      local d2 = outerOff(cast, p, nx, ny, e, zc, ze, o)
      used = 3
      if not d2 or d2 < -M.EDGE_DZ then
        kind, lat = "flat", q
      elseif d2 > M.OUTER_KERB_DZ then
        kind, lat = "bad", e
      elseif d2 > M.EDGE_DZ then
        a, b = q, o
      else
        kind, lat = "flat", o
        if mx or wx then
          local xm, xw, b, n = flatExtent(cast, p, nx, ny, e, o, zc, ze, mx, wx)
          ext, ex, brk, used = xm and xm - o, xw - o, b, used + n
        end
      end
    end
  end
  if a then
    -- the face: the last lateral found clear (the face lies beyond it); a
    -- ray clearly below the road's chord (a ditch before the kerb) makes
    -- the side bad, never clear ground. A known limit (re-review 4,
    -- accepted): a ditch narrower than the bisection's step that lies
    -- between two of its rays (3.34-3.60 m before a kerb at 3.80, the first
    -- ray at 3.65) is not seen, and the kerb widens over it
    kind = "kerb"
    for _ = 1, M.OUTER_FACE_RAYS do
      local m = 0.5 * (a + b)
      local d = outerOff(cast, p, nx, ny, e, zc, ze, m)
      used = used + 1
      if d and d < -M.EDGE_DZ then
        kind = "bad"
        break
      end
      if not d or d > M.FACE_DZ then b = m else a = m end
    end
    lat = kind == "kerb" and a or e
  end
  local sh = kind == "flat" and wx and {x = ex and ex + o - lat or 0, lim = wx - lat, brk = brk} or nil
  outerRecord(om, p.x + lat * nx, p.y + lat * ny, nx, ny, kind, num(p.z, nil),
    kind == "flat" and mx and (ext or 0) or nil, sh)
  return used
end

-- the most rays one side's outer survey casts (outerSide), and with the
-- centre and the edge point cast again (a sample whose edge points another
-- window recorded: outerEntry without zc)
M.OUTER_RAYS = 3 + M.OUTER_FACE_RAYS
local OUTER_RERAYS = 2 + M.OUTER_RAYS
-- the more rays a side with the flat extent's survey (a queued mx: L3a-2)
-- may cast: flatExtent's over the face's bisection (OUTER_RAYS' share)
M.OUTER_EXT_EXTRA = max(0, M.OUTER_EXT_RAYS - M.OUTER_FACE_RAYS)
-- rays the start probe may spend on the outer survey on top of START_BUDGET
-- and START_FACE_BUDGET (fix round 2, C b): OUTER_RAYS on both sides of
-- every sample START_BUDGET covers (1296; on a fresh map, as the run's
-- start has, every entry carries its edge point's ground), so the queue
-- drains within the start frame, the first window's samples over
-- START_REACH have their outer records and the start's front is the edge
-- points' (no coverage rebuild in the pull-away). A flat shoulder casts 3
-- a side (486 over START_REACH).
M.START_OUTER_BUDGET = 2 * M.OUTER_RAYS * (M.START_REACH / M.STEP + 1)

-- Whether the outer survey of sample p's side (normal (nx, ny)) is in om:
-- an outer record of that edge and level within MERGE along the road and
-- between the edge point and the outer offset (within LAT_TOL).
-- (q136) sg (-1 left, 1 right): a sample with a shoulder extent beyond its material's and beyond the record's
-- surveyed limit (rec.sl; without it the record's ext: a survey without the shoulder) is not known for a flat
-- record: the survey is made again, to the shoulder's reach. Without a shoulder extent the place alone, as before.
local function outerKnown(om, p, nx, ny, sg)
  local r2, lo, hi = M.MERGE * M.MERGE, p.e - M.LAT_TOL, p.oe + M.LAT_TOL
  local m = 0.5 * (p.e + p.oe)
  local z = num(p.z, nil)
  local need
  if sg and M.FLAT_WIDEN then
    local mx, sx
    if sg < 0 then mx, sx = p.mxL, p.sxL else mx, sx = p.mxR, p.sxR end
    if sx and sx > p.oe and (not mx or sx > mx) then need = sx - 1e-6 end
  end
  return around(om, p.x + m * nx, p.y + m * ny, function(r)
    if not (sameEdge(r, nx, ny) and sameLevel(r.z, z)) then return false end
    local ax, ay = r.x - p.x, r.y - p.y
    local l, along = ax * nx + ay * ny, ax * ny - ay * nx
    if not (along * along <= r2 and l >= lo and l <= hi) then return false end
    if need and r.kind == "flat" and l + (r.sl or r.ext or 0) < need then return false end
    return true
  end) ~= nil
end

-- The material extent (L3a-2: p.mxL, p.mxR, fearless/matext) of sample
-- p's side sg (-1 left, 1 right) when it reaches beyond the outer offset
-- (the flat extent's survey wants it), else nil.
-- (q136) The second result is the shoulder extent sxL, sxR (a flat grass or dirt shoulder beside the road:
-- fearless/matext SHOULDER_GM) when it reaches beyond both the outer offset and the material's: the survey goes on
-- to it as a record's own shoulder extent (rec.sx), while ext stays the material's alone.
local function extOf(p, sg)
  -- (if/else: `sg < 0 and p.mxL or p.mxR` gave the left side the right's
  -- extent where the left has none)
  local mx, sx
  if sg < 0 then mx, sx = p.mxL, p.sxL else mx, sx = p.mxR, p.sxR end
  if not (M.FLAT_WIDEN and p.oe) then return nil end
  local m = mx and mx > p.oe and mx or nil
  local w = sx and sx > p.oe and (not m or sx > m) and sx or nil
  return m, w
end

-- Queues the outer survey of sample p's side sg (normal (nx, ny); zc, ze:
-- the centre's and the edge point's ground, nil = cast them again).
local function queueOuter(pr, p, sg, nx, ny, zc, ze)
  local q = pr.oq
  if not q then
    q = {head = 1, n = 0}
    pr.oq = q
  end
  q.n = q.n + 1
  local mx, wx = extOf(p, sg)
  q[q.n] = {p = p, nx = nx, ny = ny, zc = zc, ze = ze, mx = mx, wx = wx}
end

-- One queued outer survey (queueOuter): its rays.
local function outerEntry(om, cast, o)
  local p, zc, ze, used = o.p, o.zc, o.ze, 0
  if not zc then
    zc = ground(cast, p.x, p.y, p.z)
    used = 1
    if not zc then return used end
    ze = ground(cast, p.x + p.e * o.nx, p.y + p.e * o.ny, p.z)
    used = 2
    if not ze then return used end
  end
  return used + outerSide(om, cast, p, o.nx, o.ny, p.e, p.oe, zc, ze, o.mx, o.wx)
end

-- The outer queue's surveys while one fits in the left rays and the credit
-- (the entries behind the car's carS dropped). Returns the rays cast.
-- The credit (re-review 11): the rays left over while an entry waits are
-- carried to the next frame, never more than one entry's cost
-- (OUTER_RERAYS, + OUTER_EXT_EXTRA for the waiting entry's flat extent),
-- so an entry costing more than a frame's leftover (5 rays
-- left a frame, an entry's 8-10) still runs within cost / leftover frames;
-- over the frames the survey stays within the caller's budget, and a
-- frame casts at most its budget + OUTER_RERAYS - 1 (49 of BUDGET 40).
local function outerStep(pr, cast, left, carS)
  local q, om = pr.oq, pr.map.outer
  if not (q and om) then return 0 end
  local avail, used = max(left, 0) + (pr.ocredit or 0), 0
  while q.head <= q.n do
    local o = q[q.head]
    if o.p.s >= carS then
      local cost = (o.zc and M.OUTER_RAYS or OUTER_RERAYS) + ((o.mx or o.wx) and M.OUTER_EXT_EXTRA or 0)
      if avail - used < cost then break end
      used = used + outerEntry(om, cast, o)
    end
    q[q.head] = nil
    q.head = q.head + 1
  end
  local head = q[q.head]
  pr.ocredit = head and min(avail - used, OUTER_RERAYS + ((head.mx or head.wx) and M.OUTER_EXT_EXTRA or 0)) or 0
  return used
end

-- The probe's front for the coverage (probeResult, probeStart): the edge
-- points' front, but no further than the outer survey's (re-review 11: the
-- sample before the queue's first waiting entry), so new outer records
-- ahead of the car rebuild the window as the edge points' do (rebuildDue's
-- coverage). With the survey done or the width at or above the cap,
-- use the edge points' front.
local function coverFront(pr)
  local q, f = pr.oq, pr.front
  if f and q and q.head <= q.n then return min(f, q[q.head].p.s - M.STEP) end
  return f
end

-- Sample p (index i): casts its rays, records both sides (and queues the
-- outer survey of its ok sides, 5j-A: queueOuter). spare: rays the frame's
-- budget leaves beyond the sample's RAYS (the faces' bisection,
-- locateFace; default none). Returns the rays cast and, of them, the
-- faces'.
local function probeSample(pr, p, i, cast, spare)
  local map, e = pr.map, p.e
  -- right normal (ty, -tx), as path.lua's frame (right-positive offsets)
  local rx, ry = p.ty, -p.tx
  local prev = pr.prev and pr.prev.i == i - 1 and pr.prev or nil
  local zc = ground(cast, p.x, p.y, p.z)
  local rays, faceRays = 1, 0
  local rel = {}
  spare = num(spare, 0)
  for _, side in ipairs({"left", "right"}) do
    local sg = side == "right" and 1 or -1
    local nx, ny = sg * rx, sg * ry
    local ex, ey = p.x + e * nx, p.y + e * ny
    local why, info
    if not zc then
      why = "no_ground"
    else
      local zm = ground(cast, p.x + 0.5 * e * nx, p.y + 0.5 * e * ny, p.z)
      local ze = nil
      rays = rays + 1
      if zm then
        ze = ground(cast, ex, ey, p.z)
        rays = rays + 1
      end
      local dz, atEdge
      why, dz, atEdge = classify(zc, zm, ze, prev and prev[side])
      -- only an accepted side carries its height on: after a kerb's end
      -- the first flat sample is no step
      if not why then rel[side] = {e = ze - zc, m = zm - zc} end
      -- (a moved edge point probed again: its outer survey once, MOVE_TOL)
      if not why and map.outer and p.oe and not outerKnown(map.outer, p, nx, ny, sg) then
        queueOuter(pr, p, sg, nx, ny, zc, ze)
      end
      if why and dz then
        info = {dz = dz}
        if atEdge and (why == "kerb" or why == "ditch") then
          local face, used, spans = locateFace(cast, p, nx, ny, e, zc, zm, dz, min(M.FACE_RAYS, spare))
          info.faceIn, info.spans, rays, spare = face, spans or nil, rays + used, spare - used
          faceRays = faceRays + used
        end
      end
    end
    if M.record(map, ex, ey, nx, ny, why == nil, why, p.s, side, info, p.z) then pr.bad = pr.bad + 1 end
  end
  rel.i = i
  pr.prev = rel
  return rays, faceRays
end

-- Both sides of sample p already in the map (an overlapping window's, of
-- p's level, at p's edge point within MOVE_TOL). A sample that wants the outer survey (p.oe, a map with
-- map.outer, 5j-A) and whose ok sides lack it gets those sides queued for
-- the survey alone.
local function known(pr, p)
  local map = pr.map
  local rx, ry = p.ty, -p.tx
  local recs = {}
  for sg = -1, 1, 2 do
    local nx, ny = sg * rx, sg * ry
    -- (an ok record of another window's edge point MOVE_TOL off is no
    -- verdict here: re-probed, the base edge point's verdict narrows as any)
    local rec = nearRecord(map, p.x + p.e * nx, p.y + p.e * ny, nx, ny, num(p.z, nil), true)
    if not rec then return false end
    recs[sg] = rec
  end
  if map.outer and p.oe then
    for sg = -1, 1, 2 do
      local nx, ny = sg * rx, sg * ry
      if recs[sg].ok and not outerKnown(map.outer, p, nx, ny, sg) then
        queueOuter(pr, p, sg, nx, ny, nil, nil)
      end
    end
  end
  return true
end

-- Probes samples while a whole sample (RAYS rays) fits in budget, from the
-- car's place carS (m along the raw route; samples behind it are skipped)
-- up to carS + max(REACH, REACH_T * v) (far: min(REACH_MAX, REACH_FAR_T * v) when more). Returns the rays cast (at most
-- budget, + faces). The probe follows the car: call it every frame with
-- its s. reach: m instead of REACH (probeStart's). faces: rays for the
-- faces' bisection on top of budget (probeStart's START_FACE_BUDGET); nil
-- = the faces take what budget leaves over a sample's RAYS. The outer
-- survey (a map with map.outer, 5j-A) takes what budget leaves after the
-- edge points (outerStep, also after the probe is done), so the samples per
-- frame are today's and it may lag behind; outer: rays for it on top of
-- that (probeStart's START_OUTER_BUDGET; nil = none).
function M.stepProbe(pr, cast, budget, carS, v, reach, faces, outer, far)
  if type(pr) ~= "table" or type(cast) ~= "function" then return 0 end
  local oq = pr.oq
  if pr.state ~= "probing" and not (pr.state == "done" and oq and oq.head <= oq.n) then return 0 end
  budget = num(budget, 0)
  carS = num(carS, 0)
  local faceLeft = faces ~= nil and max(num(faces, 0), 0) or nil
  local target = carS + max(num(reach, M.REACH), M.REACH_T * max(num(v, 0), 0),
    far == true and min(M.REACH_MAX, M.REACH_FAR_T * max(num(v, 0), 0)) or 0)
  local sm, used, faceUsed = pr.samples, 0, 0
  while sm[pr.i] and sm[pr.i].s < carS do pr.i = pr.i + 1 end
  while pr.state == "probing" do
    local p = sm[pr.i]
    if not p then
      pr.state = "done"
      break
    end
    if p.s > target then break end
    if not p.e or known(pr, p) then
      -- nothing to learn here: no given width (CENTRE anyway), or probed
      -- (its missing outer survey queued)
      pr.front = p.s
    else
      if budget - used < M.RAYS then break end
      local rays, fr = probeSample(pr, p, pr.i, cast, faceLeft or budget - used - M.RAYS)
      if faceLeft then
        faceLeft, faceUsed, rays = faceLeft - fr, faceUsed + fr, rays - fr
      end
      used = used + rays
      pr.front = p.s
    end
    pr.i = pr.i + 1
  end
  local outerUsed = outerStep(pr, cast, budget - used + max(num(outer, 0), 0), carS)
  pr.rays = pr.rays + used + faceUsed + outerUsed
  return used + faceUsed + outerUsed
end

-- The run's start probe (fearless_vown before its first window): one
-- synchronous stepProbe of the window's raw points pts over START_REACH
-- with START_BUDGET (+ START_FACE_BUDGET for the faces, + START_OUTER_BUDGET
-- for the outer survey) from the car's place (x, y) at speed v, into map.
-- Returns the accepted reach ahead of the car (m: the probe's front
-- (coverFront) - the car's s), or nil without a probe (bad arguments, no
-- cast).
function M.probeStart(pts, map, cast, x, y, v)
  if type(cast) ~= "function" then return nil end
  local pr = M.newProbe(pts, map)
  local carS = pr and M.project(pr, x, y)
  if not carS then return nil end
  -- (L3a-2: the flat extent's surveys on top, OUTER_EXT_EXTRA a side that
  -- wants one: none without material extents, the budget today's)
  local ext = 0
  for _, p in ipairs(pr.samples) do
    if p.s >= carS and p.s <= carS + M.START_REACH then
      for sg = -1, 1, 2 do
        local m, w = extOf(p, sg)
        if m or w then ext = ext + 1 end
      end
    end
  end
  M.stepProbe(pr, cast, M.START_BUDGET, carS, v, M.START_REACH, M.START_FACE_BUDGET,
    M.START_OUTER_BUDGET + ext * M.OUTER_EXT_EXTRA)
  local f = coverFront(pr)
  return f and max(0, f - carS) or 0
end

-- m/s: a rebuilt window's speed profile starts at the old plan at the car
-- (continuity) unless that plan is more than this under the car's speed:
-- an accelerating car lags its plan and a braking one leads it by a few
-- tenths; an old plan a whole m/s under the car is not the car's plan (the
-- calibration's 0 while the car already rolls, a stale stop profile).
M.CONT_DV = 1

-- The speed a rebuilt window's profile starts at: vOld (the old plan at
-- the rear axle, nil = none) when it is not CONT_DV under the car's v, else v.
function M.rebuildV0(vOld, v)
  v = num(v, 0)
  if finite(vOld) and vOld >= v - M.CONT_DV then return vOld end
  return v
end

-- {state = "probing" | "done" (the window's end reached), front = s of the
-- furthest sample looked at (m along the raw route, nil before any; no
-- further than the outer survey's, coverFront), rays, bad = the sides this
-- probe made bad}
function M.probeResult(pr)
  if type(pr) ~= "table" then return nil end
  return {state = pr.state, front = coverFront(pr), rays = pr.rays, bad = pr.bad}
end

-- m: the half-span of rawFrame's raw-route chord (its normals) and
-- kerbLaterals' curvature (three points this far apart along the samples)
M.KERB_K_SPAN = 3
-- 1/m: the largest curvature kerbLaterals corrects by (R 5 m)
M.KERB_K_MAX = 0.2
-- the passes of rawFrame's normal from the raw route's own chord
local RAW_PASSES = 2

-- The first and last sample index within KERB_K_SPAN of arc around sample
-- i of B (rawFrame's points; the neighbours without s).
local function spanOf(B, i, n)
  local c = B[i]
  if not c.s then return (B[i - 1] and i - 1 or i), (B[i + 1] and i + 1 or i) end
  local j, l = i, i
  while j > 1 and B[j - 1] and B[j - 1].s and c.s - B[j].s < M.KERB_K_SPAN do j = j - 1 end
  while l < n and B[l + 1] and B[l + 1].s and B[l].s - c.s < M.KERB_K_SPAN do l = l + 1 end
  return j, l
end

-- The raw route under the samples pts (s, x, y, dev, tx, ty): per sample
-- {x, y, rx, ry (its right normal), s} or nil (no position). The samples'
-- own tangent is the line's: where the line crosses the road it tilts by
-- the dev's slope (0.08 rad at the C1 street's kerb, the stage-1 line
-- swinging 0.3 m over 4 m), and a record KERB_REACH along that normal
-- reads 0.15-0.3 m off (sideLimits' bad records, up to SWEEP along: 0.48
-- m at 8 m, 0.4.3 C2). So the normal is taken from the raw route's own
-- chord over +-KERB_K_SPAN, RAW_PASSES times from the line's tangent (each
-- pass leaves the error times dev's slope, a few mm after two).
local function rawFrame(pts)
  local n, B = #pts, {}
  for i = 1, n do
    local p = pts[i]
    if finite(p.x) and finite(p.y) then
      local tx, ty = p.tx, p.ty
      if not (finite(tx) and finite(ty)) then
        local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
        tx, ty = num(b.x, p.x) - num(a.x, p.x), num(b.y, p.y) - num(a.y, p.y)
        local l = sqrt(tx * tx + ty * ty)
        if l > 1e-9 then tx, ty = tx / l, ty / l else tx, ty = 1, 0 end
      end
      local rx, ry, dev = ty, -tx, num(p.dev, 0)
      B[i] = {x = p.x - dev * rx, y = p.y - dev * ry, rx = rx, ry = ry, s = num(p.s, nil)}
    end
  end
  for _ = 1, RAW_PASSES do
    local nb = {}
    for i = 1, n do
      local c = B[i]
      if c then
        local j, l = spanOf(B, i, n)
        local tx, ty = B[l].x - B[j].x, B[l].y - B[j].y
        local len = sqrt(tx * tx + ty * ty)
        if j ~= l and len > 1e-6 then
          local p, rx, ry = pts[i], ty / len, -tx / len
          local dev = num(p.dev, 0)
          nb[i] = {x = p.x - dev * rx, y = p.y - dev * ry, rx = rx, ry = ry, s = c.s}
        else
          nb[i] = c
        end
      end
    end
    B = nb
  end
  return B
end

-- Bounds ---------------------------------------------------------------------

-- Per-sample caps for line.bounds opts.sideLimit: pts = path samples (s,
-- x, y, hw, hwGiven, and optionally dev (the offset from the raw route,
-- right-positive) and tx, ty); hwE = their narrowed half-widths (line
-- passes its own; nil = computed here). Returns left, right: tables of the
-- largest allowed magnitudes, math.huge where the edge is accepted,
-- line.CENTRE elsewhere (untested, bad, swept, no given width).
-- The own lane's centre magnitude at sample p of narrowed half-width hw
-- (sideLimits' floor): next to the divider on a two-way count, else hw / 2.
local function laneCentre(p, hw, rhd)
  local lf, lb = p.lf, p.lb
  local div = LANES.divider(lf, lb, hw, rhd)
  if not div then return hw / 2 end
  local w = 2 * hw / (lf + lb)
  return rhd and -(div - w / 2) or div + w / 2
end

-- One side's cap with the floor (side: -1 left, 1 right): the verdict v at
-- edge offset e, the raw route's point (bx, by), its right normal (rx, ry).
local function floorCap(map, v, p, hw, fl, side, e, bx, by, rx, ry)
  local c = laneCentre(p, hw, fl.rhd == true)
  if not (finite(c) and c > LN.CENTRE) then return LN.CENTRE end
  if v == "bad" then
    local nx, ny = side * rx, side * ry
    local lat = M.queryBad(map, bx + side * e * rx, by + side * e * ry, nx, ny, bx, by)
    if not lat then return LN.CENTRE end
    return max(LN.CENTRE, min(c, lat - num(fl.halfWidth, 0) - M.EDGE_BAD_PAD))
  end
  return c
end

-- m along the route: a corner's leg answers the edge query (legVerdict)
-- this far past the corner's split onto the other leg (OK_REACH's reach)
M.LEG_REACH = M.OK_REACH

-- The verdict of side (-1 left, 1 right) at corner sample p (0.4.3 5c-B;
-- p.cgeo, fearless/path widthMarks) by the corner's legs' own frames: at a
-- kink the two legs' records have normals up to the corner's turn apart and
-- the line's normal between them can match neither within OK_REACH, so the
-- inside corner read "untested" (CENTRE). Each leg within LEG_REACH of its
-- side of the split is asked at its edge point e (m) over the foot of p on
-- the leg's line (clamped to the leg's own half-line) with the leg's normal:
-- "bad" if one is bad (badCap then caps the side at its face as before),
-- "ok" if one is ok, else nil.
local function legVerdict(map, p, c, side, e)
  local lam = p.cpos
  if not finite(lam) then return nil end
  local v = nil
  for leg = 1, 2 do
    local px, py, dx, dy = c.p1x, c.p1y, c.d1x, c.d1y
    if leg == 2 then px, py, dx, dy = c.p2x, c.p2y, c.d2x, c.d2y end
    local near = (leg == 1 and lam <= M.LEG_REACH) or (leg == 2 and lam >= -M.LEG_REACH)
    if near then
      local t = (p.x - px) * dx + (p.y - py) * dy
      if leg == 1 then t = min(t, 0) else t = max(t, 0) end
      local fx, fy = px + t * dx, py + t * dy
      local nx, ny = side * dy, -side * dx
      local r = M.query(map, fx + e * nx, fy + e * ny, nx, ny)
      if r == "bad" then return "bad" end
      if r == "ok" then v = "ok" end
    end
  end
  return v
end

-- The bad reasons that cap a full-road side at their record (badCap); any
-- other (no_ground: missing ground may start anywhere inside the record)
-- keeps the side at CENTRE
local CAPPED = {kerb = true, ditch = true, step = true}

-- A full-road side's cap at a bad verdict (0.4.3 C2: floorCap's rule
-- without the lane's centre): over the side's bad records within SWEEP of
-- its edge point (side: -1 left, 1 right; the raw route's point (bx, by),
-- its right normal (rx, ry)), the innermost of a kerb's or a ditch's
-- located face (lat - faceIn) - halfWidth - the tracking allowance track
-- (m, the bound's own, at least TRACK_LOW) - FACE_MARGIN (the face is
-- surveyed, so FACE_MARGIN in EDGE_MARGIN's place; the car's corners on a
-- bend's inside leave the line by the tracking, test_line_edge) and of a
-- step record's lat - halfWidth - EDGE_BAD_PAD, never below CENTRE (line's
-- floor: the room where it is narrower; line's hard maximum keeps it within
-- the room). Any other bad record keeps the side at CENTRE, as before C2: a
-- no_ground one, a kerb's or a ditch's without a located face (no face
-- rays left, classified at the midpoint, or spans: the hazard spans the
-- outer half, maybe a raised centre, an obstacle the radar owns; the
-- review's 1 m box on the centre line with the frame's budget spent read a
-- face-less "kerb" on both sides, 2.25 m of room beside it).
local function badCap(map, side, e, bx, by, rx, ry, halfWidth, track)
  local nx, ny = side * rx, side * ry
  local x, y = bx + e * nx, by + e * ny
  local sweep2, cap, centre = M.SWEEP * M.SWEEP, nil, false
  around(map, x, y, function(r)
    if r.ok or not sameEdge(r, nx, ny) or (x - r.x) ^ 2 + (y - r.y) ^ 2 > sweep2 then return false end
    local step = r.reason == "step"
    if not CAPPED[r.reason] or r.spans or not (step or finite(r.faceIn)) then
      centre = true
      return true
    end
    local l = (r.x - bx) * nx + (r.y - by) * ny
    if step then
      l = l - M.EDGE_BAD_PAD
    else
      l = l - r.faceIn - max(LN.TRACK_LOW, track) - M.FACE_MARGIN
    end
    cap = cap and min(cap, l) or l
    return false
  end)
  if centre or not cap then return LN.CENTRE end
  return max(LN.CENTRE, cap - halfWidth)
end

-- The tracking allowance car.track(p, i) at sample p (sideLimits), or
-- line's TRACK_FLOOR without one or when it fails.
local function padOf(fn, p, i)
  if not fn then return LN.TRACK_FLOOR end
  local okCall, t = pcall(fn, p, i)
  return okCall and finite(t) and t or LN.TRACK_FLOOR
end

-- car (0.4.3 C2, the full road; nil in lane mode): the car's halfWidth (m)
-- or {halfWidth = m, track = function(p, i) -> m (the bound's tracking
-- allowance at sample p: line.trackAllowance)}: a bad kerb, ditch or step
-- side then gets badCap's cap, not CENTRE.
function M.sideLimits(map, pts, hwE, flo, car)
  local left, right = {}, {}
  local hwCar = type(car) == "table" and car.halfWidth or car
  hwCar = finite(hwCar) and hwCar > 0 and hwCar or nil
  local padAt = type(car) == "table" and type(car.track) == "function" and car.track or nil
  if type(pts) ~= "table" then return left, right end
  local n = #pts
  local empty = type(map) ~= "table" or map.n == 0
  local fl = type(flo) == "table" and flo or nil
  -- the raw route's points and normals under the samples for the bad
  -- records' laterals (rawFrame, as kerbLaterals: the samples' own tangent
  -- is the line's)
  local B = {}
  if not empty or fl then
    tangents(pts)
    if type(hwE) ~= "table" then hwE = LN.narrowed(pts, LN.NARROW_REACH) end
    B = rawFrame(pts)
  end
  -- (the own side with the floor: rhd the left (-), else the right)
  local own = fl and (fl.rhd == true and -1 or 1) or nil
  for i = 1, n do
    local l, r = LN.CENTRE, LN.CENTRE
    local p = pts[i]
    local e = (not empty or fl) and edgeOffset(hwE[i], p.hwGiven ~= false and finite(p.hw), LN.hwMax(p)) or nil
    if e then
      -- the verdicts at the sample's own edge points (the line's normal
      -- through the raw route's point under it: an ok record's LAT_TOL and
      -- OK_REACH are wider than the tilt moves them)
      local dev = num(p.dev, 0)
      local rx, ry = p.ty, -p.tx
      local bx, by = p.x - dev * rx, p.y - dev * ry
      local vl = not empty and M.query(map, bx - e * rx, by - e * ry, -rx, -ry) or nil
      local vr = not empty and M.query(map, bx + e * rx, by + e * ry, rx, ry) or nil
      -- at a corner an untested side asks either leg's own frame
      if not empty and p.cgeo then
        if vl == nil then vl = legVerdict(map, p, p.cgeo, -1, e) end
        if vr == nil then vr = legVerdict(map, p, p.cgeo, 1, e) end
      end
      -- the bad records' laterals from the raw route's own frame (rawFrame:
      -- the line's tilted normal reads a record SWEEP along up to SWEEP x
      -- the tilt off, 0.48 m at 8 m on a swing of 0.3 m over 4 m)
      local c = B[i]
      if c then bx, by, rx, ry = c.x, c.y, c.rx, c.ry end
      if vl == "ok" then
        l = huge
      elseif own == -1 then
        l = floorCap(map, vl, p, hwE[i], fl, -1, e, bx, by, rx, ry)
      elseif vl == "bad" and hwCar and not fl then
        l = badCap(map, -1, e, bx, by, rx, ry, hwCar, padOf(padAt, p, i))
      end
      if vr == "ok" then
        r = huge
      elseif own == 1 then
        r = floorCap(map, vr, p, hwE[i], fl, 1, e, bx, by, rx, ry)
      elseif vr == "bad" and hwCar and not fl then
        r = badCap(map, 1, e, bx, by, rx, ry, hwCar, padOf(padAt, p, i))
      end
    end
    left[i], right[i] = l, r
  end
  return left, right
end

-- m: a kerb record bounds the road's room (kerbLaterals) this far along the
-- road from it: half the probe's STEP between two records + the frames'
-- difference (OK_REACH's reasoning)
M.KERB_REACH = M.OK_REACH
-- m: ... and at most this far inside the sample's hw (the probe's edge
-- point: EDGE_MARGIN inside the edge, the probed line up to CENTRE off the
-- route); a record further in was probed on another frame of the road (a
-- window moved sideways) or at a narrowed neighbour, and binds nothing
M.KERB_IN = LN.EDGE_MARGIN + LN.CENTRE

-- The kerb records' laterals at path samples pts (s, x, y, hw, hwGiven,
-- dev, tx, ty, as sideLimits; the raw route's points and normals from
-- rawFrame, the pts untouched): per sample and side the innermost
-- "kerb" record, or "ditch" record with a located face (0.4.3 C2 review),
-- of that edge within KERB_REACH of the edge point at the
-- sample's hw (along the road; at most KERB_IN inside it), as its face's
-- lateral (m, a magnitude) from the raw route's point: the record's less
-- its located faceIn (0.4.3 C2), else less EDGE_BAD_PAD; or nil. For
-- line.room (0.4.3 C1: a kerb is surveyed, so it bounds the narrow road's
-- room at its face, no margin). Returns left, right.
-- The raw route's curvature at sample i of B (rawFrame's points, n of
-- them; right-positive, 1/m) over +-KERB_K_SPAN of arc (0 without s or
-- neighbours), at most KERB_K_MAX.
local function rawCurvature(B, i, n)
  local c = B[i]
  if not (c and c.s) then return 0 end
  local j, l = spanOf(B, i, n)
  if j == i or l == i then return 0 end
  local a, b = B[j], B[l]
  local ux, uy, vx, vy = c.x - a.x, c.y - a.y, b.x - c.x, b.y - c.y
  local lu, lv = sqrt(ux * ux + uy * uy), sqrt(vx * vx + vy * vy)
  if lu < 1e-6 or lv < 1e-6 then return 0 end
  -- the heading's turn over the mean step: a right turn turns clockwise
  local cr = (ux * vy - uy * vx) / (lu * lv)
  local k = -2 * math.asin(max(-1, min(1, cr))) / (lu + lv)
  return max(-M.KERB_K_MAX, min(M.KERB_K_MAX, k))
end

-- B (optional): rawFrame(pts), shared with outerLaterals (roomLaterals).
function M.kerbLaterals(map, pts, B)
  local left, right = {}, {}
  if type(map) ~= "table" or map.n == 0 or type(pts) ~= "table" then return left, right end
  -- (no bad record: no kerb)
  if map.bad == 0 then return left, right end
  local n, r2 = #pts, M.KERB_REACH * M.KERB_REACH
  -- the raw route's points (bx, by) and normals under the samples
  B = B or rawFrame(pts)
  -- (the cells walked without around's closure: a closure keeps LuaJIT
  -- from compiling the loop, and this runs in every bounds call)
  local cells = map.badCells or map.cells
  for i = 1, n do
    local p, c = pts[i], B[i]
    if c and p.hwGiven ~= false and finite(p.hw) then
      local rx, ry, bx, by = c.rx, c.ry, c.x, c.y
      local k = rawCurvature(B, i, n)
      for side = -1, 1, 2 do
        local nx, ny = side * rx, side * ry
        local qx, qy = bx + p.hw * nx, by + p.hw * ny
        local lat = nil
        local cx, cy = floor(qx / M.CELL), floor(qy / M.CELL)
        for ix = cx - 1, cx + 1 do
          for iy = cy - 1, cy + 1 do
            local list = cells[cellKey(ix, iy)]
            for j = 1, list and #list or 0 do
              local rec = list[j]
              -- a kerb, or a ditch with a located face (0.4.3 C2 review: the
              -- face is surveyed as a kerb's; a face-less ditch binds nothing)
              local hazard = rec.reason == "kerb" or rec.reason == "ditch" and finite(rec.faceIn)
              if not rec.ok and hazard and sameEdge(rec, nx, ny) then
                local ax, ay = rec.x - bx, rec.y - by
                local l = ax * nx + ay * ny
                -- along the road from the sample's normal
                local along = ax * ny - ay * nx
                if l > 0 and l >= p.hw - M.KERB_IN and along * along <= r2 then
                  -- a kerb along the bend: a record `along` off the normal
                  -- projects k along^2 / 2 nearer on the bend's outside,
                  -- further on its inside (0.4.3 C2: a face at hw on the C1
                  -- street's R 60 bend measured 0.1 m in)
                  l = l - side * k * along * along / 2
                  -- the located face (0.4.3 C2), or the record's lateral
                  -- less EDGE_BAD_PAD: the face lies somewhere inside the
                  -- edge point
                  l = l - (finite(rec.faceIn) and rec.faceIn or M.EDGE_BAD_PAD)
                  lat = lat and min(lat, l) or l
                end
              end
            end
          end
        end
        if side < 0 then left[i] = lat else right[i] = lat end
      end
    end
  end
  return left, right
end

-- Whether the base map has a bad record (any reason: a kerb, a ditch, a
-- step, no ground) of the edge (nx, ny) within KERB_REACH along the road
-- from the raw route's point c (its edge at hw) and of the sample's level z
-- (LEVEL_DZ; nil: any): such a side gets no passage clearance
-- (outerLaterals). Another level's record neither widens nor vetoes.
-- reach (optional, m): along the road in place of KERB_REACH (the flat
-- extent's SWEEP).
local function baseBad(map, c, hw, nx, ny, z, reach)
  if map.n == 0 or map.bad == 0 then return false end
  reach = reach or M.KERB_REACH
  local r2, cells = reach * reach, map.badCells or map.cells
  -- (without around's closure: outerLaterals' loop stays compiled)
  local cx, cy = floor((c.x + hw * nx) / M.CELL), floor((c.y + hw * ny) / M.CELL)
  for ix = cx - 1, cx + 1 do
    for iy = cy - 1, cy + 1 do
      local list = cells[cellKey(ix, iy)]
      for j = 1, list and #list or 0 do
        local rec = list[j]
        if not rec.ok and sameEdge(rec, nx, ny) and sameLevel(rec.z, z) then
          local ax, ay = rec.x - c.x, rec.y - c.y
          local along = ax * ny - ay * nx
          if along * along <= r2 then return true end
        end
      end
    end
  end
  return false
end

-- Whether the alongs a[1..n] (m along the road of a side's flat records)
-- reach both ends +-w of the window (STEP - FLAT_GAP_TOL by default) with
-- no gap over STEP + FLAT_GAP_TOL between them (sorts a in place).
local function flatRun(a, n, w)
  for k = n + 1, #a do a[k] = nil end
  table.sort(a)
  if a[1] > -w or a[n] < w then return false end
  for k = 2, n do
    if a[k] - a[k - 1] > M.STEP + M.FLAT_GAP_TOL then return false end
  end
  return true
end

-- The current window's material extent cap of path sample i's side (-1
-- left, 1 right): the min of the samples' own mxL / mxR through both
-- ends of the reach +-xw m along the road (p.s). A missing extent or a
-- window ending before either end of the reach leaves it unproven.
-- The rear end alone can return the cap with a separate short-back flag,
-- so line bounds can distinguish the window seam from a material gap.
-- (q136) With shoulder the extent is the material's or the shoulder's, the farther.
local function mxOf(p, side, shoulder)
  local m, x
  if side < 0 then m, x = p.mxL, p.sxL else m, x = p.mxR, p.sxR end
  if shoulder and finite(x) then return finite(m) and max(m, x) or x end
  return m
end

local function mxCap(pts, i, side, xw, shoulder)
  local p = pts[i]
  local s = p.s
  local cap = mxOf(p, side, shoulder)
  if not (finite(cap) and finite(s)) then return nil end
  for dir = 1, -1, -2 do
    local j = i + dir
    while true do
      local q, m = pts[j], nil
      if not q and dir < 0 then return cap, true end
      if not (q and finite(q.s)) then return nil end
      m = mxOf(q, side, shoulder)
      if not finite(m) then return nil end
      cap = min(cap, m)
      if dir * (q.s - s) >= xw - 1e-6 then break end
      j = j + dir
    end
  end
  return cap
end

-- The surveyed edge beyond hw (5j-A) at path samples pts (as kerbLaterals):
-- per sample and side, over the outer records of that edge and of the
-- sample's level (LEVEL_DZ from its z) within KERB_REACH along the road
-- from the sample's normal (their laterals from the raw route's point,
-- bent as kerbLaterals'): none when one is bad; else a kerb face (kL, kR:
-- magnitudes): the innermost kerb's where it lies inside hw (it narrows,
-- as kerbLaterals), else where the nearest record along the road is a kerb
-- (a nearer flat one vetoes a farther kerb: the kerb may have ended) the
-- innermost kerb's within OUTER_WIDEN_REACH (it widens); without a kerb
-- and without a bad base record (baseBad) the innermost flat extent (fL,
-- fR). And the flat extent (xL, xR, L3a: magnitudes from the raw route's
-- point, bent as the others) where the side's flat records within +-STEP
-- along the road pass FLAT_MIN's continuity and no bad base record lies
-- within SWEEP: the min of their extents. Returns {kL, kR, fL, fR, xL, xR}
-- (tables, nil entries = none; all empty without map.outer). For line.room (a kerb face bounds the room, beyond
-- hw too) and the passage cap's clearance (a flat shoulder: fearless/line
-- roomFloors' p.clL, p.clR). B (optional): rawFrame(pts). (The cells are
-- walked without around's closure: this runs in every bounds call of a
-- window's build.)
-- The flat extent binds only with the current window's material proof
-- (fix round A, Codex review): the samples' own mxL, mxR (fearless/path
-- carries the window points'; m from the raw route) cap it, the min over
-- the same window along the road, and a sample in it without one (on that
-- side) widens nothing, whatever older records say (another window's,
-- another route offset's: their places are geometry, the cap is this
-- window's). o (optional): {reach (m: the car's farthest body end from its
-- reference, front or rear: the window along the road is
-- +-max(STEP + FLAT_GAP_TOL, reach + STEP / 2), so a long car's corner
-- stays over proven ground), noFlat (true: no xL, xR at all: the lane
-- mode's empty corner, fearless_vown cornerOpenOpts)}.
function M.outerLaterals(map, pts, B, o)
  local out = {kL = {}, kR = {}, fL = {}, fR = {}, xL = {}, xR = {}, backL = {}, backR = {}}
  local om = type(map) == "table" and map.outer or nil
  if type(om) ~= "table" or om.n == 0 or type(pts) ~= "table" then return out end
  local n, r2, cells, same = #pts, M.KERB_REACH * M.KERB_REACH, om.cells, M.SAME_EDGE
  local w2, ldz = M.OUTER_WIDEN_REACH * M.OUTER_WIDEN_REACH, M.LEVEL_DZ
  local flatOn = M.FLAT_WIDEN and not (type(o) == "table" and o.noFlat == true)
  -- (q136) o.shoulder: the flat extent may reach the shoulder's (a grass or dirt shoulder, p.sxL, p.sxR; the
  -- records surveyed beyond the material's proof count too); without it exactly the material's own
  local shoulder = type(o) == "table" and o.shoulder == true
  -- the flat extent's window along the road (+-STEP, FLAT_GAP_TOL more,
  -- or the body's reach: the extents' min, no other kind) and its
  -- continuity's (the records bracketing both ends: +-2 STEP by default;
  -- the cells' 3 x 3 cover CELL >= it, cr rings more beyond)
  local reach = type(o) == "table" and finite(o.reach) and o.reach or 0
  local xw = max(M.STEP + M.FLAT_GAP_TOL, reach + M.STEP / 2)
  -- (flatRun's ends +-(xw - 2 FLAT_GAP_TOL), a record every STEP beyond
  -- them: a car up to ~4 m front keeps the 3 x 3 cells)
  local cw = max(2 * M.STEP, xw + M.STEP - 2 * M.FLAT_GAP_TOL)
  local xw2, cw2, alongs = xw * xw, cw * cw, {}
  local cr = max(1, math.ceil(cw / M.CELL - 1e-9))
  B = B or rawFrame(pts)
  for i = 1, n do
    local p, c = pts[i], B[i]
    if c and p.hwGiven ~= false and finite(p.hw) then
      local k = rawCurvature(B, i, n)
      local z = finite(p.z) and p.z or nil
      for side = -1, 1, 2 do
        local nx, ny = side * c.rx, side * c.ry
        local bad, kerb, widen, flat = false, nil, nil, nil
        -- the nearest record along the road (a tie goes to the non-kerb)
        local near2, nearKerb = huge, false
        -- the flat extent's window: its flat records' alongs (na of them),
        -- their min extent, and whether another kind lies in it
        local na, xmin, xother = 0, nil, false
        local cx, cy = floor((c.x + p.hw * nx) / M.CELL), floor((c.y + p.hw * ny) / M.CELL)
        for ix = cx - cr, cx + cr do
          for iy = cy - cr, cy + cr do
            -- (the rings beyond 3 x 3: the flat extent's window alone)
            local ring = ix < cx - 1 or ix > cx + 1 or iy < cy - 1 or iy > cy + 1
            local list = not bad and (flatOn or not ring) and cells[cellKey(ix, iy)]
            for j = 1, list and #list or 0 do
              local rec = list[j]
              if rec.nx * nx + rec.ny * ny > same and not (z and rec.z and abs(rec.z - z) > ldz) then
                local ax, ay = rec.x - c.x, rec.y - c.y
                local along = ax * ny - ay * nx
                local a2 = along * along
                if a2 <= cw2 and flatOn then
                  -- (q136) the shoulder's reading: its extent when the record has one (never less than the
                  -- material's), else the material's
                  local rx = rec.ext
                  if shoulder and finite(rec.sx) then rx = finite(rx) and max(rx, rec.sx) or rec.sx end
                  if rec.kind == "flat" and finite(rx) then
                    na = na + 1
                    alongs[na] = along
                    if a2 <= xw2 then
                      local xl = ax * nx + ay * ny + rx - side * k * a2 / 2
                      xmin = xmin and min(xmin, xl) or xl
                    end
                  elseif a2 <= xw2 then
                    xother = true
                  end
                end
                if a2 <= r2 and not ring then
                  if rec.kind == "bad" then
                    bad = true
                    break
                  end
                  local isKerb = rec.kind == "kerb"
                  if a2 < near2 or (a2 == near2 and not isKerb) then near2, nearKerb = a2, isKerb end
                  local l = ax * nx + ay * ny - side * k * a2 / 2
                  if isKerb then
                    kerb = kerb and min(kerb, l) or l
                    if a2 <= w2 then widen = widen and min(widen, l) or l end
                  else
                    flat = flat and min(flat, l) or l
                  end
                end
              end
            end
          end
        end
        if not bad then
          local kv = nil
          if kerb and kerb < p.hw then
            kv = kerb
          elseif nearKerb then
            kv = widen
          end
          if side < 0 then out.kL[i] = kv else out.kR[i] = kv end
          if not kerb and flat and not baseBad(map, c, p.hw, nx, ny, z) then
            if side < 0 then out.fL[i] = flat else out.fR[i] = flat end
            if flatOn and not xother and na >= M.FLAT_MIN and xmin then
              local mx, shortBack = mxCap(pts, i, side, xw, shoulder)
              if mx and flatRun(alongs, na, xw - 2 * M.FLAT_GAP_TOL) and not baseBad(map, c, p.hw, nx, ny, z, M.SWEEP) then
                local x = min(xmin, mx)
                if shortBack then
                  if x - LN.FLAT_PAD > p.hw + LN.FLAT_MIN_GAIN then
                    if side < 0 then out.backL[i] = true else out.backR[i] = true end
                  end
                elseif side < 0 then
                  out.xL[i] = x
                else
                  out.xR[i] = x
                end
              end
            end
          end
        end
      end
    end
  end
  return out
end

-- kerbLaterals and outerLaterals over one rawFrame (fearless_vown's opts.kerbs):
-- left, right, outer.
-- o (optional): outerLaterals'.
function M.roomLaterals(map, pts, o)
  if type(map) ~= "table" or type(pts) ~= "table" then return M.kerbLaterals(map, pts) end
  local om = map.outer
  local B = (map.n > 0 or (type(om) == "table" and om.n > 0)) and rawFrame(pts) or nil
  local l, r = M.kerbLaterals(map, pts, B)
  return l, r, M.outerLaterals(map, pts, B, o)
end

-- Run state (fearless_vown's wiring; 0.3.6 8.3 decisions 4-6) -------------

-- s between two rebuilds of the window for the map (<= 2 Hz)
M.REBUILD_DT = 0.5
-- m the accepted front must have gained since the window's build
M.REBUILD_FRONT = 25
-- m added to a side's edge margin per mixed contact, the most in a run,
-- and s between two
M.MIXED_STEP, M.MIXED_MAX, M.MIXED_DT = 0.3, 1.2, 2
-- the share of the side's bound the line must be beyond (|dev| > it *
-- bound) for a mixed contact to count: the car is at the line's edge part
M.MIXED_SHARE = 0.6
-- the edge guard: GUARD_N separate crossings of a corner over hw within
-- GUARD_S s
M.GUARD_N, M.GUARD_S = 2, 10

-- The run's edge state: the extra margins per side (line.bounds
-- opts.edgeExtra), the last mixed contact's time, the rebuild trigger's
-- last values and the cells already reported (the edge events' thinning).
function M.newRun()
  return {extra = {left = 0, right = 0}, mixT = -huge, buildT = -huge, buildBad = 0, buildTo = 0,
    reported = {}, guard = {over = false, times = {}}, rebuilds = 0}
end

-- A window was built at sim time t with the map at its bad count and the
-- probe's accepted coverage reaching `to` (m of the car's odometer: the
-- odometer + the accepted front ahead of the car; nil keeps the last: no
-- probe result yet); see rebuildDue.
function M.built(run, t, map, to)
  if type(run) ~= "table" then return end
  run.buildT, run.buildBad = num(t, 0), type(map) == "table" and map.bad or 0
  run.buildTo = num(to, run.buildTo)
end

-- m: the window's accepted coverage ahead of the car below which a gain of
-- REBUILD_FRONT rebuilds it (the far part of a window waits for the next
-- one: a rebuild for every 25 m driven would rebuild the speed profile at
-- 1.6 Hz at 40 m/s for bounds the car does not reach yet)
M.REBUILD_AHEAD = 100

-- Whether the map changed enough for the current window to be rebuilt at
-- sim time t: a new bad side, or the probe's coverage reaching `to` (as in
-- built; nil without a probe) REBUILD_FRONT beyond the build's while the
-- build's coverage ahead of the car (odo: the odometer) is under
-- REBUILD_AHEAD; at most every REBUILD_DT. The odometer keeps the
-- comparison independent of a new window's probe (its s starts again at
-- the window's start).
function M.rebuildDue(run, t, map, to, odo)
  if type(run) ~= "table" or type(map) ~= "table" or not finite(t) then return false end
  if t - run.buildT < M.REBUILD_DT then return false end
  if map.bad > run.buildBad then return true end
  return finite(to) and finite(odo) and to >= run.buildTo + M.REBUILD_FRONT
    and run.buildTo - odo < M.REBUILD_AHEAD
end

-- The new bad sides since the last call, one per CELL cell and side (the
-- log's edge events; the map's own list has one per record).
function M.drainCellEvents(map, run)
  local out = {}
  for _, e in ipairs(M.drainEvents(map)) do
    local key = tostring(cellKey(floor(num(e.x, 0) / M.CELL), floor(num(e.y, 0) / M.CELL))) .. tostring(e.side)
    if not (run and run.reported[key]) then
      if run then run.reported[key] = true end
      out[#out + 1] = e
    end
  end
  return out
end

-- Whether a contact (fearless_vlearn contactSurfaces: material names,
-- false for an unknown one) is a mixed one that counts: every material
-- known (classOf(name) -> class or nil: fearless/learn surfaceClass) and
-- at least two classes (road vs loose ground); an unknown material never
-- counts.
function M.mixedContact(list, classOf)
  if type(list) ~= "table" or type(classOf) ~= "function" then return false end
  local first, two = nil, false
  for i = 1, #list do
    local name = list[i]
    if type(name) ~= "string" then return false end
    local cls = classOf(name)
    if cls == nil then return false end
    if first == nil then first = cls elseif cls ~= first then two = true end
  end
  return two
end

-- m driven on one surface class before it is the road's own class
-- (roadStep): a patch, a junction's paving or a shoulder strip is shorter
M.ROAD_CLS_M = 20

-- The road's own surface class (run.roadCls: "asphalt" | "loose" | nil)
-- from a contact list (as mixedContact) at odometer odo (m): a contact on
-- one known class sets it at once when none is known yet, else once that
-- class has carried the car ROAD_CLS_M on end (a mixed or unknown contact
-- neither confirms nor breaks the run). 0.4.6: on a loose road (a gravel
-- road of loose ground and dirt) a mixed contact is a paved patch or a
-- junction on the road itself, not its edge (mixedCounts).
function M.roadStep(run, list, classOf, odo)
  if type(run) ~= "table" or type(list) ~= "table" or type(classOf) ~= "function" or #list == 0 then return end
  local cls = nil
  for i = 1, #list do
    local name = list[i]
    local c = type(name) == "string" and classOf(name) or nil
    if c == nil or (cls and c ~= cls) then return end
    cls = c
  end
  odo = num(odo, 0)
  if run.roadCls == nil or cls == run.roadCls then
    run.roadCls, run.roadCand, run.roadCandOdo = cls, nil, nil
    return
  end
  if run.roadCand ~= cls then run.roadCand, run.roadCandOdo = cls, odo end
  if odo - run.roadCandOdo >= M.ROAD_CLS_M then run.roadCls, run.roadCand, run.roadCandOdo = cls, nil, nil end
end

-- Whether a contact is a mixed one that marks the road's edge: mixedContact
-- on a road whose own class (run.roadCls, roadStep) is not loose. On a
-- loose road the edge (dirt to grass) is loose on both sides and never
-- mixed; asphalt under a wheel there is the road's own patch. A paved
-- road's edge (asphalt beside gravel or grass) counts as before.
function M.mixedCounts(run, list, classOf)
  if type(run) == "table" and run.roadCls == "loose" then return false end
  return M.mixedContact(list, classOf)
end

-- One frame's mixed contact at sim time t, the line dev m off the raw
-- route (right-positive) with bound m of room on that side: the side
-- ("left" | "right") whose margin grew by MIXED_STEP (at most MIXED_MAX,
-- at most every MIXED_DT), or nil. The side is the line's (dev's sign).
function M.mixedStep(run, t, dev, bound)
  if type(run) ~= "table" or not (finite(t) and finite(dev) and finite(bound)) or bound <= 0 then return nil end
  if abs(dev) <= M.MIXED_SHARE * bound or t - run.mixT < M.MIXED_DT then return nil end
  local side = dev > 0 and "right" or "left"
  run.mixT = t
  run.extra[side] = min(M.MIXED_MAX, run.extra[side] + M.MIXED_STEP)
  return side
end

-- m: a corner's tolerance beyond the edge in the guard's test (overEdge)
M.GUARD_TOL = 0.1
-- m: the most bend sweep overEdge allows beyond the edge (the 27.11. log's
-- bend k -0.05 with l 3.6: 0.32 m; a tighter bend's sweep is no licence to
-- leave the road)
M.GUARD_SWEEP_MAX = 0.35

-- The widened edge (fearless/line roomFloors' p.reL / p.reR) the edge guard
-- tests a corner o m off the raw route (right-positive) against, on its
-- segment pa -> pb (the path's samples around the corner's projection): the
-- smaller of both ends' on the corner's side, nil when either end has none.
function M.cornerEdge(pa, pb, o)
  if not (type(pa) == "table" and type(pb) == "table" and finite(o)) then return nil end
  local ra, rb
  if o > 0 then
    ra, rb = pa.reR, pb.reR
  else
    ra, rb = pa.reL, pb.reL
  end
  if finite(ra) and finite(rb) then return min(ra, rb) end
  return nil
end

-- Whether a car corner o m off the raw route (right-positive) is over the
-- road's edge for the edge guard (5j-A): beyond the edge the room uses
-- (re: a surveyed kerb face beyond hw, line roomFloors' p.reL / p.reR; else
-- hw) + the bend's sweep the room does not reserve (l^2 |k| / 2 on the
-- bend's outside: k 1/m > 0 bends right, l m from the rear axle to the
-- corner along the car; at most GUARD_SWEEP_MAX) + GUARD_TOL.
function M.overEdge(o, hw, re, k, l)
  if not (finite(o) and finite(hw)) then return false end
  local edge = finite(re) and re > hw and re or hw
  local kk = finite(k) and k or 0
  local outside = (kk > 0 and o < 0) or (kk < 0 and o > 0)
  local sweep = outside and finite(l) and min(l * l * abs(kk) / 2, M.GUARD_SWEEP_MAX) or 0
  return abs(o) > edge + sweep + M.GUARD_TOL
end

-- The edge guard at sim time t: over = a corner of the car beyond the
-- road's half-width this frame. True when that makes GUARD_N separate
-- crossings (a crossing = a frame over after one not over) within GUARD_S.
function M.guardStep(run, t, over)
  local g = type(run) == "table" and run.guard
  if not g or not finite(t) then return false end
  local was = g.over
  g.over = over == true
  if not g.over or was then return false end
  local kept = {}
  for _, ti in ipairs(g.times) do if t - ti <= M.GUARD_S then kept[#kept + 1] = ti end end
  kept[#kept + 1] = t
  g.times = kept
  return #kept >= M.GUARD_N
end

-- The extra margins (left, right) of a sample of curvature k (1/m, > 0
-- bends right) on the outside of a bend of |k| >= kMin: extra m there, 0
-- elsewhere (line.bounds opts.extraAt while the limit search runs, 0.3.6
-- 8.3 decision 7: the search slides the car outwards). nearCorner (a
-- sample's cnr, fearless/path widthMarks, 0.4.3 5c-B): none within
-- CORNER_NEAR of a sharp corner, whose apex side the bend's outside is.
function M.outsideExtra(k, kMin, extra, nearCorner)
  if nearCorner == true then return 0, 0 end
  if not (finite(k) and finite(kMin) and finite(extra)) or abs(k) < kMin then return 0, 0 end
  if k > 0 then return extra, 0 end
  return 0, extra
end

return M
