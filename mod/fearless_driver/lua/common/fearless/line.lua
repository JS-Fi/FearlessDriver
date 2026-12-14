-- fearless/line: the corridor of the own driver's line (docs/v0.3.6-line-
-- plan.md 3.1, 10.6). Pure maths, no game globals; loaded with
-- require("fearless/line").
--
-- path.build's line choice (opts.bounds) moves the line within per-sample
-- bounds lo_i <= dev_i <= hi_i of its offset from the raw route (right-
-- positive). line.bounds(mode, car, opts) returns that bounds function:
--   full   - the whole road: +-(hwE - car.halfWidth - EDGE_MARGIN - track),
--            hwE = the road half-width narrowed by its sliding minimum over
--            +-NARROW_REACH (a junction node's large radius is the junction,
--            not a wider road) within the sample's leg (a corner's or a
--            junction's split is not crossed: each road keeps its own width,
--            BOUND_SLOPE tapers into a narrower one; 0.4.3 5c-B) and capped
--            at the lane-based half-width limit. A sample without a
--            given width (hwGiven false: a default or a neighbour's width)
--            gets CENTRE: no knowledge of the road, no cutting. The bounds
--            are never narrower than CENTRE (a narrow road drives as the
--            0.3.5 centre line) unless the road's own room is (M.room, 0.4.3
--            C1: the sample's hw - halfWidth - TRACK_LOW, a kerb record's
--            lateral where nearer; that room is then the floor, and on a
--            sample with a given width it is the bound's hard maximum after
--            every other term, 0.4.3 C2; it is kept as p.rmL, p.rmR), on the
--            inside of a tight bend they stop INNER_GAP short of the car's
--            edge reaching the bend's centre
--            (the linearised offset breaks down there), and they change by
--            at most BOUND_SLOPE along the road so the line gets no step.
--            Optional per side (0.3.6 subtask 8.3, the road edge check):
--            extra margins taken off before the CENTRE floor (opts.edgeExtra
--            for the whole window, opts.extraAt per sample) and caps from
--            fearless/edge (opts.sideLimit: a side that the edge probe has
--            not accepted as drivable gets CENTRE). Without them the bounds
--            are the 8.1/8.2 ones bit for bit.
--   centre - nil: the caller builds without bounds, the 0.3.5 centre line.
--   lane   - the own side of the road (docs/v0.4-traffic-plan.md 3.8, 10.6,
--            10.8; opts.rhd = left-hand traffic). Per sample with its lane
--            counts lf (own direction), lb (oncoming) and a given width:
--            two-way: from the divider (fearless/lanes divider on hwE) +
--            car.halfWidth + LANE_DIV_MARGIN to the full road's bound on
--            the driving side's edge (its margins, edge options and CENTRE
--            floor as in full); narrow two-way (no own lane, or the own
--            side narrower than that corridor needs: the car +
--            LANE_DIV_MARGIN + EDGE_MARGIN + the tracking allowance, the
--            0.4.2 play test's 5.2 m road whose corridor was closed and
--            not narrow; p.narrow = true): from LANE_NARROW_CROSS over the centre (+ halfWidth) to
--            that edge bound, its edge margin NARROW_EDGE_MARGIN in place
--            of EDGE_MARGIN (the edge probe's cap and the CENTRE floor
--            still apply); one-way or no lane counts: full, unless
--            opts.assumeTwoWay (an oncoming car proved the road two-way,
--            docs/v0.4.2-meet-plan.md 4.1): one lane each way, narrow when
--            the own side is narrower than the car + LANE_ASSUME_SPARE; no
--            given width: CENTRE about LANE_NOHW_SHIFT on the driving side.
--            The inside of a tight bend, opts.narrowHug (narrow samples:
--            the inner bound moved to LANE_MIN_W from the outer one, the
--            car at its edge for a narrow meeting) and the slope limit as
--            in full; a narrow sample whose corridor is then narrower than
--            LANE_MIN_W gets p.blocked = true (no room beside an oncoming
--            car); then opts.entry (the way into the lane, see applyEntry:
--            on the meeting's narrow samples it never loosens the inner
--            bound, it marks them blocked) and the floor: never narrower
--            than LANE_MIN_W (the solver always gets a corridor; vown
--            reads p.blocked). Without assumeTwoWay, narrowHug and narrow
--            samples the bounds are the 0.4.1 ones bit for bit.
--            opts.meet (a moving meeting on a narrow road over a probed
--            shoulder strip, docs/v0.4.2-meet-plan.md 8.1, 8.3; fearless/
--            meet): {inner (the own line's inner bound beside the oncoming
--            car, an offset: meet.inner), sA, sZ (the meeting's stretch, s
--            of these samples), shoulder (m beyond the narrowed road
--            half-width the shoulder may be used), candidate (true: the
--            build whose line is ground-probed: the inner bound PROBE_SHIFT
--            further out and the whole shoulder reach), shift (optional, m:
--            in place of meet.PROBE_SHIFT), strip (function(pts) -> the
--            accepted strip's lateral profile on pts {s, lat}, or nil: no
--            accepted strip), slack (m, default meet.SLACK)}. On its narrow
--            samples within [sA, sZ] the inner bound becomes at least inner
--            (p.meet; meet.raise) before the slope limit, so it tapers in
--            and out at BOUND_SLOPE; after it the narrow samples keep their
--            road bound in p.mroad, those narrower than LANE_MIN_W (by
--            the raised inner bound: the road's own corridor fits) get
--            p.mneed and are widened onto the shoulder (p.mwide) by the
--            candidate's reach or within the accepted strip, and a sample
--            still too narrow is p.blocked with its corridor LANE_MIN_W
--            wide at the outer bound (meet.widen; it takes over the narrow
--            samples' blocked marking). Then opts.entry and the floor as
--            above. Without opts.meet the bounds are unchanged bit for bit.
--            The road's own room (M.room with opts.kerbs, as the full
--            road's p.rmL, p.rmR) is every lane bound's hard limit (0.4.3
--            5d): after the margins (the edge's relief, the CENTRE floor),
--            the way in and the LANE_MIN_W floor (a pair beyond the room
--            collapses at its edge; a corridor that does not fit is the
--            room's, narrower than LANE_MIN_W). Two exceptions, a kerb face
--            still a limit in both: a sample meet.widen widened onto the
--            probed shoulder (p.mwide: the paved road is obstructed there),
--            and the way in's own previous line where the car is beyond the
--            room (a shoulder evasion's; it slides back with the way in, up to
--            sLane and on while it is still beyond the room). The limits are
--            slope-limited (BOUND_SLOPE) and kept as p.hlL, p.hlR for path's
--            anchor (5d review).
--            Where the bounds lie inside the room they are unchanged bit for
--            bit.
local M = {}

local LANES = require("fearless/lanes")
local MEET = require("fearless/meet")

local abs, min, max, huge, sqrt = math.abs, math.min, math.max, math.huge, math.sqrt

-- m: kept between the car's side and the road edge (the edge is the node
-- radius, which is not a surveyed kerb)
M.EDGE_MARGIN = 0.4
-- m: the half-width cap without lane counts and the minimum cap with them.
M.HW_MAX = 6
-- m: nominal width per counted lane and extra room per side of the road.
M.LANE_W = 3.6
M.LANE_EXTRA = 0.4
-- m: the largest cap, even where the map marks more lanes.
M.HW_MAX_LANES = 9
-- m: the reach of the half-width's sliding minimum on each side
M.NARROW_REACH = 15
-- sideways m per m along the road: the fastest a bound may widen (it
-- narrows as far ahead as it must: the passes run both ways)
M.BOUND_SLOPE = 1 / 15
-- m: the 0.3.5 corridor; the narrowest bound and the one without a width
-- (where the road's own room is narrower, that room: M.room)
M.CENTRE = 0.75
-- m: the tracking allowance of the road's own room (M.room, 0.4.3 C1): the
-- low-speed tracking (TRACK's measured 0.07-0.09 m), not the run's trackP95,
-- which fast slips push to 1 m and more (the 26.11. play test)
M.TRACK_LOW = 0.1
-- m: the most a surveyed kerb face beyond hw widens the road's room (M.room,
-- 0.4.3 5j-A: fearless/edge's outer survey reaches OUTER_REACH 1.0 beyond
-- the narrowed hw), and the most a flat shoulder beyond the room adds to the
-- passage cap's clearance (roomFloors' p.clL, p.clR)
M.OUTER_ROOM = 1.0
-- m kept between the body's outer edge and a surveyed kerb face beyond hw
-- beyond the tracking allowance in the full bounds (fearless/edge
-- FACE_MARGIN's, in EDGE_MARGIN's place: the face is surveyed)
M.OUTER_FACE_MARGIN = 0.1
-- m: the most a surveyed flat extent beyond hw widens the road's room (L3a,
-- docs/learning-plan.md 3 L3: fearless/edge's outer survey follows a flat
-- run out to hwE + EXT_MAX, outerLaterals xL, xR): a 2-lane road's real
-- asphalt under a 1-lane given width, a hard shoulder
M.EXT_MAX = 3.0
-- m taken off a flat extent before it is the room's edge: the extent is the
-- last flat point of a sampled run (fearless/edge OUTER_EXT_STEP 0.5), not
-- a located face; the faceCap's tracking and OUTER_FACE_MARGIN come on top
M.FLAT_PAD = 0.3
-- m a flat extent must widen the edge by before it counts: a run that ends
-- within the old reach (fearless/edge: flat to q = hwE + 0.3) is hw less
-- FLAT_PAD, and the bend's projection of a record along the road
-- (outerLaterals) moves it a few cm either way
M.FLAT_MIN_GAIN = 0.1
-- the tracking allowance (m) for how far the car's swept corners leave the
-- line: rows {v = up to m/s, k = up to |curvature| 1/m, m = margin}, the
-- first row that matches wins. From the tracking measurement (0.3.6
-- subtask 8.2, tests/lua/test_line_track.lua: the fake car on the line
-- through R 30-1000 m bends and an S bend, cap 0.5-1, mu 1 and 0.55, the
-- run's start included): with the slip-corrected pursuit and the tracking
-- correction (fearless/control) the largest swept offset per class of the
-- line's |k| was 0.09 / 0.09 / 0.07 / 0.08 m (|k| <= 0.002 / 0.005 / 0.012
-- / beyond; 8.1 without them: 0.28 / 0.32 / 0.38 / 0.49 m), + 0.05 m below
-- the floor TRACK_FLOOR 0.2 m (3.4) in every class: one row. Not split by
-- speed: the bounds are built before the speed profile (v unknown). The
-- run's own tracking can raise it (trackP95, bounds opts.trackMin), never
-- lower it.
M.TRACK_FLOOR = 0.2
M.TRACK = {
  {v = huge, k = huge, m = M.TRACK_FLOOR},
}
-- The run's tracking window (3.4): |lat_err| sampled every TRACK_SAMPLE_S
-- of driving on the full road's line over the last TRACK_WINDOW_S; its p95
-- once TRACK_P95_MIN samples are in.
M.TRACK_SAMPLE_S = 0.1
M.TRACK_WINDOW_S = 20
M.TRACK_P95_MIN = 20
-- s: a kept sample older than this (the window's own time, w.clock) no
-- longer counts in the p95 (0.4.12 game test 5.12., ge 630-709): skipped
-- slots push no sample out, so a return's 4 m samples froze the p95 at
-- 4.21 m through a 70 s stand and every standing-queue evasion around three
-- parked cars was "empty" (the cut gap's track 1.72 m; at TRACK_FLOOR it
-- fitted by 1.2 m). The extra second is slack for a long frame's slot
-- lagging the clock; with fewer than TRACK_P95_MIN fresh samples their
-- max (0.4.12 review 2), with none 0, as at a run's start (the floor)
M.TRACK_AGE_S = M.TRACK_WINDOW_S + 1
-- m/s: a sample planned at v takes the window's p95 of the samples taken at
-- speeds up to v + this (trackP95(w, v), 0.4.3 C2): lateral losses at 60
-- m/s do not narrow a 10 m/s corner (the roundabout's 1.09-1.18 m bounds of
-- the 26.11. play test), the losses measured at a speed still apply there
M.TRACK_V_BAND = 5
-- m: on the inside of a tight bend, the gap left between the car's inner
-- side and the bend's centre (R = 1 / |k| of the stage-1 line)
M.INNER_GAP = 1
-- The lane mode (0.4.0 10.3). m: kept between the car's side and the lanes'
-- divider (not an edge: no tracking allowance, that one is on the edge's
-- side)
M.LANE_DIV_MARGIN = 0.3
-- m: without a given width the CENTRE corridor moves this far to the
-- driving side
M.LANE_NOHW_SHIFT = 1.0
-- m: the lane's corridor is never narrower than this (about its middle):
-- the solver always gets one
M.LANE_MIN_W = 0.3
-- A narrow two-way road: the own side may reach this far (m) over the
-- centre (an own side of counted lanes is narrow when the lane corridor
-- does not fit on it: laneBounds; LANE_NARROW_SPARE is the assumed road's
-- part of LANE_ASSUME_SPARE)
M.LANE_NARROW_CROSS = 0.3
M.LANE_NARROW_SPARE = 0.4
-- m: a narrow two-way sample's driving-side edge margin (in place of
-- EDGE_MARGIN: the own edge nearer on a narrow meeting, docs/v0.4.2-meet-
-- plan.md 1)
M.NARROW_EDGE_MARGIN = 0.15
-- m: a road assumed two-way (opts.assumeTwoWay, one lane each way) is
-- narrow when its own side is narrower than the car + this: the room for
-- the divider's and the edge's margins beside LANE_NARROW_SPARE (a counted
-- road keeps the car + LANE_NARROW_SPARE)
M.LANE_ASSUME_SPARE = M.LANE_NARROW_SPARE + M.LANE_DIV_MARGIN + M.EDGE_MARGIN
-- The way into the lane (opts.entry): its bound slides at least BOUND_SLOPE
-- and at most LANE_SLOPE_MAX sideways per m (a 3 m lane change in 18 m),
-- and at speed v at most so steep that the change's curvature 2 slope^2 /
-- h (a half-cosine of height h) asks no more than LANE_ALAT m/s^2 (1:6 at
-- 25 m/s would ask 11.6 m/s^2: a slide, not a lane change; 1:6 holds up to
-- ~15 m/s, ~1:10 at 25 m/s for 3 m). The slide starts softly (0.4.1): its
-- offset grows as kappa x^2 / 2 beyond hold, kappa = LANE_ALAT / v^2, until
-- it reaches its slope, then linearly (see laneEntryLength). A linear slide
-- from hold put a corner into the bound right where the anchored line
-- ends: the least-curvature line rounds it within the band's LANE_MIN_W /
-- 2 of slack at |k| ~ 2.3 slope^2 whatever the shift (1:15: 0.01 1/m, 20
-- m/s^2 at 45 m/s), and the profile braked for it.
M.LANE_SLOPE_MAX = 1 / 6
M.LANE_ALAT = 4

local function finite(x)
  return type(x) == "number" and x == x and x > -huge and x < huge
end

-- The line's half-width cap for a sample's directed map lane counts.
function M.hwMax(p)
  local lf, lb = p.lf, p.lb
  if not (finite(lf) and finite(lb) and lf >= 0 and lb >= 0) then return M.HW_MAX end
  return min(max((lf + lb) * M.LANE_W / 2 + M.LANE_EXTRA, M.HW_MAX), M.HW_MAX_LANES)
end

-- Divider on the capped width. On an asymmetric road with more own lanes,
-- keep the previous divider if widening would move it toward oncoming traffic.
function M.divider(lf, lb, hw, rhd)
  if finite(lf) and finite(lb) and lf > lb then hw = min(hw, M.HW_MAX) end
  return LANES.divider(lf, lb, hw, rhd)
end

-- A sample's place on the raw route's s (path's p.sr where the window has
-- corner arcs, Codex review M4 of 0.4.7: the arc's p.s is shorter), else
-- p.s: the meeting zone, the meeting's stretch and the way in are given on
-- the raw route's s.
local function rawS(p) return finite(p.sr) and p.sr or p.s end

-- The tracking allowance at speed v (m/s) and curvature k (1/m). v nil =
-- unknown: the largest of the rows that would win for some speed (a row
-- that matches k but whose speeds an earlier match already covers never
-- wins, so a gentle bend does not take a tight bend's row).
function M.track(v, k)
  local ak, best, covered = abs(k or 0), nil, -huge
  for _, row in ipairs(M.TRACK) do
    if ak <= row.k then
      if finite(v) then
        if v <= row.v then return row.m end
      elseif row.v > covered then
        best, covered = max(best or row.m, row.m), row.v
        if covered >= huge then break end
      end
    end
  end
  return best or 0
end

-- The sliding minimum of hw over +-reach (m of s) around every sample,
-- within the sample's own leg (0.4.3 5c-B: p.leg, fearless/path widthMarks:
-- a corner's or a junction's split is not crossed, each road keeps its own
-- width; p.hwN in place of hw where a split node's width is not the road's).
-- Unmarked samples (no corner, no junction) as before, bit for bit.
-- Exported (M.narrowed) for fearless/edge, whose probe puts the edge point
-- at the same hwE the bounds use.
local function narrowed(pts, reach)
  local n, out = #pts, {}
  for i = 1, n do
    local p = pts[i]
    local s, w, g = p.s, p.hwN or p.hw, p.leg
    local j = i - 1
    while j >= 1 and s - pts[j].s <= reach and pts[j].leg == g do w = min(w, pts[j].hwN or pts[j].hw) j = j - 1 end
    j = i + 1
    while j <= n and pts[j].s - s <= reach and pts[j].leg == g do w = min(w, pts[j].hwN or pts[j].hw) j = j + 1 end
    out[i] = w
  end
  return out
end

-- The bound magnitudes b may grow by at most slope per m of s, both ways.
-- A flat extent fully proven at i need not taper back into a bound that
-- was unwidened solely because its reach crossed the back of the window.
-- (steep: a swerve's samples, q140a, between two of them the bound moves at MEET.SWERVE_SLOPE)
local function limitSlope(pts, b, slope, shortBack, flatKey, steep)
  local fast = steep and MEET.SWERVE_SLOPE
  for i = 2, #pts do
    if not (shortBack and shortBack[i - 1] and pts[i][flatKey]) then
      local sl = fast and pts[i].swerve and pts[i - 1].swerve and max(slope, fast) or slope
      b[i] = min(b[i], b[i - 1] + sl * (pts[i].s - pts[i - 1].s))
    end
  end
  for i = #pts - 1, 1, -1 do
    local sl = fast and pts[i].swerve and pts[i + 1].swerve and max(slope, fast) or slope
    b[i] = min(b[i], b[i + 1] + sl * (pts[i + 1].s - pts[i].s))
  end
end

M.narrowed = narrowed

-- The road's own room (m) on each side of sample p (0.4.3 C1, the narrow
-- kerbed street of the 26.11. play test): how far the car's centre may
-- leave the raw route before its side, TRACK_LOW of tracking included,
-- reaches the road's edge: max(0, edge - halfWidth - TRACK_LOW). The edge is
-- the sample's own hw (not the narrowed hwE: a junction's wide node keeps
-- its width), or a kerb record's lateral where it is nearer (kL, kR:
-- magnitudes from the raw route, optional; a kerb is surveyed, so no
-- EDGE_MARGIN). oL, oR (optional, 0.4.3 5j-A): a kerb face found by the
-- outer survey (fearless/edge outerLaterals): nearer than the edge it binds
-- as a kerb; beyond hw (and no nearer kerb) it widens the edge to the face,
-- at most hw + OUTER_ROOM (a kerb borders the carriageway: a roundabout's
-- ring). xL, xR (optional, L3a): a flat extent surveyed beyond hw
-- (outerLaterals' continuous flat run, no kerb face on the side): with no
-- nearer kerb it widens the edge to min(x - FLAT_PAD, hw + EXT_MAX) as a
-- kerb face does (a single flat shoulder record still never widens).
-- Returns left, right, the widened edges (left, right; nil where the side
-- was not widened), the rooms without the flat extents (left, right) and
-- the rooms before the clamp to 0 (left, right: negative where the edge or
-- a kerb lies nearer than the car's half-width and TRACK_LOW), or nil
-- without a given width.
local function roomEdge(hw, k, o, x)
  local e = hw
  if finite(k) and k < e then e = k end
  if finite(o) then
    if o < e then return o, false end
    if e == hw and o > hw then return min(o, hw + M.OUTER_ROOM), true end
  elseif finite(x) and e == hw then
    local f = min(x - M.FLAT_PAD, hw + M.EXT_MAX)
    if f > hw + M.FLAT_MIN_GAIN then return f, true, true end
  end
  return e, false
end

function M.room(p, halfWidth, kL, kR, oL, oR, xL, xR)
  if not (type(p) == "table" and p.hwGiven and finite(p.hw) and finite(halfWidth)) then return nil end
  local eL, wL, fL = roomEdge(p.hw, kL, oL, xL)
  local eR, wR, fR = roomEdge(p.hw, kR, oR, xR)
  local uL, uR = eL - halfWidth - M.TRACK_LOW, eR - halfWidth - M.TRACK_LOW
  local rL, rR = max(0, uL), max(0, uR)
  -- (a side widened by its flat extent: its room without it, the hw's)
  local rL0 = fL and max(0, p.hw - halfWidth - M.TRACK_LOW) or rL
  local rR0 = fR and max(0, p.hw - halfWidth - M.TRACK_LOW) or rR
  return rL, rR, wL and eL or nil, wR and eR or nil, rL0, rR0, uL, uR
end

-- t[i] of an optional table t
local function at(t, i)
  return type(t) == "table" and t[i] or nil
end

-- A side's passage clearance (0.4.3 5j-A): room r (m, M.room's) on a side
-- with no nearer kerb k and not widened by a kerb (widened), a flat
-- shoulder surveyed to lateral f: min(f - halfWidth - TRACK_LOW, r +
-- OUTER_ROOM) where that is more than r, else nil (the room itself).
local function clearOf(p, r, halfWidth, k, widened, f)
  if not (r and finite(f)) or widened or (finite(k) and k < p.hw) then return nil end
  local c = min(f - halfWidth - M.TRACK_LOW, r + M.OUTER_ROOM)
  return c > r and c or nil
end

-- The room of sample i (M.room with the kerb tables kL, kR, optional) as
-- the floor of its bounds: on a side whose room is narrower than CENTRE
-- the room, else CENTRE. A sample with a given width keeps its rooms as
-- p.rmL, p.rmR (the line's room; the passage cap's clearance where no
-- p.clL, p.clR, fearless_vown); the others get nil. ou (optional, 0.4.3
-- 5j-A: fearless/edge outerLaterals' {kL, kR, fL, fR}): the outer survey's
-- kerb faces into the room (M.room's oL, oR; a widened side's edge kept as
-- p.reL, p.reR for the edge guard) and its flat shoulders into the passage
-- cap's clearance p.clL, p.clR (clearOf; nil = the room). Without ou the
-- rooms are today's bit for bit.
local function roomFloors(p, i, halfWidth, kL, kR, ou)
  local kl, kr = kL and kL[i], kR and kR[i]
  local rL, rR, wL, wR, rL0, rR0 = M.room(p, halfWidth, kl, kr, ou and at(ou.kL, i), ou and at(ou.kR, i),
    ou and at(ou.xL, i), ou and at(ou.xR, i))
  p.rmL, p.rmR, p.reL, p.reR, p.clL, p.clR = rL, rR, wL, wR, nil, nil
  -- (L3a: a side widened by its flat extent keeps its room without it,
  -- fearless_vown's widen log; nil elsewhere)
  p.rmL0 = rL0 ~= rL and rL0 or nil
  p.rmR0 = rR0 ~= rR and rR0 or nil
  if not rL then return M.CENTRE, M.CENTRE end
  if ou then
    p.clL = clearOf(p, rL, halfWidth, kl, wL, at(ou.fL, i))
    p.clR = clearOf(p, rR, halfWidth, kr, wR, at(ou.fR, i))
  end
  return min(rL, M.CENTRE), min(rR, M.CENTRE)
end

-- The passage clearances along the road (0.4.3 5j-A): p.clL, p.clR widen by
-- at most BOUND_SLOPE per m of s (at[i].s), as the bounds do, so a shoulder
-- seen on some samples gives the cap no saw; a clearance no wider than the
-- room then is none (nil). Untouched where no sample has one.
local CLEAR_KEYS = {{"clL", "rmL"}, {"clR", "rmR"}}
local function clearSlope(at_, pts)
  local any = false
  for i = 1, #pts do
    if pts[i].clL or pts[i].clR then
      any = true
      break
    end
  end
  if not any then return end
  for _, key in ipairs(CLEAR_KEYS) do
    local c = {}
    for i = 1, #pts do c[i] = pts[i][key[1]] or pts[i][key[2]] or huge end
    limitSlope(at_, c, M.BOUND_SLOPE)
    for i = 1, #pts do
      local r = pts[i][key[2]]
      pts[i][key[1]] = r and c[i] > r and c[i] or nil
    end
  end
end

-- The edge margin a side gets back (sideMags' rlf, 0.4.3 5j-A) where a
-- surveyed kerb face beyond hw widened its room to edge re: the bound's
-- edge term hwC - EDGE_MARGIN becomes re - OUTER_FACE_MARGIN
-- (never less); nil without re.
local function giveBack(re, hwC)
  if not (finite(re) and finite(hwC)) then return nil end
  return max(0, (re - M.OUTER_FACE_MARGIN) - (hwC - M.EDGE_MARGIN))
end

-- The bound's most on a side widened to the kerb face re beyond hw (m, a
-- magnitude; tracking allowance t): the body max(TRACK_LOW, t) +
-- OUTER_FACE_MARGIN inside the face (0.4.3 5j-A review), never less than
-- hw's own room (a face just beyond hw is no narrower than hw).
local function faceCap(re, hw, halfWidth, t)
  return max(re - halfWidth - t - M.OUTER_FACE_MARGIN, hw - halfWidth - M.TRACK_LOW, 0)
end

-- The kerb laterals (opts.kerbs: function(pts) -> left, right tables of
-- magnitudes, nil entries = none; and optionally the outer survey's
-- {kL, kR, fL, fR}, fearless/edge outerLaterals, 0.4.3 5j-A), or nil: a
-- failing kerbs gives none.
local function kerbsOf(pts, kerbs)
  if not kerbs then return nil, nil, nil end
  local okCall, l, r, o = pcall(kerbs, pts)
  if not okCall then return nil, nil, nil end
  return type(l) == "table" and l or nil, type(r) == "table" and r or nil, type(o) == "table" and o or nil
end

-- The kerb laterals k (kerbsOf's left or right, may be nil) with the outer
-- survey's o (its kL or kR) merged where o lies inside the sample's hw and
-- nearer than k (a face beyond hw widens, M.room's oL / oR, not merged).
local function innerKerbs(pts, k, o)
  if type(o) ~= "table" then return k end
  local out = {}
  for i = 1, #pts do
    local a, b, hw = k and k[i], o[i], pts[i].hw
    if finite(b) and finite(hw) and b < hw and not (finite(a) and a <= b) then a = b end
    out[i] = a
  end
  return out
end

-- A side's extra margin (m): a finite value >= 0, anything else 0.
local function extraOf(x)
  if finite(x) and x > 0 then return x end
  return 0
end

-- The edge probe's per-sample caps (ex.sideLimit), or nil: a failing or
-- malformed sideLimit caps nothing it did not return.
local function sideLimits(pts, hwE, ex)
  local limL, limR = nil, nil
  if ex and ex.sideLimit then
    local okCall, l, r = pcall(ex.sideLimit, pts, hwE)
    if okCall then
      limL = type(l) == "table" and l or nil
      limR = type(r) == "table" and r or nil
    end
  end
  return limL, limR
end

-- The tracking allowance (m) at planned speed v (nil = unknown) and
-- curvature k: TRACK's row, never below the run's measured tracking
-- trackMin (m, or function(v) -> m: the run's p95 at that speed, bounds
-- opts.trackAt).
function M.trackAllowance(v, k, trackMin)
  local t = trackMin
  if type(t) == "function" then t = t(v) end
  return max(M.track(v, k), finite(t) and t or 0)
end

-- The full road's bound magnitudes of sample p (i: its index, hwL, hwR: its
-- capped half-width on each side) left and right, before the inside of a
-- bend and the slope limit (see fullBounds). rlfL, rlfR (m, optional): a side's
-- edge margin given back (a narrow lane sample's NARROW_EDGE_MARGIN in
-- place of EDGE_MARGIN), before the floor and the edge probe's cap.
-- floL, floR (m, optional): the floor in place of CENTRE (the full road's
-- roomFloors: never wider than the road's own room).
local function sideMags(p, i, hwL, hwR, halfWidth, speedAt, trackMin, ex, limL, limR, rlfL, rlfR, floL, floR)
  local fL, fR = floL or M.CENTRE, floR or M.CENTRE
  local magL, magR = fL, fR
  if p.hwGiven and finite(hwL) and finite(hwR) then
    local v = speedAt and speedAt(p) or nil
    local tk = M.trackAllowance(v, p.k, trackMin)
    -- (the terms kept on the sample for the log, 0.4.6: vown's narrow_stop
    -- made event; bhe the narrowed half-width, btk the tracking allowance,
    -- bexL / bexR the extra margins, bcpL / bcpR the edge probe's caps)
    p.bhe, p.btk, p.bexL, p.bexR, p.bcpL, p.bcpR = max(hwL, hwR), tk, nil, nil, nil, nil
    local bL = hwL - halfWidth - M.EDGE_MARGIN - tk + (rlfL or 0)
    local bR = hwR - halfWidth - M.EDGE_MARGIN - tk + (rlfR or 0)
    if ex then
      -- the extra margins come off before the CENTRE floor; the edge
      -- probe's cap (a magnitude) after it, floored again: the bounds
      -- are never narrower than CENTRE
      local eL, eR = ex.exL, ex.exR
      if ex.extraAt then
        local okCall, al, ar = pcall(ex.extraAt, p, i)
        if okCall then eL, eR = eL + extraOf(al), eR + extraOf(ar) end
      end
      magL, magR = max(bL - eL, fL), max(bR - eR, fR)
      local cl, cr = limL and limL[i], limR and limR[i]
      p.bexL, p.bexR = eL, eR
      p.bcpL, p.bcpR = finite(cl) and cl or nil, finite(cr) and cr or nil
      if finite(cl) then magL = max(min(magL, cl), fL) end
      if finite(cr) then magR = max(min(magR, cr), fR) end
    else
      magL, magR = max(bL, fL), max(bR, fR)
    end
  end
  return magL, magR
end

-- The full-road bounds of path samples (s, hw, hwGiven, k of the stage-1
-- line): lo, hi (see the header), also stored on the samples as blo, bhi.
-- halfWidth: the car's (m); speedAt(p): the planned speed at a sample for
-- the tracking allowance (nil = unknown); trackMin: the run's measured
-- tracking (m, 0 = none), the allowance's floor. ex: the edge options
-- {exL, exR (m, the whole window), extraAt (function(p, i) -> left, right
-- m, or nil), sideLimit (function(pts, hwE) -> left, right tables, or
-- nil)}, or nil. kerbs: opts.kerbs (see M.bounds) or nil. The CENTRE floor
-- is never wider than the road's own room (roomFloors, 0.4.3 C1).
local function fullBounds(pts, halfWidth, speedAt, trackMin, ex, kerbs, rhd)
  local n = #pts
  local hwE = narrowed(pts, M.NARROW_REACH)
  local left, right = {}, {}
  local limL, limR = sideLimits(pts, hwE, ex)
  local kL, kR, ou = kerbsOf(pts, kerbs)
  for i = 1, n do
    local p = pts[i]
    local fL, fR = roomFloors(p, i, halfWidth, kL, kR, ou)
    -- a kerb face beyond hw (5j-A): the bound's edge term at the face
    local hwC = finite(hwE[i]) and min(hwE[i], M.hwMax(p)) or nil
    local hwL, hwR, reL, reR = hwC, hwC, p.reL, p.reR
    if rhd ~= nil and finite(p.lb) and p.lb > 0 and hwC and hwC > M.HW_MAX then
      if rhd then hwR, reR = M.HW_MAX, nil else hwL, reL = M.HW_MAX, nil end
    end
    left[i], right[i] = sideMags(p, i, hwL, hwR, halfWidth, speedAt, trackMin, ex, limL, limR,
      giveBack(reL, hwL), giveBack(reR, hwR), fL, fR)
    -- the inside of a tight bend (k > 0 bends right: the inside is +)
    local k = finite(p.k) and p.k or 0
    if k ~= 0 then
      local inner = max(1 / abs(k) - halfWidth - M.INNER_GAP, M.CENTRE)
      if k > 0 then right[i] = min(right[i], inner) else left[i] = min(left[i], inner) end
    end
    -- the road's own room is the bound's hard maximum (0.4.3 C2): after
    -- every other term, so a margin, a cap or a floor never puts the car's
    -- side over a kerb (hw 2.4, a kerb at 1.4: base 0.75, room 0.25)
    if p.rmL then left[i] = min(left[i], p.rmL) end
    if p.rmR then right[i] = min(right[i], p.rmR) end
    -- a side widened to a kerb face beyond hw (5j-A): no floor brings the
    -- body nearer the face than the tracking allowance + OUTER_FACE_MARGIN
    if p.reL or p.reR then
      local t = max(M.TRACK_LOW, M.trackAllowance(speedAt and speedAt(p) or nil, p.k, trackMin))
      if p.reL then left[i] = min(left[i], faceCap(p.reL, p.hw, halfWidth, t)) end
      if p.reR then right[i] = min(right[i], faceCap(p.reR, p.hw, halfWidth, t)) end
      -- (fix round A 3: a side widened by its flat extent keeps its hard
      -- room, path's anchor's limit, within the same cap: a line held from
      -- an earlier, wider build never lies beyond the body's tracking room)
      if p.rmL0 and p.reL then p.rmL = min(p.rmL, max(p.rmL0, faceCap(p.reL, p.hw, halfWidth, t))) end
      if p.rmR0 and p.reR then p.rmR = min(p.rmR, max(p.rmR0, faceCap(p.reR, p.hw, halfWidth, t))) end
    end
  end
  limitSlope(pts, left, M.BOUND_SLOPE, ou and ou.backL, "rmL0")
  limitSlope(pts, right, M.BOUND_SLOPE, ou and ou.backR, "rmR0")
  clearSlope(pts, pts)
  local lo, hi = {}, {}
  for i = 1, n do
    lo[i], hi[i] = -left[i], right[i]
    -- kept on the samples for the log (the path keeps them: blo, bhi)
    pts[i].blo, pts[i].bhi = lo[i], hi[i]
  end
  return lo, hi
end

-- (q115) One lane of a one-way carriageway (opts.lane = {i (fearless/lanepick's
-- lane from the left, the outer shoulder n + 1, left-hand traffic 0), n (the
-- lanes at the car), d (its centre there)}): a sample's lanes are its map
-- width / lf each. LANE_KEEP: the line's room each side of the lane's centre.
M.LANE_KEEP = 0.25
M.LANE_SPARE = 0.5 -- m: a lane narrower than the car and this is none
M.SH_EDGE = 0.5    -- m: the body to the paved shoulder's edge
M.SH_OUT = 0.8     -- m: ... and at most this far outside the map's width

-- The lanes of sample p and their width, or nil (not a known one-way road with two lanes the car fits in).
function M.laneWidth(p, halfWidth)
  local lf = p.lf
  if not (finite(lf) and lf >= 2 and p.lb == 0 and finite(p.hw) and p.hw > 0) then return nil end
  local w = 2 * p.hw / lf
  if w < 2 * halfWidth + M.LANE_SPARE then return nil end
  return lf, w
end

-- The centre (right +) of the car on p's paved outer shoulder (p.wr; left-hand traffic p.wl, q113), or nil: no
-- room beside a car in the outer lane. Never the median's side.
function M.shoulderC(p, halfWidth, rhd)
  local lf, w = M.laneWidth(p, halfWidth)
  local x = p.wr
  if rhd then x = p.wl end
  if not (lf and finite(x)) then return nil end
  local c = min(x - M.SH_EDGE - halfWidth, p.hw + halfWidth + M.SH_OUT)
  if c < p.hw - w / 2 + 2 * halfWidth + M.LANE_SPARE then return nil end
  return rhd and -c or c
end

-- The lane's centre on sample p (on the shoulder also its edge), or nil (the whole road); ln = opts.lane, st: {i, n, c} carried along the
-- samples: where the lane count changes the lane nearest the last one goes on.
local function laneCentre(p, halfWidth, rhd, ln, st)
  local lf, w = M.laneWidth(p, halfWidth)
  if not lf then return nil end
  local outer = rhd and 1 or lf
  if ln.i == (rhd and 0 or ln.n + 1) then
    local c = M.shoulderC(p, halfWidth, rhd)
    local x = p.wr
    if rhd then x = p.wl end
    if c then st.sh, st.shX = c, x end
    -- (ln.open: beyond the extents' range it goes on as it was)
    if c or (ln.open and x == nil and st.sh) then return st.sh, st.shX end
    return (outer - (lf + 1) / 2) * w
  end
  if st.n ~= lf then
    local best, bd = 1, huge
    for i = 1, lf do
      local e = abs((i - (lf + 1) / 2) * w - st.c)
      if e < bd - 1e-6 then best, bd = i, e end
    end
    st.i, st.n = best, lf
  end
  st.c = (st.i - (lf + 1) / 2) * w
  return st.c
end

-- Every sample's laneCentre: c, sh (the shoulder's edge). A lane count's change moves the centres by a step:
-- averaged over LANE_EVEN_T s at v both ways, twice (the line moves over like in a change, a single lane's
-- centre 0 counted in). Not the shoulder: it ends where it ends.
M.LANE_EVEN_T = 0.5
local function laneCentres(pts, halfWidth, rhd, ln, v, sCar)
  local n = #pts
  local c, sh, x, step = {}, {}, {}, false
  if n == 0 then return c, sh end
  -- (the lane count's walk starts at the car: forwards from its sample, backwards behind it, not at the window's first one)
  local iC = 1
  if finite(sCar) then
    iC = n
    for i = 1, n do
      if rawS(pts[i]) >= sCar then iC = i break end
    end
  end
  local function walk(from, to, dir)
    local st = {i = ln.i, n = ln.n, c = ln.d}
    for i = from, to, dir do
      local p = pts[i]
      c[i], sh[i] = laneCentre(p, halfWidth, rhd, ln, st)
      x[i] = c[i] or (p.lf == 1 and p.lb == 0 and 0) or x[i - dir] or st.c
    end
  end
  walk(iC, n, 1)
  walk(iC - 1, 1, -1)
  for i = 2, n do step = step or abs(x[i] - x[i - 1]) > 0.1 end
  for _ = 1, step and not next(sh) and 2 or 0 do
    local y, lo, hi, sum, R = {}, 1, 0, 0, M.LANE_EVEN_T * max(v or 0, 5)
    for i, p in ipairs(pts) do
      while hi < n and pts[hi + 1].s <= p.s + R do hi = hi + 1 sum = sum + x[hi] end
      while pts[lo].s < p.s - R do sum = sum - x[lo] lo = lo + 1 end
      y[i] = sum / (hi - lo + 1)
    end
    x = y
  end
  for i in pairs(c) do c[i] = sh[i] and c[i] or x[i] end
  return c, sh
end

-- The steepest slope (m sideways per m) of the way into the lane for a
-- shift of h m at v m/s (see LANE_SLOPE_MAX, LANE_ALAT); v nil or <= 0: the
-- cap.
function M.laneSlope(h, v)
  local cap = M.LANE_SLOPE_MAX
  if finite(h) and h > 0 and finite(v) and v > 0 then
    cap = min(cap, sqrt(M.LANE_ALAT * h / (2 * v * v)))
  end
  return max(cap, M.BOUND_SLOPE)
end

-- The soft start's curvature (1/m) at v m/s (see LANE_ALAT), nil without
-- a speed (the slide is linear from hold).
local function softK(v)
  if finite(v) and v > 0 then return M.LANE_ALAT / (v * v) end
  return nil
end

-- The length (m beyond hold) of the slide into the lane for a shift of h m
-- at v m/s and the slope (default laneSlope(h, v)): the soft start up to
-- that slope (or up to h, whichever comes first), then linear.
function M.laneEntryLength(h, v, slope)
  if not (finite(h) and h > 0) then return 0 end
  slope = finite(slope) and slope > 0 and slope or M.laneSlope(h, v)
  local kap = softK(v)
  if not kap then return h / slope end
  local x1 = slope / kap
  local r1 = 0.5 * slope * x1
  if h <= r1 then return sqrt(2 * h / kap) end
  return x1 + (h - r1) / slope
end

-- The least slope whose slide (laneEntryLength) shifts h within L m at v
-- m/s: huge when not even the soft start alone makes it.
local function entryNeed(h, L, v)
  if h <= 0 then return 0 end
  if not (L > 1e-6) then return huge end
  local kap = softK(v)
  if not kap then return h / L end
  -- the soft start alone reaches h at sqrt(2 h / kappa)
  local kl = kap * L
  local disc = kl * kl - 2 * kap * h
  -- a rounding's worth below 0 is the soft start reaching h just at L
  if disc < 0 then
    if disc < -1e-9 * kl * kl then return huge end
    disc = 0
  end
  -- slope / (2 kappa) + h / slope = L, the smaller root kappa L - sqrt(disc)
  -- in the form without the cancellation of nearly equal terms
  return 2 * kap * h / (kl + sqrt(disc))
end

-- The way into the lane (decision 3 of 10.3): entry = {sCar (the car's s on
-- these samples), s (the deadline: the lane reached here), v (m/s), hold (s
-- up to which the previous line is kept, the anchor's end; default sCar),
-- d0 (the car's offset, m), prev (function(s) -> the previous line's offset
-- or nil)}. Up to hold the bounds widen to contain the previous line (d0
-- where it has none) +- LANE_MIN_W / 2; beyond it that widening slides into
-- the lane (laneEntryLength: softly, then at the slope) by the deadline,
-- the slope clamped to [BOUND_SLOPE, laneSlope(h, v)]. Writes entry.h (the
-- shift needed at hold, m; into a closed corridor's LANE_MIN_W floor), entry.slope, entry.sLane (where the lane is
-- reached) and entry.late (the deadline needs a steeper slope than
-- laneSlope allows: the caller slows down). Widens only: the lane's bounds
-- stay explicit beyond sLane. On a narrow sample beyond hold and beyond
-- meetS (the meeting's stretch; default the deadline) it never loosens
-- the inner bound (lo; rhd: hi, the oncoming car's side): a slide that
-- would marks the sample blocked instead (docs/v0.4.2-meet-plan.md 8.7).
-- Returns outL, outR: per sample the magnitudes the previous line itself
-- (the band's middle up to hold, then sliding in with it) reaches left and
-- right, so the road's room is passed only by a car that is beyond it (a
-- shoulder evasion's line, 0.4.3 5d), never by the band's LANE_MIN_W / 2.
local function applyEntry(pts, lo, hi, e, rhd, oneWay)
  local n = #pts
  local sCar = finite(e.sCar) and e.sCar or pts[1].s
  local hold = finite(e.hold) and max(e.hold, sCar) or sCar
  local deadline = finite(e.s) and max(e.s, hold) or hold
  local prev = type(e.prev) == "function" and e.prev or nil
  local d0 = finite(e.d0) and e.d0 or 0
  local function prevAt(s)
    if prev then
      local ok, d = pcall(prev, s)
      if ok and finite(d) then return d end
    end
    return d0
  end
  local dStart = prevAt(hold)
  local iE = n
  for i = 1, n do
    if rawS(pts[i]) >= deadline then iE = i break end
  end
  local w = M.LANE_MIN_W / 2
  -- the band dStart +- w must reach the lane's corridor: a closed one (its
  -- bounds crossed) as the floor gives it, LANE_MIN_W about its middle (the
  -- crossed bounds kept h at ~0.3 m with the car in the floor: vown's
  -- laneEntry never ended, the 0.4.2 play test's lane_slow late at 3 m/s)
  local loE, hiE = lo[iE], hi[iE]
  if hiE - loE < 2 * w then
    local c = (loE + hiE) / 2
    loE, hiE = c - w, c + w
  end
  local h = max(0, loE - (dStart - w), (dStart + w) - hiE)
  local cap = M.laneSlope(h, e.v)
  local need = entryNeed(h, deadline - hold, e.v)
  local slope = max(M.BOUND_SLOPE, min(need, cap))
  e.h, e.slope, e.late = h, slope, need > cap * (1 + 1e-6)
  e.sLane = hold + M.laneEntryLength(h, e.v, slope)
  -- (q115) a lane change (entry.change(h) -> its length, m): the whole move, its end as soft as its start
  local len = type(e.change) == "function" and e.change(h) or nil
  if len then e.late, e.sLane = false, hold + len end
  local kap = softK(e.v)
  local x1 = kap and slope / kap or 0
  local firm = max(hold, finite(e.meetS) and e.meetS or deadline)
  local outL, outR = {}, {}
  for i = 1, n do
    local p = pts[i]
    local s = rawS(p)
    local a, b
    if len and (e.cont or h > M.LANE_MIN_W) and s <= e.sLane then p.chg = true end -- (fearless/speed CHANGE_SHARE)
    if s <= hold then
      local c = prevAt(s)
      a, b = c - w, c + w
    else
      local x = s - hold
      local r = x <= x1 and 0.5 * kap * x * x or slope * (x - 0.5 * x1)
      if len then
        local y = len > 0 and min(x / len, 1) or 1
        r = h * (y < 0.5 and 2 * y * y or 1 - 2 * (1 - y) * (1 - y)) + max(0, x - len) * slope
      end
      a, b = dStart - w + r, dStart + w - r
    end
    if oneWay and finite(p.lb) and p.lb > 0 then
      -- (q115, a lane of a one-way road) the new samples are two-way: the old line is not kept on the oncoming side
      if rhd then b = min(b, hi[i]) else a = max(a, lo[i]) end
    end
    if p.narrow and s > firm then
      -- the meeting's stretch: the inner bound holds
      if rhd then
        if b > hi[i] + 1e-6 then p.blocked, p.blockEntry = true, true end
        b = hi[i]
      else
        if a < lo[i] - 1e-6 then p.blocked, p.blockEntry = true, true end
        a = lo[i]
      end
    end
    outL[i], outR[i] = -(a + w), b - w
    if a < lo[i] then lo[i] = a end
    if b > hi[i] then hi[i] = b end
  end
  return outL, outR
end

-- A lane bound pair lo, hi within the magnitudes mL (left), mR (right; nil
-- = no limit): each bound clamped into [-mL, mR], so a pair that lies beyond
-- them collapses at their edge (0.4.3 5d). Inside them the values are
-- returned as they are, bit for bit.
local function clampIn(lo, hi, mL, mR)
  local a, b = mL and -mL or -huge, mR or huge
  return min(max(lo, a), b), max(min(hi, b), a)
end


-- The kerb faces' own limits (m, magnitudes) of the kerb laterals kL, kR
-- (kerbsOf; nil entries = no kerb): a kerb face less the car's half-width
-- and TRACK_LOW, as in M.room but without the hw. The probed shoulder
-- meeting (meet.widen's widened samples, p.mwide) may pass the hw's room,
-- never a kerb face (0.4.3 5d).
local function kerbLimits(n, halfWidth, kL, kR)
  local mL, mR = {}, {}
  for i = 1, n do
    local a, b = kL and kL[i], kR and kR[i]
    mL[i] = finite(a) and max(0, a - halfWidth - M.TRACK_LOW) or nil
    mR[i] = finite(b) and max(0, b - halfWidth - M.TRACK_LOW) or nil
  end
  return mL, mR
end

-- Per sample i the lane bounds' hard limits (magnitudes, huge = none) left
-- and right (0.4.3 5d review): the road's own room (rmL, rmR), or the kerb
-- faces' limits (kmL, kmR) on a sample without a given width, limited to
-- BOUND_SLOPE both ways (a kerb ahead narrows the bound gradually before
-- it, never by a jump at the limit's first sample); on the side a meeting
-- widened onto the probed shoulder (p.mwide) its outer bound mo[i] instead,
-- as meet.widen made it (its stretch's edges: the raised inner bound, slope
-- limited, leaves the road's corridor LANE_MIN_W wide there). The way in's
-- previous line (outL, outR, applyEntry) widens a side only where the car
-- itself (entry.d0 at entry.sCar) is beyond that side's room and only up to
-- entry.sLane (and on while the slide is still beyond the cap: it comes down
-- at its slope, never by a step), never on a widened side's shoulder (its
-- outer bound is the meeting's own); a kerb face (slope-limited) caps all of
-- them.
local function laneLimits(pts, rmL, rmR, kmL, kmR, mo, rhd, entry, outL, outR)
  local n = #pts
  local capL, capR, kL, kR = {}, {}, {}, {}
  for i = 1, n do
    local a, b = rmL[i] or kmL[i], rmR[i] or kmR[i]
    capL[i], capR[i] = a or huge, b or huge
    kL[i], kR[i] = kmL[i] or huge, kmR[i] or huge
  end
  limitSlope(pts, capL, M.BOUND_SLOPE)
  limitSlope(pts, capR, M.BOUND_SLOPE)
  limitSlope(pts, kL, M.BOUND_SLOPE)
  limitSlope(pts, kR, M.BOUND_SLOPE)
  for i = 1, n do
    if pts[i].mwide and mo[i] then
      if rhd then capL[i] = mo[i] else capR[i] = mo[i] end
    end
  end
  local beyondL, beyondR, sLane = false, false, nil
  if outL then
    local sCar = finite(entry.sCar) and entry.sCar or pts[1].s
    local d0 = finite(entry.d0) and entry.d0 or 0
    local iC = n
    for i = 1, n do
      if rawS(pts[i]) >= sCar then iC = i break end
    end
    -- (the room at the first sample from the car on, by design: a car
    -- beyond the room it enters there needs the way in, else the line jumps)
    local rL, rR = rmL[iC] or kmL[iC], rmR[iC] or kmR[iC]
    beyondL = rL ~= nil and -d0 > rL + 1e-9
    beyondR = rR ~= nil and d0 > rR + 1e-9
    sLane = finite(entry.sLane) and entry.sLane or -huge
  end
  local inL, inR = beyondL, beyondR
  for i = 1, n do
    local p = pts[i]
    -- past sLane the slide goes on while the previous line is still beyond
    -- the room (sLane measures the shift into the lane at the deadline, not
    -- into a narrower room between: h 0 put sLane at hold and the bound
    -- stepped from the held offset to the room), so the bound comes down at
    -- the slide's own slope (entry.slope: BOUND_SLOPE where h is 0) and ends
    -- where the previous line is within the room (0.4.3 5d review 2)
    if (inL or inR) and rawS(p) > sLane then
      if inL and not (outL[i] > capL[i]) then inL = false end
      if inR and not (outR[i] > capR[i]) then inR = false end
    end
    if inL or inR then
      local wide = p.mwide and mo[i]
      if inL and not (wide and rhd) then capL[i] = max(capL[i], outL[i]) end
      if inR and not (wide and not rhd) then capR[i] = max(capR[i], outR[i]) end
    end
    capL[i], capR[i] = min(capL[i], kL[i]), min(capR[i], kR[i])
  end
  return capL, capR
end

-- The lane mode's bounds of path samples (s, hw, hwGiven, k, lf, lb): see
-- the header and M.bounds; also stored on the samples as blo, bhi, and
-- p.narrow on a narrow two-way road's samples, p.blocked on a narrow
-- sample whose own corridor is closed (see the header). lx: {assume (a
-- sample without two-way counts is one lane each way), hug (narrow
-- samples: the inner bound LANE_MIN_W from the outer one), meet (opts.meet,
-- see the header)}. kerbs: opts.kerbs (see M.bounds) or nil: the road's own
-- room (M.room with the kerbs, the full road's p.rmL, p.rmR; kept in rmL,
-- rmR here, not on the samples: path's anchor and vown's passage cap read
-- those, and a lane line on a probed shoulder or a car beyond the room
-- would release the anchor under the car) is every bound's hard
-- limit after each widening (0.4.3 5d): the margins, the CENTRE floor, the
-- way in and the LANE_MIN_W floor; a sample meet.widen widened onto a probed
-- shoulder (p.mwide: the candidate's reach or an accepted strip) keeps, on
-- the widened side, the meeting's outer bound, never past a kerb face
-- (kerbLimits). The final clamp's limits (laneLimits:
-- slope-limited, the way in's allowance for a car beyond the room, a widened
-- side's outer bound) are kept as p.hlL, p.hlR, path's anchor's hard limits
-- (up to the way in's hold they contain the previous line, a kerb face
-- still a limit); a corridor they close below LANE_MIN_W is p.blocked on
-- any road width (0.4.3 5d review).
local function laneBounds(pts, halfWidth, speedAt, trackMin, ex, rhd, entry, lx, kerbs, nar)
  local n = #pts
  local hwE = narrowed(pts, M.NARROW_REACH)
  local limL, limR = sideLimits(pts, hwE, ex)
  local kL, kR, ou = kerbsOf(pts, kerbs)
  -- (0.4.12 re-review 1) a kerb face the outer survey measured inside the
  -- road's hw (ou.kL / ou.kR) limits the lane as a kerb record does: the
  -- room, its value before the clamp (the stop's fit) and kerbLimits (a
  -- meeting's shoulder widening). Read only as kL, kR, an outer kerb 0.90 m
  -- off and the oncoming car 1.05 m across: 1.95 m read 2.85 m, no stop
  if ou then kL, kR = innerKerbs(pts, kL, ou.kL), innerKerbs(pts, kR, ou.kR) end
  local rmL, rmR = {}, {}
  local assume, hug, mt = lx and lx.assume, lx and lx.hug, lx and lx.meet
  local swv = lx and lx.swerve
  local onc, oncS = lx and lx.onc, lx and lx.oncS
  local dv = {} -- (a sample's divider, for onc's and oncS's cap)
  local ln = lx and lx.lane
  local lnC, lnSh
  if ln then lnC, lnSh = laneCentres(pts, halfWidth, rhd, ln, entry and entry.v, entry and entry.sCar) end
  local relief = M.EDGE_MARGIN - M.NARROW_EDGE_MARGIN
  local left, right = {}, {}
  local left0, right0 = mt and {} or nil, mt and {} or nil
  for i = 1, n do
    local p = pts[i]
    local lo, hi
    local lf, lb = p.lf, p.lb
    p.narrow, p.blocked, p.blockMargin, p.blockCorr, p.blockEntry = nil, nil, nil, nil, nil
    p.fxL, p.fxR = nil, nil
    p.meet, p.mroad, p.mneed, p.mwide, p.medge, p.swerve = nil, nil, nil, nil, nil, nil
    p.lown, p.lneed, p.lanes, p.lhw = nil, nil, nil, nil
    local _, xL, xR
    rmL[i], rmR[i], _, _, _, _, xL, xR = M.room(p, halfWidth, kL and kL[i], kR and kR[i])
    -- (the road's own room, kerbs included, for vown's narrow stop fit test;
    -- p.fxL, p.fxR: the same before the clamp to 0, 0.4.12 review 1: a kerb
    -- nearer than the car's half-width is the fit's real limit, not the 0)
    p.frL, p.frR, p.fxL, p.fxR = rmL[i], rmR[i], xL, xR
    if not (p.hwGiven and finite(hwE[i])) then
      -- no width: the centre corridor on the driving side
      local c = rhd and -M.LANE_NOHW_SHIFT or M.LANE_NOHW_SHIFT
      lo, hi = c - M.CENTRE, c + M.CENTRE
    else
      local counted = finite(lf) and finite(lb) and lb >= 1 and lf >= 0
      -- (assumed two-way only where the map gives no counts: an explicit
      -- one-way 2+0 stays one-way, Codex review m1 of 0.4.7)
      local assumed = not counted and assume and not (finite(lf) and finite(lb))
      if assumed then lf, lb = 1, 1 end
      local narrow, div = false, nil
      local hwc = min(hwE[i], M.hwMax(p))
      if counted or assumed then
        local own = 2 * hwc * lf / (lf + lb)
        div = M.divider(lf, lb, hwc, rhd)
        -- counted: narrow when the lane corridor (the divider's and the
        -- edge's margins and the tracking allowance beside the car) does
        -- not fit; on a wider own side the corridor is open as before
        -- (nar: the local speed and tracking, never the bounds'
        -- conservative ones: a higher planned speed narrows a bound but
        -- marks no lane narrow, Codex 0.4.4 P4 review #9)
        -- (an oncoming car in range, lx.onc: the bounds' own allowance,
        -- Codex re-review of P3c/P3d: the local one left a 3 m lane at
        -- 25 m/s planned not narrow, and LANE_MIN_W's widening put the
        -- body 8.75 cm into the oncoming lane with no narrow stop)
        local spare = M.LANE_ASSUME_SPARE
        if not assumed then
          local sA, tA = speedAt, trackMin
          local sr = rawS(p)
          if nar and not (onc and finite(sr) and sr >= onc.sA and sr <= onc.sZ) then
            sA, tA = nar.speedAt, nar.trackMin
          end
          spare = M.LANE_DIV_MARGIN + M.EDGE_MARGIN + M.trackAllowance(sA and sA(p) or nil, p.k, tA)
        end
        local need = 2 * halfWidth + spare
        narrow = lf + lb == 1 or not div or own < need - 1e-9
        -- (for the log: vown's meet skip)
        p.lown, p.lneed, p.lanes, p.lhw = own, need, assumed and "assumed" or "counted", hwc
      end
      -- a narrow sample's driving-side edge nearer (NARROW_EDGE_MARGIN)
      local rL, rR = nil, nil
      if narrow then
        if rhd then rL = relief else rR = relief end
        p.narrow = true -- (before sideMags: opts.extraAt reads it, vown edgeOpts 0.4.6)
      end
      local magL, magR = sideMags(p, i, hwc, hwc, halfWidth, speedAt, trackMin, ex, limL, limR, rL, rR)
      lo, hi = -magL, magR
      if narrow then
        p.narrow = true
        -- (the divider itself for onc's cap: a narrow sample's body too stays
        -- on its side beside an oncoming car, Codex review B of 0.4.4, P1k 5)
        dv[i] = div or 0
        div = rhd and M.LANE_NARROW_CROSS or -M.LANE_NARROW_CROSS
        if rhd then hi = div - halfWidth else lo = div + halfWidth end
      elseif div then
        if rhd then hi = div - halfWidth - M.LANE_DIV_MARGIN else lo = div + halfWidth + M.LANE_DIV_MARGIN end
        dv[i] = div
      elseif ln then
        -- (q115) the lane's centre, within the road's own room alone: the car is well inside the map's width
        -- there, an edge not probed yet says nothing about the lane
        local c, sh = lnC[i], lnSh[i]
        if c then
          local kp = M.LANE_KEEP
          if sh then
            if rhd then rmL[i], p.reL = sh - halfWidth, sh else rmR[i], p.reR = sh - halfWidth, sh end
            p.lsh = sh
          end
          local a, b = rmL[i] and -rmL[i] + kp or -huge, rmR[i] and rmR[i] - kp or huge
          if a <= b then c = min(max(c, a), b) end
          lo, hi = c - kp, c + kp
        end
      end
    end
    local k = finite(p.k) and p.k or 0
    if k ~= 0 then
      local inner = max(1 / abs(k) - halfWidth - M.INNER_GAP, M.CENTRE)
      if k > 0 then hi = min(hi, inner) else lo = max(lo, -inner) end
    end
    -- the road's own room (a margin's relief, the CENTRE floor, a kerb)
    lo, hi = clampIn(lo, hi, rmL[i], rmR[i])
    -- (a meeting: the own side's bound at the road's own room, the edge
    -- itself, not an untested edge's cap: the road is too narrow for the
    -- car on its side of the narrow divider, meet.widen's shoulder case)
    if mt and p.narrow then
      local rm = rhd and rmL[i] or rmR[i]
      p.medge = finite(rm) and (rhd and lo <= -rm + 1e-6 or (not rhd and hi >= rm - 1e-6)) or nil
    end
    if hug and p.narrow then
      -- the own edge on a narrow meeting: the corridor LANE_MIN_W wide at
      -- the outer bound (a closed one stays closed: blocked below)
      if rhd then hi = min(hi, lo + M.LANE_MIN_W) else lo = max(lo, hi - M.LANE_MIN_W) end
    end
    -- an oncoming car in the own line's band on a wide road (opts.swerve, meet.swerve): the free side
    if swv and not p.narrow then lo, hi = MEET.swerveRaise(p, lo, hi, swv, rmL[i], rmR[i], M.LANE_MIN_W) end
    -- the meeting's stretch: the inner bound beside the oncoming car
    if mt then left0[i], right0[i] = -lo, hi end
    if mt and p.narrow then lo, hi = MEET.raise(p, lo, hi, mt, rhd) end
    left[i], right[i] = -lo, hi
  end
  limitSlope(pts, left, M.BOUND_SLOPE, nil, nil, swv ~= nil)
  limitSlope(pts, right, M.BOUND_SLOPE, nil, nil, swv ~= nil)
  local lo0, hi0 = nil, nil -- (a meeting: the road's own bounds, the inner one not raised)
  if mt then
    limitSlope(pts, left0, M.BOUND_SLOPE)
    limitSlope(pts, right0, M.BOUND_SLOPE)
    lo0, hi0 = {}, right0
    for i = 1, n do lo0[i] = -left0[i] end
  end
  local lo, hi = {}, {}
  local w = M.LANE_MIN_W
  for i = 1, n do
    lo[i], hi[i] = -left[i], right[i]
    -- a narrow sample's corridor closed by its margins: no room beside an
    -- oncoming car (vown's narrowStop), whatever the floor below gives the solver
    -- (p.blockMargin: closed by the margins alone, vown's narrowRoom fit reads
    -- it on the road's own room; a hard closure below clears it, 0.4.8 N2 fix)
    if not mt and pts[i].narrow and hi[i] - lo[i] < w - 1e-9 then
      pts[i].blocked, pts[i].blockMargin = true, true
    end
  end
  -- a meeting: the shoulder where the road is too narrow (marks blocked itself)
  local kmL, kmR = kerbLimits(n, halfWidth, kL, kR)
  local mo = {} -- (a widened sample's outer bound: the meeting's own)
  if mt then
    MEET.widen(pts, lo, hi, mt, hwE, halfWidth, rhd, w, lo0, hi0, kmL, kmR)
    for i = 1, n do
      if pts[i].mwide then mo[i] = rhd and -lo[i] or hi[i] end
    end
  end
  local outL, outR = nil, nil
  if type(entry) == "table" then outL, outR = applyEntry(pts, lo, hi, entry, rhd, ln ~= nil) end
  local capL, capR = laneLimits(pts, rmL, rmR, kmL, kmR, mo, rhd, entry, outL, outR)
  local hold = outL and (finite(entry.hold) and max(entry.hold, finite(entry.sCar) and entry.sCar or pts[1].s)
    or (finite(entry.sCar) and entry.sCar or pts[1].s)) or -huge
  for i = 1, n do
    if hi[i] - lo[i] < w then
      local c = (lo[i] + hi[i]) / 2
      lo[i], hi[i] = c - w / 2, c + w / 2
    end
    -- an oncoming car in range (lx.onc): the floor's widening (or any other
    -- term) never puts the body over the divider on a sample not narrow
    -- (beyond the way in's hold and off a meeting's widened samples); a
    -- corridor that closes there is narrow (lanemode's meet.narrow: the
    -- narrow stop / strip logic) and blocked. A narrow sample (its
    -- LANE_NARROW_CROSS reached 0.3 m over the centre beside the car: Codex
    -- review B of 0.4.4, P1k item 5) without a meeting record (lx.meet's
    -- corridor, graded cap and shoulder own that move) and any sample beside
    -- a stopped car facing us (lx.oncS) get the line moved off the divider:
    -- the corridor (w at least) as far as the hard limits below keep it w
    -- wide, no sample made narrow or blocked by it (a cap at the divider
    -- itself closed a 4.4 m road's corridor by its edge margins and made a
    -- clean meeting a late cap: the narrow decision stays the narrow test's)
    local q = pts[i]
    local qs = rawS(q)
    local hard = onc and qs >= onc.sA and qs <= onc.sZ and not q.swerve
    local soft = (hard and q.narrow and not mt) or (not hard and not q.swerve and oncS and qs >= oncS.sA and qs <= oncS.sZ)
    local capped = false -- (the oncoming car's cap raised the inner bound: blockCorr below)
    if hard and not q.narrow and dv[i] and not q.mwide and qs > hold then
      if rhd and hi[i] > dv[i] - halfWidth then
        hi[i] = dv[i] - halfWidth
        lo[i] = min(lo[i], hi[i])
        capped = true
      elseif not rhd and lo[i] < dv[i] + halfWidth then
        lo[i] = dv[i] + halfWidth
        hi[i] = max(hi[i], lo[i])
        capped = true
      end
      -- (0.4.10 game test 4.12. 19:59:48) a corridor the cap closes against
      -- the own side's margins (an outer bound the tracking allowance or an
      -- extra margin pinched, the lane test fitting) opens to w
      -- towards the edge as far as the hard limit keeps it, as the soft cap
      -- below: the narrow decision stays the lane test's and the hard
      -- limits'. A 7.6 m road's own half fitted the 2.02 m car with every
      -- margin (3.80 >= 3.48), the tracking 0.76 and the search's extra
      -- 0.65 left 0.28 m beside the cap: narrow, blocked as a hard closure,
      -- room 0 and a stop from 37 m/s for a car in its own lane (hard
      -- limits 2.69 m); a corridor the hard limit or the edge probe's cap
      -- (q.bcpL / q.bcpR: an edge record's) closes stays narrow
      if hi[i] - lo[i] < w - 1e-9 then
        if rhd then
          local lim = min(capL[i], finite(q.bcpL) and q.bcpL or huge)
          lo[i] = min(lo[i], max(hi[i] - w, lim < huge and -lim or -huge))
        else
          local lim = min(capR[i], finite(q.bcpR) and q.bcpR or huge)
          hi[i] = max(hi[i], min(lo[i] + w, lim))
        end
      end
      if hi[i] - lo[i] < w - 1e-9 then q.narrow = true end
    elseif soft and dv[i] and not q.mwide and qs > hold then
      if rhd and hi[i] > dv[i] - halfWidth then
        hi[i] = min(hi[i], max(dv[i] - halfWidth, (capL[i] < huge and -capL[i] or -huge) + w))
        lo[i] = min(lo[i], hi[i] - w)
        capped = true
      elseif not rhd and lo[i] < dv[i] + halfWidth then
        lo[i] = max(lo[i], min(dv[i] + halfWidth, (capR[i] < huge and capR[i] or huge) - w))
        hi[i] = max(hi[i], lo[i] + w)
        capped = true
      end
    end
    -- the hard limits after every other term (the way in, the floor; as the
    -- full road's room): a corridor that does not fit is the limits', narrower
    -- than w, and blocked (no room beside an oncoming car, vown's narrowStop)
    local p = pts[i]
    local mL, mR = capL[i] < huge and capL[i] or nil, capR[i] < huge and capR[i] or nil
    -- (0.4.12 review 1: the inner bound before the clamp at the narrow
    -- divider's, LANE_NARROW_CROSS over the centre, or still nearer the
    -- centre: not raised towards the own edge by another term)
    -- (0.4.12 re-review 2) or the oncoming car's cap at the real divider
    -- (capped): narrowRoom measures the closure on the oncoming car's own
    -- near side, not on the divider's bound (a 6.0 m road, a kerb 1.25 m
    -- off the centre, the oncoming car 1.80 m across: 3.05 m for a 2.0 m
    -- car read room 0 and stopped it)
    local atDiv = p.narrow and (capped or (rhd and hi[i] >= M.LANE_NARROW_CROSS - halfWidth - 1e-6
      or (not rhd and lo[i] <= -M.LANE_NARROW_CROSS + halfWidth + 1e-6)))
    lo[i], hi[i] = clampIn(lo[i], hi[i], mL, mR)
    if hi[i] - lo[i] < w - 1e-9 then
      p.blocked, p.blockMargin = true, nil
      -- (0.4.12 game test 5.12., ge 395-404: p.blockCorr) the own side's hard
      -- limit closed a corridor whose inner bound is the narrow divider's
      -- (LANE_NARROW_CROSS): not the other side's hard limit, not the way
      -- in's block (p.blockEntry). On a 1.9 m half the divider
      -- 0.57 and the road's limit 0.80 left 0.23 m < w: blocked as if the
      -- oncoming car filled its half. vown's narrowRoom fit reads such a
      -- block on the own side up to the hard limit against the oncoming
      -- car's near side; any other hard closure stays 0 there
      -- (0.4.12 review 1) only a corridor whose inner bound is the narrow
      -- divider's or the oncoming car's cap's (atDiv): a closure against an
      -- inner bound some other term raised stays a hard 0
      local inner = rhd and mR and hi[i] >= mR - 1e-6 or (not rhd and mL and lo[i] <= -mL + 1e-6)
      p.blockCorr = (atDiv and not inner and not p.blockEntry) or nil
    end
    -- (kept for path's anchor as its hard limits: not as rmL, rmR, which
    -- vown's passage cap reads too)
    p.blo, p.bhi, p.hlL, p.hlR = lo[i], hi[i], mL, mR
    -- up to the way in's hold (the anchor's end) the previous line itself,
    -- never past a kerb face: the anchor holds it there as before 5d (a
    -- car at the room's edge whose previous line ran onto a strip just
    -- rejected, B3 strip left: released, the line jumped at the car), while
    -- the solver's bounds keep to the room
    if outL and rawS(p) <= hold and not p.mwide then
      if mL then p.hlL = min(max(mL, outL[i]), kmL[i] or huge) end
      if mR then p.hlR = min(max(mR, outR[i]), kmR[i] or huge) end
    end
  end
  return lo, hi
end

-- The bounds function for path.build's opts.bounds, or nil (build without
-- bounds) and why. mode: "full" | "centre" | "lane"; car: {halfWidth = m};
-- opts: {speedAt = function(sample) -> m/s, trackMin = m (the run's
-- trackP95: the allowance is never below it), trackAt = function(v) -> m
-- (the run's trackP95 at planned speed v, nil = unknown; in trackMin's
-- place where it returns a number, 0.4.3 C2), speedLocal = function(sample)
-- -> m/s and trackLocal = function(v) -> m (both or neither: the lane
-- mode's narrow test takes them in place of speedAt and trackAt, 0.4.4
-- P3d), edgeExtra = {left = m, right
-- = m} (the run's extra edge margins, e.g. after a mixed contact, taken off
-- that side before the CENTRE floor), extraAt = function(sample, i) ->
-- left, right (m: per-sample extra margins on top of edgeExtra, e.g. the
-- outside of a bend while the limit search runs), sideLimit =
-- function(pts, hwE) -> left, right (tables of per-sample magnitude caps,
-- m; nil or a non-finite entry = no cap; hwE = the narrowed half-widths
-- the bounds use: fearless/edge.sideLimits), kerbs = function(pts) ->
-- left, right (tables of the kerb records' laterals, magnitudes from the raw
-- route: fearless/edge.kerbLaterals; the full road's room, M.room)} (all
-- optional). With opts.rhd set (true for left-hand traffic), full mode
-- keeps the old cap on the oncoming side of a counted two-way road.
-- The lane mode also takes opts.rhd, opts.entry (see applyEntry),
-- opts.assumeTwoWay, opts.narrowHug and opts.meet (see the header; a meet
-- without finite inner, sA and sZ is ignored), opts.oncoming (an oncoming
-- car in range, 0.4.4 P3e: {sA, sZ}, its meeting's stretch, or true, the
-- whole window; there the narrow test takes speedAt and trackAt, not the
-- local pair, and no sample has the body over the divider beyond the way
-- in's hold: one closed by it is narrow; a narrow one without opts.meet
-- has its line moved off the divider as far as its room keeps LANE_MIN_W),
-- opts.oncStopped ({sA, sZ}: a stopped car facing us, P1k item 5: the body
-- kept off the divider there only as far as the corridor stays LANE_MIN_W,
-- the narrow test as without it), opts.lane (q115: one lane of a one-way
-- carriageway, laneCentre); its
-- opts.kerbs narrows the room every lane bound keeps to (0.4.3 5d).
function M.bounds(mode, car, opts)
  if mode == "centre" then return nil, "centre" end
  if mode ~= "full" and mode ~= "lane" then return nil, "mode" end
  local halfWidth = type(car) == "table" and car.halfWidth
  if not (finite(halfWidth) and halfWidth > 0) then return nil, "car" end
  local speedAt = type(opts) == "table" and type(opts.speedAt) == "function" and opts.speedAt or nil
  local trackMin = type(opts) == "table" and finite(opts.trackMin) and max(opts.trackMin, 0) or 0
  if type(opts) == "table" and type(opts.trackAt) == "function" then
    local trackAt, tm = opts.trackAt, trackMin
    trackMin = function(v)
      local okCall, t = pcall(trackAt, v)
      return okCall and finite(t) and max(t, 0) or tm
    end
  end
  local ex = nil
  if type(opts) == "table" then
    local ee = type(opts.edgeExtra) == "table" and opts.edgeExtra or nil
    local extraAt = type(opts.extraAt) == "function" and opts.extraAt or nil
    local sideLimit = type(opts.sideLimit) == "function" and opts.sideLimit or nil
    if ee or extraAt or sideLimit then
      ex = {exL = ee and extraOf(ee.left) or 0, exR = ee and extraOf(ee.right) or 0,
        extraAt = extraAt, sideLimit = sideLimit}
    end
  end
  local kerbs = type(opts) == "table" and type(opts.kerbs) == "function" and opts.kerbs or nil
  if mode == "lane" then
    local rhd = type(opts) == "table" and opts.rhd == true
    local entry = type(opts) == "table" and type(opts.entry) == "table" and opts.entry or nil
    local lx = nil
    local mt = type(opts) == "table" and type(opts.meet) == "table" and opts.meet or nil
    if mt and not (finite(mt.inner) and finite(mt.sA) and finite(mt.sZ)) then mt = nil end
    -- (opts.oncoming: true, the whole window, or {sA, sZ}, the meeting's stretch)
    local oc = type(opts) == "table" and opts.oncoming or nil
    local onc = oc == true and {sA = -huge, sZ = huge}
      or (type(oc) == "table" and finite(oc.sA) and finite(oc.sZ) and {sA = oc.sA, sZ = oc.sZ}) or nil
    local ocS = type(opts) == "table" and opts.oncStopped or nil
    local oncS = type(ocS) == "table" and finite(ocS.sA) and finite(ocS.sZ) and {sA = ocS.sA, sZ = ocS.sZ} or nil
    local sw = type(opts) == "table" and type(opts.swerve) == "table" and opts.swerve or nil
    if sw and not ((sw.pref == "neg" or sw.pref == "pos") and type(sw.b) == "table" and type(sw.b.neg) == "table"
      and type(sw.b.pos) == "table" and finite(sw.sA) and finite(sw.sZ) and finite(sw.openA)) then sw = nil end
    if type(opts) == "table" and (opts.assumeTwoWay == true or opts.narrowHug == true or mt or onc or oncS or sw
      or type(opts.lane) == "table") then
      lx = {assume = opts.assumeTwoWay == true, hug = opts.narrowHug == true, meet = mt, onc = onc or nil,
        oncS = oncS, swerve = sw, lane = type(opts.lane) == "table" and opts.lane or nil}
    end
    -- the narrow test's own speed and tracking (opts.speedLocal,
    -- opts.trackLocal: the local planned speed and the p95 at it; either
    -- missing: the bounds' own)
    local nar = nil
    local sL = type(opts) == "table" and type(opts.speedLocal) == "function" and opts.speedLocal or nil
    local tL = type(opts) == "table" and type(opts.trackLocal) == "function" and opts.trackLocal or nil
    if sL and tL then
      local tm = type(opts) == "table" and finite(opts.trackMin) and max(opts.trackMin, 0) or 0
      nar = {speedAt = sL, trackMin = function(v)
        local okCall, t = pcall(tL, v)
        return okCall and finite(t) and max(t, 0) or tm
      end}
    end
    return function(pts) return laneBounds(pts, halfWidth, speedAt, trackMin, ex, rhd, entry, lx, kerbs, nar) end
  end
  local rhd
  if type(opts) == "table" and type(opts.rhd) == "boolean" then rhd = opts.rhd end
  return function(pts) return fullBounds(pts, halfWidth, speedAt, trackMin, ex, kerbs, rhd) end
end

-- The stage-1 corridor (path.build opts.corridorAt, 0.4.3 C1): per sample
-- of pts (path's resampled raw route: x, y, hw, hwGiven; s[i] its arc
-- length, default p.s) the corridor c on each side, narrowed to the road's
-- own room (M.room; kerbs as opts.kerbs: function(pts) -> left, right kerb
-- magnitudes, optional) and widening by at most BOUND_SLOPE along the road
-- (it narrows as far ahead as it must), so the corridor smoothing never
-- leaves a narrow road. Sets p.rmL, p.rmR on the samples with a given
-- width (see roomFloors). Returns left, right (magnitudes); where every room is at
-- least c, c everywhere.
function M.corridor(pts, s, halfWidth, c, kerbs)
  local left, right = {}, {}
  if type(pts) ~= "table" or not finite(c) then return left, right end
  local kL, kR, ou = kerbsOf(pts, kerbs)
  local sAt = {}
  for i = 1, #pts do
    local p = pts[i]
    roomFloors(p, i, halfWidth, kL, kR, ou)
    left[i], right[i] = min(c, p.rmL or huge), min(c, p.rmR or huge)
    sAt[i] = {s = type(s) == "table" and finite(s[i]) and s[i] or p.s or 0}
  end
  limitSlope(sAt, left, M.BOUND_SLOPE)
  limitSlope(sAt, right, M.BOUND_SLOPE)
  clearSlope(sAt, pts)
  return left, right
end

-- The run's tracking window (3.4, the runtime p95): a fresh one at the
-- run's start. The own driver samples it in the frames it drives the full
-- road's line by its own law (not an evasion's ramp, nor a countersteered
-- slide: those leave the line on purpose).
function M.newTrackWindow()
  return {buf = {}, n = 0, head = 0, t = 0}
end

-- One frame of dt s with the rear axle's lateral error err (m) from the
-- driven path at the car's speed v (m/s; nil = unknown: it counts at every
-- speed): every TRACK_SAMPLE_S one |err| enters the window with v, the
-- oldest leaves once TRACK_WINDOW_S of samples are in. A non-finite err or
-- dt is skipped.
-- The window's sample clock: true when dt completes a TRACK_SAMPLE_S slot
-- (one per frame at most); the slot is recorded in the window's slot ring
-- (the last TRACK_WINDOW_S of slots, taken or skipped: w.skip, why ->
-- count of the skipped ones among them).
local function slotDue(w, dt, why)
  w.t = w.t + dt
  w.clock = (w.clock or 0) + dt -- (the window's own time: the kept samples' ages, M.trackSpan)
  -- (0.4.12 review 4) the p95 memo is stale once a sample it counted ages
  -- out (w.memoExp: the first such time), on any frame, a slot's or not
  if w.memo and w.memoExp and w.clock > w.memoExp then w.memo, w.memoExp = nil, nil end
  if w.t < M.TRACK_SAMPLE_S then return false end
  w.t = w.t - M.TRACK_SAMPLE_S
  if w.t > M.TRACK_SAMPLE_S then w.t = 0 end -- a long frame gives one sample, not a burst
  local cap = math.floor(M.TRACK_WINDOW_S / M.TRACK_SAMPLE_S + 0.5)
  w.sr, w.skip = w.sr or {}, w.skip or {}
  w.sh = (w.sh or 0) % cap + 1
  local old = w.sr[w.sh]
  if old then
    w.skip[old] = (w.skip[old] or 1) - 1
    if w.skip[old] <= 0 then w.skip[old] = nil end
  end
  w.sr[w.sh] = why or false
  if why then w.skip[why] = (w.skip[why] or 0) + 1 end
  return true
end

-- One frame of dt s kept out of the window (0.4.7: the car standing or
-- crawling, the vehicle guard holding it, a junction turn: not the
-- driver's own law tracking a line): the sample clock runs on, its slot is
-- counted under why (a short reason) in w.skip and no sample enters.
function M.trackSkip(w, dt, why)
  if type(w) ~= "table" or not (finite(dt) and dt > 0) then return end
  slotDue(w, dt, why or "skip")
end

function M.trackSample(w, dt, err, v)
  if type(w) ~= "table" or not (finite(dt) and dt > 0) or not finite(err) then return end
  if not slotDue(w, dt, nil) then return end
  local cap = math.floor(M.TRACK_WINDOW_S / M.TRACK_SAMPLE_S + 0.5)
  w.head = w.head % cap + 1
  w.buf[w.head] = abs(err)
  w.vs = w.vs or {}
  w.vs[w.head] = finite(v) and v or -huge
  w.ts = w.ts or {}
  w.ts[w.head] = w.clock
  w.n = min(w.n + 1, cap)
  -- (0.4.12 re-review 3) the samples ever taken per speed bucket ceil(v)
  -- ("u": unknown speed, every class's), kept outside the ring: a class's
  -- "had TRACK_P95_MIN samples" survives a faster class overwriting its
  -- oldest ones
  w.vc = w.vc or {}
  local key = finite(v) and math.ceil(v) or "u"
  w.vc[key] = (w.vc[key] or 0) + 1
  w.memo, w.memoExp = nil, nil
end

-- The time span (s) the window's kept samples cover: from its oldest to
-- now (Codex review m2 of 0.4.7: skipped slots push no sample out, so after
-- a 30 s guard hold the kept samples were 30 s older than the slot ring's
-- skipped count suggests); 0 without samples.
function M.trackSpan(w)
  if type(w) ~= "table" or not (w.n and w.n > 0) or type(w.ts) ~= "table" then return 0 end
  local cap = math.floor(M.TRACK_WINDOW_S / M.TRACK_SAMPLE_S + 0.5)
  -- (the oldest: the slot after head once the ring is full, else the first)
  local oldest = w.n >= cap and w.ts[w.head % cap + 1] or w.ts[1]
  return finite(oldest) and max(0, (w.clock or 0) - oldest) or 0
end

-- The window's p95 (m; the nearest-rank one), or 0 below TRACK_P95_MIN
-- samples (a run's first seconds: no measurement yet, the table holds).
-- v (m/s, optional, 0.4.3 C2): of the samples taken at speeds up to v +
-- TRACK_V_BAND only (rounded up to the m/s; memoised until the next
-- sample), 0 below TRACK_P95_MIN of them.
function M.trackP95(w, v)
  return M.trackP95Top(w, finite(v) and math.ceil(v + M.TRACK_V_BAND) or huge)
end

-- The samples ever taken at speeds up to top (m/s; trackSample's w.vc).
local function classCount(w, top)
  local c = 0
  for key, m in pairs(w.vc or {}) do
    if key == "u" or key <= top then c = c + m end
  end
  return c
end

-- trackP95 of the samples taken at speeds up to top (m/s; huge: all), the
-- speed class trackP95(w, v) reads (top = ceil(v + TRACK_V_BAND)); memoised
-- by top until the next sample.
function M.trackP95Top(w, top)
  if type(w) ~= "table" or not (w.n >= M.TRACK_P95_MIN) then return 0 end
  w.memo = w.memo or {}
  local hit = w.memo[top]
  if hit then return hit end
  local xs, vs, ts = {}, w.vs or {}, w.ts or {}
  -- (0.4.12) the samples within TRACK_AGE_S of the window's clock only
  local old = (w.clock or 0) - M.TRACK_AGE_S
  local exp = huge
  for i = 1, w.n do
    if (vs[i] or -huge) <= top then
      local t = ts[i] or huge
      if t >= old then
        xs[#xs + 1] = w.buf[i]
        if t < huge then exp = min(exp, t + M.TRACK_AGE_S) end
      end
    end
  end
  local r, k = 0, #xs
  if k >= M.TRACK_P95_MIN then
    table.sort(xs)
    r = xs[math.max(1, math.ceil(0.95 * k))]
  elseif k > 0 and classCount(w, top) >= M.TRACK_P95_MIN then
    -- (0.4.12 review 2) a class that had TRACK_P95_MIN samples, some aged
    -- out or overwritten: not the floor (one sample aging out of 20 of
    -- 1.2 m read 0); the floor only once none is fresh. (0.4.12 re-review
    -- 3) Their top one dropped, as the nearest-rank p95 over a full window
    -- drops it (the max jumped 0.10 -> 3.00 m with one outlier left on
    -- top); a single fresh sample is itself
    table.sort(xs)
    r = xs[math.max(1, k - 1)]
  end
  w.memo[top] = r
  w.memoExp = min(w.memoExp or huge, exp)
  return r
end

-- The monotone envelope of trackP95 by speed (m): the highest p95 at any
-- speed up to v (v nil: every class, the whole window's included). The p95
-- by speed is not monotone (more samples at a higher speed can lower it:
-- 1.4 -> 0.1 m), so a bound planned at a speed above the local one could
-- get a smaller allowance than the local one and widen a curve's bound
-- (Codex 0.4.4 P4 review #9). The envelope takes every speed class
-- (trackP95Top's top) from the one below the slowest sample (the samples
-- without a speed alone) up to v's own, ceil(v + TRACK_V_BAND): a lower
-- class the band still reaches (samples at 20 m/s seen from 15 m/s) is
-- never skipped, and it is keyed by that top, so two speeds of different
-- classes never share a memo at a float boundary (Codex re-review, P3e).
-- With it, a higher planned speed never gives a smaller allowance.
function M.trackP95Env(w, v)
  if type(w) ~= "table" or not (w.n >= M.TRACK_P95_MIN) then return 0 end
  local top = finite(v) and math.ceil(v + M.TRACK_V_BAND) or huge
  local key = "e" .. top
  w.memo = w.memo or {}
  if w.memo[key] then return w.memo[key] end
  local vs, lo, hi = w.vs or {}, huge, -huge
  for i = 1, w.n do
    local x = vs[i]
    if finite(x) then lo, hi = min(lo, x), max(hi, x) end
  end
  local r = M.trackP95Top(w, top)
  if finite(lo) then
    -- (classes above the fastest sample's are all the same set: hi's)
    local last = min(top, math.ceil(hi))
    for u = math.ceil(lo) - 1, last do r = max(r, M.trackP95Top(w, u)) end
  end
  w.memo[key] = r
  return r
end

return M
