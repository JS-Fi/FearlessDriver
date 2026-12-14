-- fearless/probe: the evasion probes (docs/v0.3.3-evasion-plan.md 3). Pure
-- logic, no game globals; loaded with require("fearless/probe") in both VMs.
-- The caller (fearless_vobstacle) passes cast(origin, dir, len) -> distance
-- over plain {x, y, z} tables (len = no hit) and a per-frame ray budget.
--
-- Cell probe (one per confirmed obstacle): maps occupied / free / unknown
-- lateral places around the obstacle in a frame frozen at the start, so a
-- window update never restarts it. Each cell casts a front ray (from 3 m
-- before the face to 5 m past it) and a back ray (from the face + 8 m back to
-- the face, on the front ray's line: see line) at four heights, in two
-- jittered rounds. Lateral offsets are
-- right-positive (fearless/path); s offsets are from the obstacle face sF.
-- Occupied cells closer than 1.01 spacings form runs {lo, hi, sFront, sBack,
-- long}, each with its own faces: a run is long when a cell's back face lies
-- beyond EXT_MAX or a cell hit in front but not from behind (the back ray
-- started inside it, or it lies before the face where the back ray cannot
-- see its end), or when no cell of it is hit in front (the front rays started
-- inside it). The result's long / sFront / sBack are the obstacle's own run
-- (the one at the confirmed hit, own = true). The caller (task 3) must check
-- the runs its manoeuvre crosses laterally (the ramps cross lat0..off and
-- off..lat1); runs on the far side of the chosen gap never matter.
-- mapped = false: done, but the frozen frame does not project onto the window.
--
-- Length probe (0.3.6 8.5, opts.extend): after the two rounds a run long by
-- its length (not one unseen in front) is measured on in steps of LONG_STEP
-- up to LONG_MAX, each step in its own frame frozen at the start (chords of
-- at most LONG_STEP + BEFORE), one round over the cells within LONG_SIDE of
-- the run, the same front and back rays (classify: unknown is never free).
-- The steps go on while a cell of a run continues past the step's end; the
-- state stays "probing" meanwhile. A cell ends only at a back face its own
-- rays see: a step without hits continues it (the rays may start inside a
-- tapering obstacle's narrower part), unless its front ray started where its
-- line is verified free (0.3.6 review 4). A run gets its real end sBack, len and
-- steps (each step's own occupied interval, so a widening obstacle widens
-- its footprint there); it is long only beyond LONG_MAX, unseen in front or
-- when a step lost it. An occupied cell at the edge of a run's probed side
-- area makes that side unbounded (unboundedL / unboundedR: every cell beyond
-- it is occupied, nothing there was measured over the length). The cells'
-- states are the union over the steps (occupied on any step = occupied), so
-- a gap is free over the whole length: it is chosen by the narrowest place.
--
-- Ground probe (one per candidate manoeuvre line): downward rays every
-- 0.5 m on five lines (the car's edges, wheel tracks and centre) and then an
-- obstacle scan along the line (fearless/obstacle). Accepts or rejects. Across
-- the car a step shows between an edge and its track, or as the centre off the
-- straight line between the tracks (a slope keeps it on the line).
--
-- Both run in atomic steps (one cell, one sample, one scan chunk); a step
-- may overrun the remaining budget once, no step starts with budget <= 0.
local O = require("fearless/obstacle")
local P = require("fearless/path")

local M = {}

local abs, min, max, sqrt, floor, ceil = math.abs, math.min, math.max, math.sqrt, math.floor, math.ceil

M.EXT_MAX = 5           -- m: an obstacle longer than this is not passed
M.P_MAX = 4             -- m beyond the road's half-width on both sides
M.SPACING = 0.15        -- m between cells
M.HEIGHTS = {0.15, 0.35, 0.7, 1.2} -- m above the surface
M.BEFORE = 3            -- m: front rays start this far before the face
M.AFTER = 8             -- m: back rays start this far after the face (= 3 m + EXT_MAX)
M.JITTER = 0.07         -- m: round 1 offset in [-JITTER, JITTER]
M.INTERLEAVE = 0.075    -- m between the two rounds' offsets (half the spacing)
M.SURF_UP, M.SURF_LEN = 2, 4 -- downward rays from z + 2 m, 4 m long
M.SURF_JUMP = 0.3       -- m: corrections differing more than this: the higher is an obstacle top
M.OWN_GAP = 0.3         -- m: the nearest run this close to the confirmed hit is the obstacle's own
M.LONG_STEP = 8         -- m per step of the length probe (0.3.6 8.5)
M.LONG_MAX = 40         -- m: a longer obstacle stays long (not passed)
M.LONG_SIDE = 3.5       -- m beside a long run probed on every step (covers a ~3.25 m pass gap)
M.JOINT = 1e-3          -- m: a front face this close before a back face starts a touching solid

M.GROUND_STEP = 0.5     -- m between samples of a ground probe
M.MAX_DZ = 0.25         -- m above or below the road reference
M.MAX_STEP = 0.1        -- m between neighbouring samples
M.MAX_SLOPE = 0.15      -- rise per metre (along and across)
-- (0.4.19 log 20261206_122824: on a cambered or hillside road the outer
-- lines of a wide turn probe sat 0.25-0.31 m off the centre reference and the
-- turn parked for "height", though the cross slope was within MAX_SLOPE.) A
-- line's height limit grows with its lateral offset by the cross slope the
-- probe accepts; the step, slope and kerb checks still catch a ditch or kerb.
function M.dzMax(off) return M.MAX_DZ + M.MAX_SLOPE * math.abs(off) end
M.TRACK = 0.8           -- wheel tracks at this share of the half-width
M.SCAN_MARGIN = 0.6     -- m beyond the car's half-width for the obstacle scan (= evade.MARGIN)
M.SCAN_CHUNK = 5        -- m per obstacle scan chunk
M.SWEPT_SPACING = 0.5   -- m: the widest spacing of a swept probe's lines (newGround opts.swept)
-- m above the measured ground: a swept probe's low chords between its
-- neighbouring ground points, across (line to line) and along (sample to
-- sample on each line). A kerb or step taller than MAX_STEP that falls
-- between the downward rays and under the scan's lowest ray (HEIGHTS[1])
-- cuts a chord (0.4.5 PF fix 2: a 14 cm x 10 cm kerb on the tyre track).
M.KERB_H = 0.1
local CRAWL_STEP, CRAWL_SLOPE = 0.16, 0.20 -- (q107) m, rise per metre
-- (q107) The crawl's obstacle scan: short chords (a 5 m one cuts 0.7 m
-- inside an R 4.3 m arc) over each side's own swept width. Below the lowest
-- height the kerb chords over the measured ground look.
local CRAWL_CHUNK, CRAWL_HEIGHTS = 1, {0.35, 0.7, 1.2}
-- (q134c) The over mode (opts.over, with the swept crawl probe): the crawl
-- may drive over a static obstacle whose measured top is at most opts.over.
-- Its scan looks above that top (OVER_HEIGHTS) and its kerb chords run
-- OVER_KERB above the highest allowed top.
M.OVER_HEIGHTS = {0.6, 1.2}
M.OVER_KERB = 0.1

local TAIL = 0.002      -- m added to a ray: an endpoint hit differs from no hit
local EPS = 1e-9

local function finite(x)
  return type(x) == "number" and x == x and x > -math.huge and x < math.huge
end

local function num(x, default)
  if finite(x) then return x end
  return default
end

local DOWN = {x = 0, y = 0, z = -1}

-- Ground height under (x, y) near z, or nil without a hit.
local function ground(cast, x, y, z)
  local d = cast({x = x, y = y, z = z + M.SURF_UP}, DOWN, M.SURF_LEN)
  if finite(d) and d >= 0 and d < M.SURF_LEN then return z + M.SURF_UP - d end
  return nil
end

-- Ray from a to b: the hit's share of the way (0..1) or nil.
local function segment(cast, ax, ay, az, bx, by, bz)
  local dx, dy, dz = bx - ax, by - ay, bz - az
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  if len < EPS then return nil end
  local castLen = len + TAIL
  local d = cast({x = ax, y = ay, z = az}, {x = dx / len, y = dy / len, z = dz / len}, castLen)
  if finite(d) and d >= 0 and d <= len and d < castLen - 1e-3 then return d / len end
  return nil
end

-- Path point at s; beyond the window's ends the end point is extended along
-- its tangent so the frozen frame keeps its spacing.
local function frameAt(path, s)
  local p = P.pointAt(path, s)
  local over = s < 0 and s or (s > path.length and s - path.length or 0)
  if over ~= 0 then p.x, p.y, p.s = p.x + over * p.tx, p.y + over * p.ty, s end
  return {x = p.x, y = p.y, z = p.z, tx = p.tx, ty = p.ty, hw = p.hw}
end

-- Cell probe ----------------------------------------------------------------

-- A frozen frame along path from sF: path points at the offsets ua (the
-- front ray's start), uo (the back ray's end), um (the front ray's end) and
-- ub (the back ray's start), all from sF; nil when one is not finite.
local function makeFrame(path, sF, ua, uo, um, ub)
  local f = {a = frameAt(path, sF + ua), o = frameAt(path, sF + uo), m = frameAt(path, sF + um),
    b = frameAt(path, sF + ub), ua = ua, uo = uo, um = um, ub = ub}
  for _, k in ipairs({"a", "o", "m", "b"}) do
    local p = f[k]
    if not (finite(p.x) and finite(p.y) and finite(p.z) and finite(p.tx) and finite(p.ty)) then return nil end
  end
  return f
end

-- New cell probe for cluster cl ({id, s, x, y}) on path. opts.rng () -> [0, 1];
-- opts.extend = true: the length probe (0.3.6 8.5, see the header) measures
-- a run long by its length up to LONG_MAX; without it such a run stays long
-- (the 0.3.3 probe). Returns nil for bad input.
function M.newCell(path, cl, opts)
  opts = opts or {}
  if type(path) ~= "table" or type(cl) ~= "table" or not finite(cl.s) then return nil end
  local sF = cl.s
  local f = makeFrame(path, sF, -M.BEFORE, 0, M.EXT_MAX, M.AFTER)
  if not f then return nil end
  -- the length probe's frames, frozen now like the base frame: step k
  -- covers [u0, u1] = [LONG_STEP (k - 1), LONG_STEP k], its front ray from
  -- u0 - BEFORE to u1 and its back ray from u1 + BEFORE to u0 (step 1: to
  -- -BEFORE, so the end of a run before the face is seen too). Every chord
  -- is at most LONG_STEP + BEFORE long, so in a bend the rays keep near the
  -- road. A frame that does not resolve leaves the length probe out: long.
  -- The steps end where the window does: beyond its end frameAt extends the
  -- end point along its tangent (off the road in a bend), so a step whose
  -- back ray would start there is left out and a run going on past the
  -- last step is long (stop), never measured on a guessed frame.
  local steps = nil
  if opts.extend == true then
    steps = {}
    local n = ceil(M.LONG_MAX / M.LONG_STEP - 1e-9)
    local sEnd = num(path.length, 0) + 1e-6
    for k = 1, n do
      local u0, u1 = (k - 1) * M.LONG_STEP, min(k * M.LONG_STEP, M.LONG_MAX)
      if sF + u1 + M.BEFORE > sEnd then break end
      local fk = makeFrame(path, sF, u0 - M.BEFORE, k == 1 and -M.BEFORE or u0, u1, u1 + M.BEFORE)
      if not fk then
        steps = nil
        break
      end
      fk.u0 = u0
      steps[k] = fk
    end
    if steps and #steps == 0 then steps = nil end
  end
  local hw = max(0, num(f.o.hw, 0))
  local reach = hw + M.P_MAX
  local n = floor(2 * reach / M.SPACING + 1e-6) + 1
  local cells = {}
  for i = 1, n do cells[i] = {lat = -reach + (i - 1) * M.SPACING} end
  local rng = opts.rng or math.random
  local u = num(rng(), 0.5)
  u = min(1, max(0, u)) * 2 * M.JITTER - M.JITTER
  local u2 = u < 0 and u + M.INTERLEAVE or u - M.INTERLEAVE
  return {id = cl.id, sF = sF, frame = f, stepFrames = steps, cells = cells, jitter = {u, u2}, round = 1,
    idx = 1, rounds = 0, nSteps = 0, state = "probing", rays = 0}
end

-- World point of frame point p at lat, height z.
local function at(p, lat)
  return p.x + lat * p.ty, p.y - lat * p.tx
end

-- The rays' line at lat in frame fr: the front ray's chord a -> m and on
-- it o' (at uo) and b' (at ub), so the back ray b' -> o' lies on the front
-- ray's line. A thin obstacle (a pole) grazed by one ray is grazed by the
-- other: 0.3.3's back chord b -> o, between the frame's own points, lay
-- apart from the front chord in a bend (R 300: 2.5 cm at the face, R 30:
-- 25 cm), so a pole's edge cell could be hit from the front only and the
-- pole read as long (0.3.6 8.5, test_vown_evade (d) with EVSEED 2). Off the
-- chord's ends b' leaves the road's arc by the chord's sagitta at most
-- (R 30: 0.7 m on a length step), where only a back face beyond the step's
-- end is looked for.
local function line(fr, lat)
  local ax, ay = at(fr.a, lat)
  local mx, my = at(fr.m, lat)
  local front = fr.um - fr.ua
  local wo, wb = (fr.uo - fr.ua) / front, (fr.ub - fr.ua) / front
  return ax, ay, mx, my, ax + (mx - ax) * wo, ay + (my - ay) * wo, ax + (mx - ax) * wb, ay + (my - ay) * wb
end

-- A cell's two surface rays in frame fr at lat (at a and b'): the
-- corrections (ground - navZ), or nil (a dead cell: unknown) when either
-- misses.
local function surface(fr, lat, cast)
  local ax, ay, _, _, _, _, bx, by = line(fr, lat)
  local ga, gb = ground(cast, ax, ay, fr.a.z), ground(cast, bx, by, fr.b.z)
  if not (ga and gb) then return nil end
  local ca, cb = ga - fr.a.z, gb - fr.b.z
  if abs(ca - cb) > M.SURF_JUMP then
    local lo = min(ca, cb)
    ca, cb = lo, lo
  end
  return ca, cb
end

-- The rays at lat in frame fr over the heights (surface corrections ca, cb):
-- the nearest front face uF (front ray a -> m) and the farthest back face uB
-- (back ray b' -> o', see line) as offsets from sF, or nil, and the rays cast.
local function castRays(fr, lat, ca, cb, cast)
  local ax, ay, mx, my, ox, oy, bx, by = line(fr, lat)
  local span = fr.ub - fr.ua
  local function z(p, u) return p.z + ca + (cb - ca) * (u - fr.ua) / span end
  local za, zo, zm, zb = z(fr.a, fr.ua), z(fr.o, fr.uo), z(fr.m, fr.um), z(fr.b, fr.ub)
  local front, back = fr.um - fr.ua, fr.ub - fr.uo
  local uF, uB, rays = nil, nil, 0
  for _, h in ipairs(M.HEIGHTS) do
    local t = segment(cast, ax, ay, za + h, mx, my, zm + h)
    if t then
      local u = fr.ua + front * t
      if not uF or u < uF then uF = u end
    end
    t = segment(cast, bx, by, zb + h, ox, oy, zo + h)
    if t then
      local u = fr.ub - back * t
      if not uB or u > uB then uB = u end
    end
    rays = rays + 2
  end
  return uF, uB, rays
end

-- One cell in the current round: returns the rays cast.
local function castCell(pb, cell, cast)
  if cell.dead then return 0 end
  local rays = 0
  if not cell.ca then
    cell.ca, cell.cb = surface(pb.frame, cell.lat, cast)
    rays = 2
    if not cell.ca then
      cell.dead = true
      return rays
    end
  end
  local uF, uB, n = castRays(pb.frame, cell.lat + pb.jitter[pb.round], cell.ca, cell.cb, cast)
  -- round 1's line, the length steps' too: its front ray starts before the
  -- face (free, as the whole probe takes it) and sees it free up to its hit,
  -- or to its end without hits (a back hit alone: it may start inside)
  if pb.round == 1 then cell.vf1 = uF or (not uB and pb.frame.um or nil) end
  if uF then
    cell.occ = true
    if not cell.uF or uF < cell.uF then cell.uF = uF end
  end
  if uB then
    cell.occ = true
    if not cell.uB or uB > cell.uB then cell.uB = uB end
  end
  cell.cast = (cell.cast or 0) + 1
  return rays + n
end

-- Contiguous occupied cells as runs with their own faces and length. A long
-- run is `lengthy` when a cell's length made it long (the length probe can
-- measure it) and `unseen` when no cell of it was hit in front.
local function buildRuns(cells)
  local runs, run, last = {}, nil, nil
  for _, cell in ipairs(cells) do
    if cell.occ then
      if not (run and cell.lat - last <= 1.01 * M.SPACING) then
        run = {lo = cell.lat, long = false}
        runs[#runs + 1] = run
      end
      run.hi, last = cell.lat, cell.lat
      local f, b = cell.uF or cell.uB, cell.uB or cell.uF
      if not run.sFront or f < run.sFront then run.sFront = f end
      if not run.sBack or b > run.sBack then run.sBack = b end
      if (cell.uB and cell.uB > M.EXT_MAX) or (cell.uF and not cell.uB) then run.long, run.lengthy = true, true end
      if cell.uF then run.seenFront = true end
    end
  end
  -- A run hit only from behind: every front ray started inside it (the
  -- confirmed hit was on its top, more than BEFORE past its front face), so
  -- its front lies before the frame, unseen: not passed.
  for _, r in ipairs(runs) do
    if not r.seenFront then r.long, r.unseen = true, true end
    r.seenFront = nil
  end
  return runs
end

-- Length probe (0.3.6 8.5) ---------------------------------------------------

-- A cell's state on a length step from its rays ms ({uF, uB} | {dead}),
-- prev (it continued past the previous step's end) and freeStart (its front
-- ray started where its line is verified free, see evaluate): "cont", why
-- (occupied up to the step's end and beyond), "end", e (occupied up to its
-- back face e), "free" or "unk" (no ground). Unknown is never free and
-- nothing is guessed: a back face beyond the step's end ("back") or a front
-- face whose back the back ray did not see ("front": it started inside, a
-- second solid touching the first at its back face too) continues; both
-- rays without a hit continue what continued ("weak": they started inside
-- a solid) - a back face seen on an earlier step is no end then (0.3.6
-- review 4: the rays of a tapering obstacle start inside its narrower part,
-- beyond the wide part's back face). Only a front ray from a verified free
-- start that sees nothing shows the line free (the cell continued on
-- another lateral line: a base round's jitter, a grazed edge).
local function classify(ms, prev, fr, freeStart)
  if not ms or ms.dead then return "unk" end
  local uF, uB = ms.uF, ms.uB
  -- the previous step saw everything with a front face before u0 end there
  if uF and uF < fr.u0 - EPS and not prev then uF = nil end
  if uB and uB > fr.um + EPS then return "cont", "back" end
  if uF and (not uB or uF > uB - M.JOINT) then return "cont", "front" end
  if uB then return "end", uB end
  if prev and not freeStart then return "cont", "weak" end
  return "free"
end

local function finish(pb)
  pb.state = "done"
  local ext = pb.ext
  pb.ext = nil
  if ext then
    for _, r in ipairs(ext.runs) do
      local run = r.run
      run.long = r.long == true
      run.sBack = max(run.sBack, r.sBack)
      if #r.steps > 0 then run.steps = r.steps end
      -- its own connected cells: a neighbour within LONG_SIDE widens a
      -- step's interval (the cut), never the run (the own run by the hit)
      run.lo, run.hi = r.oLo, r.oHi
      run.unboundedL, run.unboundedR = r.unbL == true, r.unbR == true
    end
  end
  for _, cell in ipairs(pb.cells) do
    if cell.occ or cell.xOcc then
      cell.state = "occ"
    elseif cell.cast == 2 and not cell.xUnk then
      cell.state = "free"
    else
      cell.state = "unk"
    end
  end
  for _, run in ipairs(pb.runs) do
    run.len = run.sBack - run.sFront
    run.unboundedL, run.unboundedR = run.unboundedL == true, run.unboundedR == true
    -- an unbounded side: every cell beyond the run on it is occupied
    for _, cell in ipairs(pb.cells) do
      if (run.unboundedL and cell.lat < run.lo) or (run.unboundedR and cell.lat > run.hi) then cell.state = "occ" end
    end
  end
end

-- The next length step for the runs still going, or done.
local function nextStep(pb)
  local ext = pb.ext
  local list, seen = {}, {}
  for _, r in ipairs(ext.runs) do
    if r.active then
      r.wLo, r.wHi = r.lo - M.LONG_SIDE - 1e-6, r.hi + M.LONG_SIDE + 1e-6
      for i, cell in ipairs(pb.cells) do
        if not seen[i] and cell.lat >= r.wLo and cell.lat <= r.wHi then
          seen[i] = true
          list[#list + 1] = i
        end
      end
    end
  end
  if #list == 0 then return finish(pb) end
  table.sort(list)
  ext.k = ext.k + 1
  pb.nSteps = ext.k
  ext.list, ext.idx, ext.meas = list, 1, {}
end

-- Step ext.k done, for each going run: the run on the step is the occupied
-- cells connected to its previous interval (so a guard rail within
-- LONG_SIDE does not carry a parked lorry beside it on to LONG_MAX); it
-- continues while one of them does, and a side is unbounded when they reach
-- the edge of the probed side area (nothing beyond was measured over the
-- length). The step's interval (its footprint quad) is every occupied cell
-- of the side area: a neighbour there is never left out of the cut.
local function evaluate(pb)
  local ext = pb.ext
  local fr = pb.stepFrames[ext.k]
  local first = ext.k == 1
  local st, ends, occ = {}, {}, {}
  for _, i in ipairs(ext.list) do
    local ms, vf = ext.meas[i], ext.vf[i]
    local freeStart = vf ~= nil and vf >= fr.ua - EPS
    local a, b = classify(ms, ext.prev[i], fr, freeStart)
    st[i] = a
    if a == "end" then ends[i] = b end
    -- the line stays verified free up to the front hit (or the ray's end)
    -- only from a verified free start: a ray starting inside sees nothing
    if freeStart and not ms.dead then ext.vf[i] = ms.uF or fr.um end
    occ[i] = st[i] == "cont" or st[i] == "unk" or (st[i] == "end" and ends[i] > fr.u0 + EPS)
    local cell = pb.cells[i]
    if occ[i] then cell.xOcc = true elseif st[i] == "unk" then cell.xUnk = true end
  end
  local join = 1.01 * M.SPACING
  for _, r in ipairs(ext.runs) do
    if r.active then
      local w = {}
      for _, i in ipairs(ext.list) do
        local lat = pb.cells[i].lat
        if lat >= r.wLo and lat <= r.wHi then w[#w + 1] = i end
      end
      -- the connected cells: seeds in the previous interval, grown both ways
      local inC = {}
      for j, i in ipairs(w) do
        local lat = pb.cells[i].lat
        inC[j] = occ[i] and lat >= r.lo - join and lat <= r.hi + join
      end
      for j = 2, #w do
        if not inC[j] and occ[w[j]] and inC[j - 1] and pb.cells[w[j]].lat - pb.cells[w[j - 1]].lat <= join then
          inC[j] = true
        end
      end
      for j = #w - 1, 1, -1 do
        if not inC[j] and occ[w[j]] and inC[j + 1] and pb.cells[w[j + 1]].lat - pb.cells[w[j]].lat <= join then
          inC[j] = true
        end
      end
      local cLo, cHi, lo, hi, cont, unclear, eMax, eNear = nil, nil, nil, nil, false, false, nil, nil
      for j, i in ipairs(w) do
        local lat = pb.cells[i].lat
        if occ[i] then lo, hi = lo and min(lo, lat) or lat, hi and max(hi, lat) or lat end
        if inC[j] then
          cLo, cHi = cLo and min(cLo, lat) or lat, cHi and max(cHi, lat) or lat
          -- every continuing cell carries the run on: a neighbour that ends
          -- here proves nothing of it (0.3.6 review 4)
          if st[i] == "cont" then cont = true end
          if st[i] == "unk" and ext.prev[i] then unclear = true end
          if ends[i] then eMax = max(eMax or ends[i], ends[i]) end
        elseif ends[i] and lat >= r.lo - join and lat <= r.hi + join then
          eNear = max(eNear or ends[i], ends[i])
        end
      end
      r.active = false
      if unclear then
        r.long = true -- a continuing cell lost its ground: not measured
      elseif not cLo then
        -- nothing of it on the step: on step 1 a run before the face that
        -- ended there (its back now seen); later its continuation is lost
        if first and eNear then r.sBack = eNear else r.long = true end
      else
        local u0 = first and min(r.run.sFront, fr.u0) or fr.u0
        local u1 = cont and fr.um or max(fr.u0, eMax or fr.u0)
        if first then lo, hi = min(lo, r.run.lo), max(hi, r.run.hi) end
        r.steps[#r.steps + 1] = {u0 = u0, u1 = u1, lo = lo, hi = hi}
        r.lo, r.hi, r.sBack = cLo, cHi, u1
        r.oLo, r.oHi = min(r.oLo, cLo), max(r.oHi, cHi)
        r.unbL, r.unbR = r.unbL or inC[1] == true, r.unbR or inC[#w] == true
        if cont then
          if ext.k >= #pb.stepFrames then r.long = true else r.active = true end -- beyond LONG_MAX
        end
      end
    end
  end
  local prev = {}
  for _, i in ipairs(ext.list) do prev[i] = st[i] == "cont" end
  ext.prev = prev
end

-- Starts the length probe after the base rounds, or finishes.
local function finishBase(pb)
  pb.runs = buildRuns(pb.cells)
  local runs = {}
  if pb.stepFrames then
    for _, run in ipairs(pb.runs) do
      if run.lengthy and not run.unseen then
        runs[#runs + 1] = {run = run, lo = run.lo, hi = run.hi, oLo = run.lo, oHi = run.hi, sBack = run.sBack,
          steps = {}, active = true}
      end
    end
  end
  if #runs == 0 then return finish(pb) end
  -- continuing past the base frame: occupied and not seen ending within it;
  -- each cell's line verified free up to vf from round 1 (the steps cast on
  -- its line, lat + jitter[1])
  local prev, vf = {}, {}
  for i, cell in ipairs(pb.cells) do
    prev[i] = cell.occ == true and not (cell.uB and cell.uB <= M.EXT_MAX)
    vf[i] = cell.vf1
  end
  pb.ext = {k = 0, runs = runs, prev = prev, vf = vf}
  nextStep(pb)
end

-- One cell of the current length step: returns the rays cast.
local function extendCell(pb, cast)
  local ext = pb.ext
  local i = ext.list[ext.idx]
  local fr = pb.stepFrames[ext.k]
  local cell = pb.cells[i]
  local ms, rays = {}, 2
  local ca, cb = surface(fr, cell.lat, cast)
  if ca then
    local n
    ms.uF, ms.uB, n = castRays(fr, cell.lat + pb.jitter[1], ca, cb, cast)
    rays = rays + n
  else
    ms.dead = true
  end
  ext.meas[i] = ms
  ext.idx = ext.idx + 1
  if ext.idx > #ext.list then
    evaluate(pb)
    nextStep(pb)
  end
  return rays
end

-- Runs cell steps while budget > 0; returns the rays cast.
function M.stepCell(pb, cast, budget)
  local used = 0
  while pb.state == "probing" and budget - used > 0 do
    if pb.ext then
      used = used + extendCell(pb, cast)
    else
      local cell = pb.cells[pb.idx]
      if cell then used = used + castCell(pb, cell, cast) end
      pb.idx = pb.idx + 1
      if pb.idx > #pb.cells then
        pb.rounds = pb.round
        if pb.round >= 2 then finishBase(pb) else pb.round, pb.idx = 2, 1 end
      end
    end
  end
  pb.rays = pb.rays + used
  return used
end

-- The frozen frame on another window: {shift, s} (lat and s of the frame
-- origin there) or nil when it does not project.
function M.mapCell(pb, path)
  if type(path) ~= "table" then return nil end
  local o = pb.frame.o
  local pr = P.project(path, o.x, o.y, nil, o.z)
  if not (finite(pr.lat) and finite(pr.s)) then return nil end
  return {shift = pr.lat, s = pr.s}
end

-- The result on the window given by map ({shift, s}); hitLat = the
-- cluster's confirmed face on that window. Cells, runs and faces only when
-- done and mapped. Without an own run the face is the frame origin and the
-- length is taken as EXT_MAX. A run: {lo, hi, sFront, sBack, len, long,
-- unboundedL, unboundedR, steps = nil | {{sFront, sBack, lo, hi}, ...}}
-- (the length probe's steps, each with every occupied cell of its side
-- area; the run's lo / hi = its own connected cells over the steps, so a
-- neighbour beside it does not take over the own run). The result's sFront / sBack / len / long / steps are
-- the own run's; nSteps = the length steps probed.
function M.cellResult(pb, map, hitLat)
  local r = {id = pb.id, state = pb.state, rounds = pb.rounds}
  if pb.state ~= "done" then return r end
  r.mapped = map ~= nil
  r.nSteps = pb.nSteps
  if not map then return r end
  local cells, runs = {}, {}
  for i, cell in ipairs(pb.cells) do cells[i] = {lat = cell.lat + map.shift, state = cell.state} end
  local own, ownD = nil, M.OWN_GAP
  local h = finite(hitLat) and hitLat - map.shift or nil
  for i, run in ipairs(pb.runs) do
    local steps = nil
    if run.steps then
      steps = {}
      for k, st in ipairs(run.steps) do
        steps[k] = {sFront = map.s + st.u0, sBack = map.s + st.u1, lo = st.lo + map.shift, hi = st.hi + map.shift}
      end
    end
    runs[i] = {lo = run.lo + map.shift, hi = run.hi + map.shift, sFront = map.s + run.sFront,
      sBack = map.s + run.sBack, len = run.len, long = run.long, unboundedL = run.unboundedL,
      unboundedR = run.unboundedR, steps = steps}
    if h then
      local d = max(0, run.lo - h, h - run.hi)
      if d <= ownD then own, ownD = runs[i], d end
    end
  end
  r.cells, r.runs = cells, runs
  r.hits = h and {hitLat} or {}
  r.own = own ~= nil
  if own then
    r.sFront, r.sBack, r.len, r.long, r.steps = own.sFront, own.sBack, own.len, own.long, own.steps
  else
    r.sFront, r.sBack, r.len, r.long = map.s, map.s + M.EXT_MAX, M.EXT_MAX, false
  end
  return r
end

-- Ground probe --------------------------------------------------------------

-- New ground probe for line (world points {x, y, z} in driving order) and the
-- car's half-width. opts.rng for the obstacle scan; opts.swept = m (>= 0,
-- optional): the swept-width probe (docs/v0.3.6-line-plan.md 10.8, the
-- shoulder strip of fearless/cons) - instead of the five rays per sample
-- (edges, wheel tracks, centre) one downward ray on every lengthwise line
-- of an even spacing <= SWEPT_SPACING across halfWidth + swept on each
-- side, with the same height, step and slope limits (the step also between
-- neighbouring lines); opts.kerb (with swept) adds the low chords between
-- the ground points (KERB_H: a shoulder side opened where the road has no
-- room, fearless/cons kerbProbe); without swept the probe is the 0.3.3 one
-- unchanged. opts.refStep (m > 0, optional; 0.4.8 fix M): the road
-- reference of a probe without swept is the centre ground every refStep
-- along the line (the line's z, a chord between sparse window nodes, lies
-- up to ~0.45 m off a rolling road between them), not only at its ends; a
-- swept probe keeps the ends. Returns nil for bad input.
-- (q107) Package 2: for each fit result, give its points nav z and set
-- bl/br to turnEnv's eL/eR + 0.15 m (absolute distances from the line).
-- Set sl/sr to the full survey distances minus halfWidth, with survey
-- distances >= bl/br. Call groundProbe(runId, key, line,
-- {swept = 0, kerb = true, scanSwept = true, crawl = true}) and forward
-- crawl in vobstacle.groundProbe's opts to newGround. Poll groundResult
-- before trying another candidate. For the approach turn, also set bl/br
-- from the body envelope before widening sl/sr, keep the full widths in
-- r.bands, and omit crawl. Direct callers use newGround(line, halfWidth,
-- opts), then stepGround(gp, cast, budget) and groundResult(gp).
-- (q134c) opts.over (m > 0, with crawl): the crawl may pass over a static
-- obstacle whose measured top is at most over; groundResult reports top.
function M.newGround(line, halfWidth, opts)
  opts = opts or {}
  if type(line) ~= "table" or not (finite(halfWidth) and halfWidth > 0) then return nil end
  if opts.swept ~= nil and not (finite(opts.swept) and opts.swept >= 0) then return nil end
  if opts.refStep ~= nil and not (finite(opts.refStep) and opts.refStep > 0) then return nil end
  local src, cum = {}, {}
  for i = 1, #line do
    local p = line[i]
    if type(p) ~= "table" or not (finite(p.x) and finite(p.y) and finite(p.z)) then return nil end
    local last = src[#src]
    local d = last and sqrt((p.x - last.x) ^ 2 + (p.y - last.y) ^ 2) or 0
    if not last or d > 1e-6 then
      src[#src + 1] = p
      cum[#src] = last and cum[#src - 1] + d or 0
    end
  end
  if #src < 2 then return nil end
  -- (0.4.5 PG fix 2: line points may carry their own swept pads sl / sr,
  -- m >= 0, interpolated along the line in place of opts.sweptL / sweptR)
  local own = opts.swept ~= nil
  for i = 1, #src do
    local p = src[i]
    if not (finite(p.sl) and p.sl >= 0 and finite(p.sr) and p.sr >= 0) then own = false break end
  end
  -- (q107) A complete pair of body limits on every point enables the split.
  local body = opts.swept ~= nil
  for _, p in ipairs(src) do
    if not (finite(p.bl) and p.bl > 0 and finite(p.br) and p.br > 0) then body = false break end
  end
  local total = cum[#src]
  local n = max(1, ceil(total / M.GROUND_STEP - 1e-9))
  local step = total / n
  local pts, seg = {}, 1
  for k = 0, n do
    local s = k == n and total or k * step
    while seg < #src - 1 and cum[seg + 1] < s do seg = seg + 1 end
    local a, b = src[seg], src[seg + 1]
    local len = cum[seg + 1] - cum[seg]
    local t = len > EPS and min(1, max(0, (s - cum[seg]) / len)) or 0
    pts[k + 1] = {s = s, x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t}
    if own then
      pts[k + 1].wl = halfWidth + a.sl + (b.sl - a.sl) * t
      pts[k + 1].wr = halfWidth + a.sr + (b.sr - a.sr) * t
    end
    if body then
      pts[k + 1].bl = a.bl + (b.bl - a.bl) * t
      pts[k + 1].br = a.br + (b.br - a.br) * t
    end
  end
  for i = 1, #pts do
    local a, b = pts[max(1, i - 1)], pts[min(#pts, i + 1)]
    local tx, ty = b.x - a.x, b.y - a.y
    local l = sqrt(tx * tx + ty * ty)
    pts[i].tx, pts[i].ty = tx / l, ty / l
  end
  local lanes = ceil(2 * (halfWidth + M.SCAN_MARGIN) / M.SPACING - 1e-9)
  local offs = nil
  if opts.swept ~= nil then
    -- (opts.sweptL / sweptR, m >= 0: a side's own swept pad in its place,
    -- 0.4.5 PG fix: the car's envelope on a wide turn's arc)
    local wl, wr = halfWidth + opts.swept, halfWidth + opts.swept
    if finite(opts.sweptL) and opts.sweptL >= 0 then wl = halfWidth + opts.sweptL end
    if finite(opts.sweptR) and opts.sweptR >= 0 then wr = halfWidth + opts.sweptR end
    if own then
      wl, wr = 0, 0
      for _, p in ipairs(pts) do wl, wr = max(wl, p.wl), max(wr, p.wr) end
    end
    if body then
      -- (q107) Anchor lines on both body edges. Keep each band's line count
      -- fixed so longitudinal pairs follow the same band as the widths vary.
      local left, inside, right = 0, 0, 0
      for _, p in ipairs(pts) do
        p.wl, p.wr = max(p.wl or wl, p.bl), max(p.wr or wr, p.br)
        left = max(left, p.wl - p.bl)
        inside = max(inside, p.bl + p.br)
        right = max(right, p.wr - p.br)
      end
      left = ceil(left / M.SWEPT_SPACING - EPS)
      inside = max(1, ceil(inside / M.SWEPT_SPACING - EPS))
      right = ceil(right / M.SWEPT_SPACING - EPS)
      for _, p in ipairs(pts) do
        local row = {}
        for k = 0, left - 1 do row[#row + 1] = -p.wl + (p.wl - p.bl) * k / left end
        row[#row + 1] = -p.bl
        for k = 1, inside - 1 do row[#row + 1] = -p.bl + (p.bl + p.br) * k / inside end
        row[#row + 1] = p.br
        for k = 1, right do row[#row + 1] = p.br + (p.wr - p.br) * k / right end
        p.offs = row
        p.firstBody, p.lastBody = left + 1, left + inside + 1
      end
      offs = pts[1].offs
    else
      local m = ceil((wl + wr) / M.SWEPT_SPACING - 1e-9)
      offs = {}
      for k = 0, m do offs[k + 1] = -wl + (wl + wr) * k / m end
      -- (per sample: the same lines, spread over that sample's width)
      if own then
        for _, p in ipairs(pts) do
          p.offs = {}
          for k = 0, m do p.offs[k + 1] = -p.wl + (p.wl + p.wr) * k / m end
        end
      end
    end
  end
  -- the reference samples (pts indices): the ends, or every refStep
  -- (refAt: pts index -> its reference number)
  local refs, refAt = {1, #pts}, nil
  if opts.refStep ~= nil and offs == nil then
    local nr = max(1, ceil(total / opts.refStep - 1e-9))
    refs, refAt = {}, {}
    for j = 0, nr do
      local idx = floor(j * n / nr + 0.5) + 1
      if idx ~= refs[#refs] then
        refs[#refs + 1] = idx
        refAt[idx] = #refs
      end
    end
  end
  return {state = "probing", phase = "ref", pts = pts, length = total, step = step, half = halfWidth,
    i = 1, rays = 0, lanes = lanes, rng = opts.rng, surface = {}, scanFrom = 0, offs = offs,
    kerb = offs ~= nil and opts.kerb == true, scanSwept = (own or body) and opts.scanSwept,
    crawl = offs ~= nil and opts.crawl == true or nil, -- (q107)
    -- (q134c) opts.over: finite positive m, only with the swept crawl probe
    over = offs ~= nil and opts.crawl == true and finite(opts.over) and opts.over > 0 and opts.over or nil,
    refs = refs, refAt = refAt, refS = {}, refC = {}, rj = 1}
end

-- (q134c) A height / step / slope difference d = a - b of two dz values
-- passes while |d| <= lim. In the over mode (gp.over) a rise to an obstacle
-- top also passes: the lower side must stay within -lim (no ditch beside the
-- obstacle) and the difference within gp.over + lim. The higher side's dz is
-- already limited to gp.over by the height check, which runs first.
function M.overPass(gp, a, b, lim)
  local d = abs(a - b)
  if d <= lim then return true end
  return gp.over ~= nil and min(a, b) >= -lim and d <= gp.over + lim
end

-- at (optional): the failing sample of a height / step / slope reject -
-- {s along the line, k the ray (line) index, dz its ground - zRef, d the
-- failing difference, zRef} (0.4.8 fix M: the reject event's height_*).
local function reject(gp, reason, at)
  gp.state, gp.phase, gp.ok, gp.reason, gp.at = "done", "done", false, reason, at
end

local function failAt(p, k, dz, d, zRef, kind, off)
  local at = {s = p.s, k = k, dz = dz[k], d = d, zRef = zRef}
  if off then -- (q107) Swept probe diagnostics for the body/crawl options.
    at.off, at.bodyLimit, at.dzRow = off, off < 0 and p.bl or p.br, dz
    at.x, at.y, at.kind = p.x + off * p.ty, p.y - off * p.tx, kind
  end
  return at
end

-- The road reference height under sample p: the line's z plus the ground
-- correction (ground - z) interpolated between the reference samples around
-- it (the line's ends, or every opts.refStep). Samples come in s order;
-- the reference ahead of p is known (groundStep's "ref" phase, sample's
-- look-ahead).
local function refZ(gp, p)
  local rs, rc, j = gp.refS, gp.refC, gp.rj
  while j < #rs - 1 and rs[j + 1] < p.s do j = j + 1 end
  gp.rj = j
  local span = rs[j + 1] - rs[j]
  return p.z + rc[j] + (rc[j + 1] - rc[j]) * (span > EPS and (p.s - rs[j]) / span or 0)
end

-- Interpolated resampled point at s (for the obstacle scan).
local function lineAt(gp, s)
  local pts = gp.pts
  local i = min(#pts - 1, max(1, floor(s / gp.step) + 1))
  local a, b = pts[i], pts[i + 1]
  local t = min(1, max(0, (s - a.s) / max(EPS, b.s - a.s)))
  local tx, ty = a.tx + (b.tx - a.tx) * t, a.ty + (b.ty - a.ty) * t
  local l = sqrt(tx * tx + ty * ty)
  if l < EPS then tx, ty, l = a.tx, a.ty, 1 end
  return {x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t,
    tx = tx / l, ty = ty / l}
end

-- Sample i of a swept-width probe (opts.swept): one downward ray per line
-- (gp.offs, left to right) and the terrain checks. Returns the rays cast.
local function sampleSwept(gp, cast)
  local p = gp.pts[gp.i]
  local offs = p.offs or gp.offs
  local m = #offs
  local first, last = p.firstBody or 1, p.lastBody or m -- (q107)
  local maxStep = gp.crawl and CRAWL_STEP or M.MAX_STEP
  local maxSlope = gp.crawl and CRAWL_SLOPE or M.MAX_SLOPE
  local zRef = refZ(gp, p)
  local dz = {}
  local function fail(reason, k, d, kind)
    reject(gp, reason, failAt(p, k, dz, d, zRef, kind, (p.bl or gp.crawl) and offs[k] or nil))
  end
  for k = 1, m do
    local g = ground(cast, p.x + offs[k] * p.ty, p.y - offs[k] * p.tx, p.z)
    if not g then
      if p.bl or gp.crawl then fail("no_ground", k) else reject(gp, "no_ground") end
      return k
    end
    dz[k] = g - zRef
    if gp.over then gp.top = max(gp.top or 0, dz[k]) end -- (q134c)
  end
  for k = 1, m do
    local lim = M.dzMax(offs[k])
    -- (q134c) over mode: a rise passes up to gp.over (never less than the normal limit)
    if gp.over and dz[k] > 0 then lim = max(lim, gp.over) end
    if abs(dz[k]) > lim then fail("height", k, dz[k]) return m end
  end
  local p1, p2 = gp.dz1, gp.dz2
  for k = 1, m do
    -- (q107) Outside the body, tolerate lips but still reject a sudden
    -- drop or rise beyond the centre's absolute height allowance.
    local along = k >= first and k <= last and maxStep or M.MAX_DZ
    local across = k >= first and k < last and maxStep or M.MAX_DZ
    if p1 and not M.overPass(gp, dz[k], p1[k], along) then
      fail("step", k, dz[k] - p1[k], "along")
      return m
    end
    if k < m and not M.overPass(gp, dz[k + 1], dz[k], across) then
      fail("step", k, dz[k + 1] - dz[k], "across")
      return m
    end
  end
  if p2 then
    local rise = maxSlope * 2 * M.GROUND_STEP
    for k = first, last do
      if not M.overPass(gp, dz[k], p2[k], rise) then fail("slope", k, dz[k] - p2[k], "along") return m end
    end
  end
  local crossRise = maxSlope * (offs[last] - offs[first])
  if gp.crawl then crossRise = max(crossRise, maxStep) end
  if not M.overPass(gp, dz[first], dz[last], crossRise) then
    fail("slope", first, dz[first] - dz[last], "across")
    return m
  end
  if not gp.kerb then
    gp.dz2, gp.dz1 = p1, dz
    return m
  end
  -- The low chords (KERB_H): m - 1 across, m along (from the previous
  -- sample). Cheaper than downward rays dense enough for a 10 cm kerb
  -- (<= 8 cm both across and along: ~5 x the lines and ~6 x the samples),
  -- and they follow the measured ground, so a slope or camber within the
  -- limits never cuts them.
  local gs, rays, hk = {}, m, gp.crawl and CRAWL_STEP or M.KERB_H
  if gp.over then hk = gp.over + M.OVER_KERB end -- (q134c) a chord over a box top must not refuse the box
  for k = 1, m do
    gs[k] = {x = p.x + offs[k] * p.ty, y = p.y - offs[k] * p.tx, z = zRef + dz[k] + hk}
  end
  for k = first, last - 1 do
    local a, b = gs[k], gs[k + 1]
    rays = rays + 1
    if segment(cast, a.x, a.y, a.z, b.x, b.y, b.z) then
      if p.bl or gp.crawl then fail("kerb", k, nil, "across") else reject(gp, "kerb") end
      return rays
    end
  end
  local prev = gp.gs1
  if prev then
    for k = first, last do
      local a, b = prev[k], gs[k]
      rays = rays + 1
      if segment(cast, a.x, a.y, a.z, b.x, b.y, b.z) then
        if p.bl or gp.crawl then fail("kerb", k, nil, "along") else reject(gp, "kerb") end
        return rays
      end
    end
  end
  gp.dz2, gp.dz1, gp.gs1 = p1, dz, gs
  return rays
end

-- Sample i: five downward rays and the terrain checks. Returns the rays cast.
local function sample(gp, cast)
  if gp.offs then return sampleSwept(gp, cast) end
  local p = gp.pts[gp.i]
  local h = gp.half
  -- (opts.refStep: on an inner reference sample the centre ray is the
  -- reference's own, already cast; instead the next reference ahead is
  -- cast, so the rays per sample stay five)
  local q = gp.refAt and gp.refAt[gp.i]
  local known = nil
  if q and q >= 2 and q < #gp.refs then
    local r = gp.pts[gp.refs[q + 1]]
    local g = ground(cast, r.x, r.y, r.z)
    if not g then
      reject(gp, "no_ground")
      return 1
    end
    gp.refS[q + 1], gp.refC[q + 1] = r.s, g - r.z
    known = p.z + gp.refC[q]
  end
  local zRef = refZ(gp, p)
  -- left edge, left track, right track, right edge, centre
  local offs = {-h, -M.TRACK * h, M.TRACK * h, h, 0}
  local dz = {}
  for k = 1, 5 do
    local x, y = p.x + offs[k] * p.ty, p.y - offs[k] * p.tx
    local g = k == 5 and known or ground(cast, x, y, p.z)
    if not g then
      reject(gp, "no_ground")
      return k
    end
    dz[k] = g - zRef
  end
  for k = 1, 5 do
    if abs(dz[k]) > M.dzMax(offs[k]) then reject(gp, "height", failAt(p, k, dz, dz[k], zRef)) return 5 end
  end
  local p1, p2 = gp.dz1, gp.dz2
  if p1 then
    for k = 1, 5 do
      if abs(dz[k] - p1[k]) > M.MAX_STEP then reject(gp, "step", failAt(p, k, dz, dz[k] - p1[k], zRef)) return 5 end
    end
  end
  if abs(dz[1] - dz[2]) > M.MAX_STEP then reject(gp, "step", failAt(p, 1, dz, dz[1] - dz[2], zRef)) return 5 end
  if abs(dz[4] - dz[3]) > M.MAX_STEP then reject(gp, "step", failAt(p, 4, dz, dz[4] - dz[3], zRef)) return 5 end
  if abs(dz[2] + dz[3] - 2 * dz[5]) > M.MAX_STEP then
    reject(gp, "step", failAt(p, 5, dz, dz[2] + dz[3] - 2 * dz[5], zRef))
    return 5
  end
  if p2 then
    -- two samples back: the 1 m baseline (the spacing is at most GROUND_STEP)
    local rise = M.MAX_SLOPE * 2 * M.GROUND_STEP
    for k = 1, 5 do
      if abs(dz[k] - p2[k]) > rise then reject(gp, "slope", failAt(p, k, dz, dz[k] - p2[k], zRef)) return 5 end
    end
  end
  if abs(dz[1] - dz[4]) > M.MAX_SLOPE * 2 * h then
    reject(gp, "slope", failAt(p, 1, dz, dz[1] - dz[4], zRef))
    return 5
  end
  gp.dz2, gp.dz1 = p1, dz
  return 5
end

-- One atomic step of a ground probe; returns the rays cast.
local function groundStep(gp, cast)
  if gp.phase == "ref" then
    -- the first two references (the ends without opts.refStep); with it
    -- the others one ahead as the samples reach them (sample)
    local miss = false
    for q = 1, 2 do
      local p = gp.pts[gp.refs[q]]
      local g = ground(cast, p.x, p.y, p.z)
      gp.refS[q], gp.refC[q] = p.s, g and g - p.z or 0
      miss = miss or not g
    end
    if miss then reject(gp, "no_ground") return 2 end
    gp.phase = "terrain"
    return 2
  elseif gp.phase == "terrain" then
    local rays = sample(gp, cast)
    if gp.state == "probing" then
      gp.i = gp.i + 1
      if gp.i > #gp.pts then gp.phase = "scan" end
    end
    return rays
  elseif gp.phase == "scan" then
    local from = gp.scanFrom
    local crawl = gp.crawl and gp.scanSwept
    local chunk = crawl and CRAWL_CHUNK or M.SCAN_CHUNK
    local to = min(gp.length, from + chunk)
    if to - from <= 1e-6 then
      gp.state, gp.phase, gp.ok = "done", "done", true
      return 0
    end
    local margin, lanes, half, centre = M.SCAN_MARGIN, gp.lanes, gp.half, 0
    if crawl then
      local wl, wr = 0, 0
      for i = max(1, floor(from / gp.step) + 1), min(#gp.pts, ceil(to / gp.step) + 1) do
        wl, wr = max(wl, gp.pts[i].wl), max(wr, gp.pts[i].wr)
      end
      margin, half, centre = 0, (wl + wr) / 2, (wr - wl) / 2
      lanes = ceil(2 * half / M.SPACING - 1e-9)
    elseif gp.scanSwept then
      -- Include the yawed body's swept width in the static obstacle scan.
      for i = max(1, floor(from / gp.step) + 1), min(#gp.pts, ceil(to / gp.step) + 1) do
        local p = gp.pts[i]
        margin = max(margin, p.wl - gp.half, p.wr - gp.half)
      end
      lanes = ceil(2 * (gp.half + margin) / M.SPACING - 1e-9)
    end
    local hits, stats = O.scan(function(s) return lineAt(gp, s) end, from, to, cast,
      {chunk = chunk, phase = 0, lanes = lanes, heights = crawl and (gp.over and M.OVER_HEIGHTS or CRAWL_HEIGHTS) or M.HEIGHTS, halfWidth = half,
        margin = margin, latCenter = centre, surface = gp.surface, rng = gp.rng})
    gp.scanFrom = to
    if #hits > 0 then
      gp.hits = hits
      reject(gp, "blocked")
    elseif to >= gp.length - 1e-6 then
      gp.state, gp.phase, gp.ok = "done", "done", true
    end
    return stats.rays + stats.surfaceRays
  end
  return 0
end

-- Runs ground steps while budget > 0; returns the rays cast.
function M.stepGround(gp, cast, budget)
  local used = 0
  while gp.state == "probing" and budget - used > 0 do
    used = used + groundStep(gp, cast)
  end
  gp.rays = gp.rays + used
  return used
end

function M.groundResult(gp)
  if gp.state ~= "done" then return {state = "probing"} end
  local at = gp.at
  local hit
  for _, h in ipairs(gp.hits or {}) do
    if not hit or h.s < hit.s then hit = h end
  end
  return {state = "done", ok = gp.ok == true, reason = gp.reason, rays = gp.rays, top = gp.top, -- (q134c)
    hit = hit and {s = hit.s, lat = hit.lat, h = hit.h} or nil,
    -- (q107) Keep the swept probe's optional body/crawl failure details.
    at = at and {s = at.s, k = at.k, dz = at.dz, d = at.d, zRef = at.zRef, len = gp.length,
      off = at.off, bodyLimit = at.bodyLimit, dzRow = at.dzRow, x = at.x, y = at.y, kind = at.kind} or nil}
end

return M
