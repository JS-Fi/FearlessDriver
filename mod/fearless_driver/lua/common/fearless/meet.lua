-- fearless/meet: a moving meeting on a narrow two-way road over a probed
-- shoulder strip (docs/v0.4.2-meet-plan.md 4.2, 8.1, 8.3, 8.7; 0.4.2 9b B3).
-- Pure maths, no game globals; loaded with require("fearless/meet").
--
-- Offsets are fearless/line's: right-positive from the raw route; the own
-- driving side is + (rhd, left-hand traffic: -). "Inner" is towards the
-- oncoming car, "outer" towards the own road edge and the shoulder beyond.
--
--   nearSide(d, len, wid, dpsi, rhd) -> lat
--        the oncoming car's side nearest the own driving side: its body (len
--        x wid, yawed dpsi from the road, fearless/traffic predict's box
--        along the road at its own d) has its corners at d +- (wid / 2
--        |cos dpsi| + len / 2 |sin dpsi|); the larger (rhd: the smaller).
--   inner(o) -> lat
--        the own line's inner bound beside that car: its nearSide + the
--        prediction's uncertainty (o.lat0 + o.rate * o.t, the vehicle
--        guard's growth over the time to the meeting) + o.gap (style.meetGap)
--        + o.halfWidth (the own car's); rhd mirrored. o = {d, len, wid,
--        dpsi, rhd, halfWidth, lat0, rate, t, gap}.
--   holdsLane(tr, rhd, latV, tol) -> vTowards | nil
--        does a tracked oncoming car (fearless/traffic: tr.pr its projection
--        with tx, ty, lf, lb, hw; tr.d, len, wid, byaw or dpsi, vx, vy) hold
--        its lane (0.4.3 L1)? Its near side (nearSide) lies on its own side of
--        the lanes' divider (fearless/lanes divider; 0 without lane counts)
--        and its sideways speed towards the own side (vTowards: the lateral
--        velocity vx ty - vy tx, right-positive; rhd: its negative) is under
--        latV: vTowards (may be negative: moving away), else nil. nil also
--        without the numbers or latV. tol (optional, default 0): the near side
--        may lie up to tol over the divider (a wide car in its own lane).
--   raise(p, lo, hi, mt, rhd) -> lo, hi
--        line.bounds' per-sample step (lane mode, a narrow sample p): on the
--        meeting's stretch [mt.sA, mt.sZ] the inner bound becomes at least
--        mt.inner (+ mt.shift outwards on a candidate build, see widen);
--        marks p.meet. (The slope limit then tapers it in before the stretch
--        and out after it.)
--   widen(pts, lo, hi, mt, hwE, halfWidth, rhd, w, lo0, hi0, kmL, kmR)
--        line.bounds' step after the slope limit: every narrow sample keeps
--        its road bound (p.mroad: hi, rhd: lo, the edge probe's cap and
--        NARROW_EDGE_MARGIN included); one whose corridor is narrower than
--        w (line.LANE_MIN_W) needs the shoulder (p.mneed) when the road's
--        own corridor fits (lo0, hi0: the bounds without the raise, slope
--        limited; nil: always); one whose road corridor is itself closed
--        (e.g. its edges not probed yet) keeps the road's inner bound and
--        is blocked as without a meeting (no shoulder there), unless its own
--        side's bound is the road's own room (p.medge, line.bounds: a road
--        too narrow for the car beside the narrow divider, 0.4.4 P1a): it
--        needs the shoulder where the meeting narrows its corridor (the
--        stretch and its taper), elsewhere it keeps the road's edge w wide,
--        neither blocked nor p.mneed. A candidate build
--        (mt.candidate: the line that is ground-probed) reaches up to
--        mt.shoulder m (missing: 0) beyond the narrowed road half-width hwE
--        (capped at HW_MAX) less the own halfWidth; an accepted strip
--        (mt.strip(pts) -> its lateral profile on pts, {s = {...}, lat =
--        {...}}) up to the strip's line + mt.slack (default SLACK)
--        where it lies off the road (never beyond the candidate's reach),
--        nowhere else (p.mwide: widened), and never past a kerb face (kmL,
--        kmR: per-sample magnitudes, fearless/line's kerb limits, optional;
--        0.4.3 5d: the probed shoulder passes the hw's room, not a kerb).
--        Without a candidate or an accepted strip nothing is widened: the
--        bounds stay within the road's own room. A sample still too narrow is
--        blocked (p.blocked, the car's stop for the meeting: vown
--        narrowStop) with its corridor w wide at the outer bound (never
--        spread about its middle past the road's or the strip's edge, plan
--        8.7).
--   profileAt(pf, s) -> lat | nil
--        a lateral profile {s, lat} at s (linear), nil outside it or where
--        a lateral it needs is missing or not finite.
--   offSpan(pts, rhd, tol, from) -> s0, s1 | nil
--        the first and last s (from s = from on; nil: all) where a built
--        line (p.dev) lies more than tol beyond its road bound p.mroad (not
--        on a road-closed sample): the part the ground probe proves.
--   check(pts, pf, rhd, from, body) -> "ok" | "past" | "deviates" |
--        "ahead", s
--        a line built within an accepted strip (pf: the strip's profile on
--        pts): "past" when a sample needing the shoulder found no strip
--        (blocked, or needing and not widened) or a sample off the road lies
--        beyond the strip's ends, "deviates" when an off-road sample lies
--        more than STRIP_TOL from the strip's line; both mean a new probe.
--        "ahead" is "past" first met at the strip's far end (its last
--        PROBE_PAD or beyond, the line before it ok): the meeting's stretch
--        grew past the window the strip was probed on (vown meetAfterBuild:
--        driven on while far enough ahead, probed again). s: the first such
--        sample's (nil for "ok").
--        Samples before s = from (nil: none) are left out (behind the car).
--        body (m, optional: the car's width + the probe's swept pad + the
--        road's edge margin, line.NARROW_EDGE_MARGIN): an inward deviation
--        counts only where the strip's line lies more than body beyond the
--        road bound. Why one-sided: the swept probe proves the band of the
--        strip's line +- (halfWidth + swept pad); a line inward of it keeps
--        its outer side inside that band, and its inner side lies over the
--        band or over the road up to its accepted edge (mroad + halfWidth +
--        the margin) wherever the band's inner side reaches that edge, i.e.
--        the strip's line lies within body of mroad. Only farther out is
--        there unprobed ground between the road and the band. (The driving
--        builds lie inward of the strip by design: the candidate's inner
--        bound is PROBE_SHIFT out, its stretch longer, its uncertainty
--        older and larger; counting those as deviations re-probed every
--        build.)
local M = {}

local LANES = require("fearless/lanes")
local abs, min, max, cos, sin, huge = math.abs, math.min, math.max, math.cos, math.sin, math.huge

-- m: the inner bound moving more than this since the window was built
-- rebuilds it (plan 8.3)
M.REPLAN = 0.3
-- m: a solution off the road farther than this from the accepted strip's
-- line is ground-probed again (plan 8.1)
M.STRIP_TOL = 0.3
-- m: a rejected meeting is probed again once its point moved this far
-- (world distance; plan 4.2)
M.REJECT_MOVE = 20
-- m of the line on the road before and after its off-road part in the
-- probe: the ground probe takes its height reference at the line's ends
M.PROBE_PAD = 5
-- m: a candidate build's inner bound this far outwards, so the strip's
-- line leaves the driving builds (inner bound up to the strip + slack) a
-- corridor of at least line.LANE_MIN_W, and a line on the inner bound
-- stays within STRIP_TOL of the strip
M.PROBE_SHIFT = 0.25
-- m: a line this little beyond its road bound is still on the road (the
-- solver's tolerance)
M.OFF_TOL = 0.05
-- m: an accepted strip's line may be left by this much towards the
-- shoulder (fearless/cons STRIP_SLACK)
M.SLACK = 0.1
-- m: the road half-width's cap, fearless/line HW_MAX (meet cannot require
-- line: line requires meet)
M.HW_MAX = 6

local function finite(x)
  return type(x) == "number" and x == x and x > -huge and x < huge
end

function M.nearSide(d, len, wid, dpsi, rhd)
  local a = finite(dpsi) and dpsi or 0
  local ext = wid / 2 * abs(cos(a)) + len / 2 * abs(sin(a))
  if rhd then return d - ext end
  return d + ext
end

function M.holdsLane(tr, rhd, latV, tol)
  local pr = type(tr) == "table" and tr.pr
  if not (pr and finite(latV) and finite(pr.tx) and finite(pr.ty) and finite(tr.vx) and finite(tr.vy)) then
    return nil
  end
  local d = finite(tr.d) and tr.d or pr.d
  if not (finite(d) and finite(tr.wid)) then return nil end
  local dpsi = tr.dpsi
  if finite(tr.byaw) and finite(pr.yaw) then dpsi = tr.byaw - pr.yaw end
  local near = M.nearSide(d, finite(tr.len) and tr.len or 4.5, tr.wid, dpsi, rhd)
  local div = LANES.divider(pr.lf, pr.lb, pr.hw, rhd) or 0
  local vd = tr.vx * pr.ty - tr.vy * pr.tx
  local toward = rhd and -vd or vd
  if toward >= latV then return nil end
  -- (tol: its near side may lie this far over the divider, a wide car in its lane)
  local over = finite(tol) and tol > 0 and tol or 0
  if rhd then
    if near < div - over then return nil end
  elseif near > div + over then
    return nil
  end
  return toward
end

function M.inner(o)
  local side = M.nearSide(o.d, o.len, o.wid, o.dpsi, o.rhd)
  local pad = (o.lat0 or 0) + (o.rate or 0) * max(o.t or 0, 0) + (o.gap or 0) + o.halfWidth
  if o.rhd then return side - pad end
  return side + pad
end

-- swerve(o) -> {neg = bound, pos = bound}, pref | nil
--   The own line's free sides beside an oncoming car whose lateral band
--   overlaps the own line (q140a: a car that turned round at a junction
--   and drives at us in our lane; offsets right-positive). o = {d (the
--   car's), len, wid, dpsi, ownD (the own line's offset at the meeting),
--   halfWidth, pad (the clearance the body keeps to the car: uncertainty +
--   style.meetGap), hold (extra m the overlap test allows, default 0), rhd}.
--   nil when the own band, the pad included, clears the car's band. Else the
--   highest offset of a line passing on the left ("neg": the car's left side
--   less pad and halfWidth) and the lowest of one passing on the right
--   ("pos": its right side plus both); pref the side the own line reaches
--   with the shorter shift, the lane the car vacated (rhd: "neg") when they
--   are within SWERVE_TIE.
-- The bounds of a swerve's samples (p.swerve) move this steeply (m sideways per m of s) in place of
-- line.BOUND_SLOPE: the line's own shift is the least-curvature one the band leaves, so a steeper bound ramp only
-- puts the free side's cap close to the meeting and lets the line take all the room before it (1:15 put the
-- ramp's 3 m over 45 m and the line left the car's place too late).
M.SWERVE_SLOPE = 1 / 6
M.SWERVE_TIE = 0.5 -- m: shifts this close are equal; the vacated lane then
function M.swerve(o)
  local a = finite(o.dpsi) and o.dpsi or 0
  local ext = o.wid / 2 * abs(cos(a)) + o.len / 2 * abs(sin(a))
  local pad = (o.pad or 0) + o.halfWidth
  if abs(o.d - o.ownD) >= ext + pad + (o.hold or 0) then return nil end
  local neg, pos = o.d - ext - pad, o.d + ext + pad
  -- the side needing the shorter shift of the own line (a car on the centre line is passed on the own side);
  -- about equal shifts: the lane the car vacated
  local sn, sp = o.ownD - neg, pos - o.ownD
  local vac = o.rhd and "pos" or "neg"
  local pref = vac
  if sn + M.SWERVE_TIE < sp then pref = "neg" elseif sp + M.SWERVE_TIE < sn then pref = "pos" end
  return {neg = neg, pos = pos}, pref
end

-- swerveRaise(p, lo, hi, sw, rmL, rmR, w) -> lo, hi
--   line.bounds' per-sample step (lane mode, a sample not narrow) for a
--   swerve sw = {pref, b = {neg = {full, least}, pos = {full, least}} (the
--   bounds of meet.swerve with the full pad and with the least), sA, sZ,
--   openA}: on [openA, sZ] the lane bound of the side passed on is open to
--   the road's own room (rmL, rmR: magnitudes or nil); on [sA, sZ] the free
--   side's bound is the car's. The preferred side first, each with the full
--   pad and then the least; a corridor narrower than w on every one is no
--   swerve: the bounds stay as they were (the car keeps its lane, vown's
--   guard is the last resort). Marks p.swerve on the open samples.
function M.swerveRaise(p, lo, hi, sw, rmL, rmR, w)
  local s = p.sr or p.s
  if not (finite(s) and s >= sw.openA and s <= sw.sZ) then return lo, hi end
  local other = sw.pref == "neg" and "pos" or "neg"
  for _, side in ipairs({sw.pref, other}) do
    local l2, h2 = lo, hi
    if side == "neg" then
      if rmL then l2 = -rmL end
    elseif rmR then
      h2 = rmR
    end
    if s < sw.sA then
      -- (before the cap: the opening alone, on the preferred side)
      if side == sw.pref then
        p.swerve = true
        return l2, h2
      end
    else
      local bs = sw.b[side]
      for i, b in ipairs(bs) do
        local l3, h3 = l2, h2
        if side == "neg" then h3 = min(h3, b) else l3 = max(l3, b) end
        if h3 - l3 >= w then
          p.swerve = true
          return l3, h3
        end
        -- (the full pad does not fit in the road's room: as far out as the room allows, a corridor of 2 w (else w; the
        -- line only runs along its near bound, the rest keeps it off the road's edge), so long as it is no nearer the
        -- car than the least pad. The guard's box grows with the time, the least pad alone is inside it and the guard
        -- brakes for a line the road could have put further out)
        if i == 1 and bs[2] then
          for _, mul in ipairs({2, 1}) do
            local c = side == "neg" and l2 + mul * w or h2 - mul * w
            if (side == "neg" and c <= bs[2]) or (side ~= "neg" and c >= bs[2]) then
              p.swerve = true
              if side == "neg" then return l2, c end
              return c, h2
            end
          end
        end
      end
    end
  end
  return lo, hi
end

function M.raise(p, lo, hi, mt, rhd)
  local s = p.sr or p.s -- (the raw route's s: path's p.sr on a corner arc's window)
  if not (finite(s) and s >= mt.sA and s <= mt.sZ) then return lo, hi end
  p.meet = true
  local shift = mt.candidate and (mt.shift or M.PROBE_SHIFT) or 0
  if rhd then return lo, min(hi, mt.inner - shift) end
  return max(lo, mt.inner + shift), hi
end

function M.profileAt(pf, s)
  local ss = pf and pf.s
  if not ss or #ss < 2 or s < ss[1] - 1e-6 or s > ss[#ss] + 1e-6 then return nil end
  local a, b = 1, #ss
  while b - a > 1 do
    local mid = math.floor((a + b) / 2)
    if ss[mid] <= s then a = mid else b = mid end
  end
  -- (a missing or NaN lateral: no strip there, 0.4.3 5d review)
  local la, lb = type(pf.lat) == "table" and pf.lat[a], type(pf.lat) == "table" and pf.lat[b]
  if not (finite(la) and finite(lb)) then return nil end
  local span = ss[b] - ss[a]
  local t = span > 1e-9 and min(1, max(0, (s - ss[a]) / span)) or 0
  return la + (lb - la) * t
end

function M.widen(pts, lo, hi, mt, hwE, halfWidth, rhd, w, lo0, hi0, kmL, kmR)
  local pf = nil
  if not mt.candidate and type(mt.strip) == "function" then
    local ok, r = pcall(mt.strip, pts)
    pf = ok and type(r) == "table" and r or nil
  end
  local slack = finite(mt.slack) and mt.slack or M.SLACK
  local shoulder = finite(mt.shoulder) and max(mt.shoulder, 0) or 0
  for i = 1, #pts do
    local p = pts[i]
    if p.narrow then
      p.mroad = rhd and lo[i] or hi[i]
      local closed = false -- (the road's own corridor closed)
      local own = false -- (a road too narrow beside the divider, not narrowed by the meeting here)
      if lo0 and hi0 and finite(lo0[i]) and finite(hi0[i]) then
        closed = (rhd and hi0[i] - lo[i] or hi[i] - lo0[i]) < w - 1e-9
        -- (the own side's bound the road's own room, p.medge: a road too
        -- narrow for the car on its side of the narrow divider, the 28.11.
        -- 3.2 m road, is no closed corridor; an untested edge's cap is what
        -- closes a wider road. Where the meeting does not narrow it, the
        -- car keeps the road's edge, w wide, neither blocked nor needing
        -- the shoulder; where it does, the shoulder below)
        if closed and p.medge then
          closed = false
          own = rhd and hi[i] >= hi0[i] - 1e-6 or (not rhd and lo[i] <= lo0[i] + 1e-6)
          -- (Codex review of P1a: hi0 / lo0 are slope limited and may be
          -- as tight as the meeting's bound, so that test alone does not
          -- prove the meeting left the bound alone: inside the stretch
          -- (p.meet) the inward widening never passes the oncoming car's
          -- requirement, mt.inner as raise placed it; where it would, the
          -- sample needs the shoulder (p.mneed, the probe) or is blocked)
          if own and p.meet and finite(mt.inner) and hi[i] - lo[i] < w - 1e-9 then
            local shift = mt.candidate and (mt.shift or M.PROBE_SHIFT) or 0
            if rhd then
              own = lo[i] + w <= mt.inner - shift + 1e-9
            else
              own = hi[i] - w >= mt.inner + shift - 1e-9
            end
          end
        end
      end
      if own then
        if hi[i] - lo[i] < w - 1e-9 then
          if rhd then hi[i] = lo[i] + w else lo[i] = hi[i] - w end
        end
      elseif closed then
        -- (p.blockCorr, 0.4.12 game test 5.12.: the corridor's block, the
        -- narrow divider against the road bound; vown's narrowRoom fit reads
        -- it on p.mroad up to the hard limit)
        p.blocked, p.blockCorr = true, true
        if rhd then hi[i] = hi0[i] else lo[i] = lo0[i] end
      elseif hi[i] - lo[i] < w - 1e-9 then
        p.mneed = true
        local hwc = p.lhw or (finite(hwE[i]) and min(hwE[i], M.HW_MAX))
        local reach = hwc and hwc + shoulder - halfWidth or nil
        local want = nil
        if reach and mt.candidate then
          want = reach
        elseif reach and pf then
          local l = M.profileAt(pf, p.s)
          if finite(l) then want = min((rhd and -l or l) + slack, reach) end
        end
        -- never past a kerb face (kmL, kmR: fearless/line's kerb limits,
        -- 0.4.3 5d), whatever the probe said; the hw's room is passed only
        -- here, on the probed shoulder
        local kerb = rhd and kmL and kmL[i] or (not rhd and kmR and kmR[i]) or nil
        if want and finite(kerb) then want = min(want, kerb) end
        if want then
          if rhd and -want < lo[i] then
            lo[i], p.mwide = -want, true
          elseif not rhd and want > hi[i] then
            hi[i], p.mwide = want, true
          end
        end
        if hi[i] - lo[i] < w - 1e-9 then
          p.blocked = true
          if rhd then hi[i] = lo[i] + w else lo[i] = hi[i] - w end
        end
      end
    end
  end
end

-- The line's offset beyond its road bound (+ towards the shoulder), or nil
-- (also on a sample whose road corridor is closed: blocked without mneed,
-- its line on the road's floor, widen).
local function beyond(p, rhd)
  if not (finite(p.dev) and finite(p.mroad)) or (p.blocked and not p.mneed) then return nil end
  return rhd and p.mroad - p.dev or p.dev - p.mroad
end

function M.offSpan(pts, rhd, tol, from)
  tol = finite(tol) and tol or M.OFF_TOL
  from = finite(from) and from or -huge
  local s0, s1 = nil, nil
  for _, p in ipairs(pts) do
    local b = p.s >= from and beyond(p, rhd)
    if b and b > tol then
      s0 = s0 or p.s
      s1 = p.s
    end
  end
  return s0, s1
end

function M.check(pts, pf, rhd, from, body)
  local worst = "ok"
  from = finite(from) and from or -huge
  -- (the strip's far end: its last PROBE_PAD, where its line returns to the
  -- road, and beyond)
  local zEnd = pf and pf.s and pf.s[#pf.s]
  zEnd = finite(zEnd) and zEnd - M.PROBE_PAD or huge
  for _, p in ipairs(pts) do
    if p.s >= from then
      local far = p.s > zEnd
      if p.mneed and (p.blocked or not p.mwide) then
        if far and worst == "ok" then return "ahead", p.s end
        return "past", p.s
      end
      local b = beyond(p, rhd)
      if b and b > M.OFF_TOL then
        local l = pf and M.profileAt(pf, p.s)
        if not l then
          if far and worst == "ok" then return "ahead", p.s end
          return "past", p.s
        end
        -- (inwards only where the strip lies more than body beyond the road
        -- bound: nearer, the body is over the road or the probed band)
        local out = rhd and l - p.dev or p.dev - l
        local wide = not finite(body) or (rhd and p.mroad - l or l - p.mroad) > body
        if out > M.STRIP_TOL or (-out > M.STRIP_TOL and wide) then worst = "deviates" end
      end
    end
  end
  return worst
end

return M
