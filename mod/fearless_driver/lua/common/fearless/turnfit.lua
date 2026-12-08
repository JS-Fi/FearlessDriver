-- (q107) Forward-only crawl lines from a rear-axle pose to the outgoing lane.
local M = {}

local abs, min, max, sqrt = math.abs, math.min, math.max, math.sqrt
local sin, cos, tan, atan2 = math.sin, math.cos, math.tan, math.atan2
local EPS, MAX_LEAD, MAX_RESULTS = 1e-8, 6, 6
local SAME_K, SAME_M = 0.005, 0.25 -- two joins' turns within these are the same turn
local JOIN_ANGLE, PARALLEL = math.rad(3), math.rad(20)

local function finite(n)
  return type(n) == "number" and n == n and abs(n) < math.huge
end

-- Advance in a frame with the start heading along +x. Internal curvature
-- is left-positive; emitted k follows fearless/path (right-positive).
local function advance(x, y, h, k, length)
  local half = k * length / 2
  local chord = abs(half) < EPS and length or 2 * sin(half) / k
  return x + chord * cos(h + half), y + chord * sin(h + half), h + 2 * half
end

local function samples(k, length, step)
  return max(1, math.ceil(length / step), math.ceil(abs(k) * length / JOIN_ANGLE))
end

local function straightArcStraight(x, y, h, kMax, leadMax, add)
  local side = h < 0 and -1 or 1
  local sh = sin(h)
  if abs(sh) <= EPS then return end
  -- Intersection of the start and end tangents, in metres along each.
  local out = y / sh
  local lead = x - out * cos(h)
  local tangent = tan(abs(h) / 2)
  local wide = min(lead, out) / tangent
  local tight = 1 / kMax
  for i, radius in ipairs({wide, tight}) do
    local before = lead - radius * tangent
    if radius >= tight and before >= -EPS and before <= leadMax + EPS
      and out - radius * tangent >= -EPS and (i == 1 or wide < tight or wide - tight > EPS) then
      add(side * min(kMax, 1 / radius), abs(h) * radius, max(0, before), max(0, out - radius * tangent))
    end
  end
end

local function arcOnly(x, y, h, kMax, step, add)
  if x < 0 then return end
  local chord2 = x * x + y * y
  if chord2 < EPS then return end
  local turn = 2 * atan2(y, x)
  local k = 2 * y / chord2
  if abs(k) <= kMax and abs(turn - h) <= JOIN_ANGLE then
    local length = k == 0 and x or turn / k
    local exit = turn - turn / (2 * samples(k, length, step))
    if abs(exit - h) <= JOIN_ANGLE then add(k, length, 0, 0) end
  end
end

local function reverseArcs(x, y, h, kMax, add)
  if x <= 0 or abs(h) > PARALLEL then return end
  local sh, ch = sin(h), cos(h)
  local tight = 1 / kMax
  for side = -1, 1, 2 do
    -- Opposite circles joined by an internal tangent. Its squared length
    -- is d² - b*r - a*r², giving the widest radius at the positive root.
    local d2 = x * x + y * y
    local a, b = 2 * (1 - ch), 2 * side * (-x * sh + y * (1 + ch))
    local wide
    if a > EPS then
      local root = sqrt(b * b + 4 * a * d2)
      wide = b >= 0 and 2 * d2 / (root + b) or (root - b) / (2 * a)
    elseif b > EPS then
      wide = d2 / b
    end
    for i, radius in ipairs({tight, wide}) do
      local span2 = d2 - b * radius - a * radius * radius
      if radius >= tight and span2 >= -EPS and (i == 1 or abs(radius - tight) > EPS) then
        local span = sqrt(max(0, span2))
        local cx, cy = x + side * radius * sh, y - side * radius * (1 + ch)
        local mid = atan2(cy, cx) + side * atan2(2 * radius, span)
        local first, last = side * mid, side * (mid - h)
        if first > EPS and last > EPS and max(first, last) <= math.pi / 2 then
          add(side * min(kMax, 1 / radius), first * radius, 0, span, last * radius)
        end
      end
    end
  end
end

-- (q107) Package 2: call fit({x, y, fx, fy}, lanePts, {kMax, sMin, sMax, step})
-- from the stopped rear axle with the measured full-lock limit. Pass the
-- outgoing own-lane points {x, y, s} with increasing route s and optional
-- tx/ty (otherwise the segment's tangent), and bound sMin/sMax to the corner.
-- Joins are tried every metre from sMin, within the lane's s range. step is
-- the maximum output spacing (default 0.25 m), leadMax the longest straight
-- before the arc (default 6 m). A join gives its widest (early turn-in) and
-- its tightest (late) line, the same turn at a later join is left out, and
-- more than 6 are thinned evenly by length. Results are shortest first,
-- with local arc length s, joinS in lane coordinates and peak |k| as kMax.
-- Add nav z and the swept widths before probing each result (see probe.lua).
-- The second return value counts the join locations tried.
function M.fit(pose, pts, o)
  local results, visited = {}, 0
  if type(pose) ~= "table" or type(pts) ~= "table" or #pts < 2 or type(o) ~= "table"
    or not (finite(pose.x) and finite(pose.y) and finite(pose.fx) and finite(pose.fy))
    or not (finite(o.kMax) and o.kMax > 0 and finite(o.sMin) and finite(o.sMax)) then
    return results, visited
  end
  local step = o.step or 0.25
  local fl = sqrt(pose.fx ^ 2 + pose.fy ^ 2)
  if not (finite(step) and step > 0 and fl > EPS) then return results, visited end
  local fx, fy = pose.fx / fl, pose.fy / fl
  for i, p in ipairs(pts) do
    if type(p) ~= "table" or not (finite(p.x) and finite(p.y) and finite(p.s))
      or (i > 1 and p.s <= pts[i - 1].s) then return results, visited end
  end

  local seg, best = 1, {}
  local leadMax = finite(o.leadMax) and o.leadMax or MAX_LEAD
  local first = o.sMin + max(0, math.ceil(pts[1].s - o.sMin))
  for s = first, min(o.sMax, pts[#pts].s), 1 do
    visited = visited + 1
    while seg < #pts - 1 and pts[seg + 1].s <= s do seg = seg + 1 end
    local a, b = pts[seg], pts[seg + 1]
    local t = (s - a.s) / (b.s - a.s)
    local dx, dy = b.x - a.x, b.y - a.y
    local tx, ty = dx, dy
    if finite(a.tx) and finite(a.ty) and finite(b.tx) and finite(b.ty) then
      tx, ty = a.tx + (b.tx - a.tx) * t, a.ty + (b.ty - a.ty) * t
    end
    if tx * tx + ty * ty > EPS then
      local px, py = a.x - pose.x + dx * t, a.y - pose.y + dy * t
      local x, y = px * fx + py * fy, py * fx - px * fy
      local h = atan2(ty * fx - tx * fy, tx * fx + ty * fy)
      local wide, tight
      local function add(k, arc, lead, after, last)
        last = last or 0
        local length = lead + arc + after + last
        if length <= EPS then return end
        local c = {joinS = s, length = length, k = k, lead = lead, arc = arc, after = after, last = last}
        if not wide or abs(k) < abs(wide.k) - EPS then wide = c end
        if not tight or abs(k) > abs(tight.k) + EPS then tight = c end
      end
      straightArcStraight(x, y, h, o.kMax, leadMax, add)
      arcOnly(x, y, h, o.kMax, step, add)
      reverseArcs(x, y, h, o.kMax, add)
      for _, c in ipairs({tight, wide ~= tight and wide or nil}) do
        local same = false
        for _, other in ipairs(best) do
          same = same or (abs(other.k - c.k) < SAME_K and abs(other.lead - c.lead) < SAME_M
            and abs(other.arc - c.arc) < SAME_M and abs(other.last - c.last) < SAME_M)
        end
        if not same then best[#best + 1] = c end
      end
    end
  end
  table.sort(best, function(a, b)
    if a.length ~= b.length then return a.length < b.length end
    return abs(a.k) > abs(b.k)
  end)
  if #best > MAX_RESULTS then
    local all = best
    best = {}
    for i = 0, MAX_RESULTS - 1 do best[i + 1] = all[1 + math.floor(i * (#all - 1) / (MAX_RESULTS - 1) + 0.5)] end
  end
  for i, candidate in ipairs(best) do
    local x, y, h, s = 0, 0, 0, 0
    local line = {{x = pose.x, y = pose.y, k = candidate.lead == 0 and -candidate.k or 0, s = 0}}
    local function append(k, length)
      if length <= EPS then return end
      local count = samples(k, length, step)
      for j = 1, count do
        local d = length * j / count
        local px, py = advance(x, y, h, k, d)
        line[#line + 1] = {x = pose.x + px * fx - py * fy, y = pose.y + px * fy + py * fx, k = -k, s = s + d}
      end
      x, y, h = advance(x, y, h, k, length)
      s = s + length
    end
    append(0, candidate.lead)
    append(candidate.k, candidate.arc)
    append(0, candidate.after)
    append(-candidate.k, candidate.last)
    results[i] = {pts = line, joinS = candidate.joinS, kMax = abs(candidate.k)}
  end
  return results, visited
end

return M
