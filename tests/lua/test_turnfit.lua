-- (q107) Pure crawl-turn geometry and its one-metre join search.
local commonPath = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(commonPath, 1, true) then package.path = commonPath .. package.path end
local T = require("testlib")
local F = require("fearless/turnfit")
local sin, cos, rad = math.sin, math.cos, math.rad

local function connector(side)
  local pts = {{x = 0, y = 0, s = 0}}
  for _, leg in ipairs({{85, 3.8}, {97, 2.7}, {108, 3.5}, {121, 2.5}, {131, 7}}) do
    local prev, h, d = pts[#pts], rad(side * leg[1]), leg[2]
    pts[#pts + 1] = {x = prev.x + d * cos(h), y = prev.y + d * sin(h), s = prev.s + d}
  end
  return pts
end

local function checkJoin(candidate, pose, lane, kMax, step)
  local pts = candidate.pts
  T.eq(pts[1].x, pose.x)
  T.eq(pts[1].y, pose.y)
  T.eq(pts[1].s, 0)
  local first = math.atan2(pts[2].y - pts[1].y, pts[2].x - pts[1].x)
  T.near(first, math.atan2(pose.fy, pose.fx), kMax * step / 2 + 1e-8, "initial heading")
  local peak = 0
  for i, p in ipairs(pts) do
    peak = math.max(peak, math.abs(p.k))
    if i > 1 then
      T.ok(p.s > pts[i - 1].s, "path distance increases")
      T.ok(p.s - pts[i - 1].s <= step + 1e-8, "output spacing")
    end
    if i > 1 and i < #pts then
      local a, b = pts[i - 1], pts[i + 1]
      local ux, uy, vx, vy = p.x - a.x, p.y - a.y, b.x - p.x, b.y - p.y
      local lengths = math.sqrt((ux * ux + uy * uy) * (vx * vx + vy * vy)
        * ((ux + vx) ^ 2 + (uy + vy) ^ 2))
      T.ok(2 * math.abs(ux * vy - uy * vx) / lengths <= kMax + 1e-8, "sampled curvature")
    end
  end
  T.near(candidate.kMax, peak, 1e-9, "reported peak")
  T.ok(peak <= kMax + 1e-9, "arc curvature")
  local j = 1
  while j < #lane - 1 and lane[j + 1].s <= candidate.joinS do j = j + 1 end
  local a, b = lane[j], lane[j + 1]
  local dx, dy = b.x - a.x, b.y - a.y
  local t = (candidate.joinS - a.s) / (b.s - a.s)
  local p, prev = pts[#pts], pts[#pts - 1]
  T.ok((p.x - a.x - t * dx) ^ 2 + (p.y - a.y - t * dy) ^ 2 <= 0.1 ^ 2, "exit position")
  local ex, ey = p.x - prev.x, p.y - prev.y
  T.near(math.atan2(dx * ey - dy * ex, dx * ex + dy * ey), 0, rad(3), "exit heading")
end

T.test("turnfit: fits the 85 degree connector chain on either side", function()
  for _, side in ipairs({-1, 1}) do
    local lane = connector(side)
    local pose = {x = -6, y = side * 0.3, fx = cos(rad(5)), fy = side * sin(rad(5))}
    local candidates, visited = F.fit(pose, lane, {sMin = 1, sMax = 16, kMax = 0.2, step = 0.2})
    T.eq(visited, 16, "one visit per join metre")
    T.ok(#candidates > 0 and #candidates <= 6, "bounded shortlist")
    local length = 0
    for _, candidate in ipairs(candidates) do
      checkJoin(candidate, pose, lane, 0.2, 0.2)
      local last = candidate.pts[#candidate.pts]
      T.ok(last.s >= length, "shortest first")
      length = last.s
    end
  end
end)

T.test("turnfit: rejects a U-turn within two metres", function()
  local pose = {x = 0, y = 0, fx = 1, fy = 0}
  local lane = {{x = 1, y = 1, s = 0}, {x = -1, y = 1, s = 2}}
  local candidates, visited = F.fit(pose, lane, {sMin = 0, sMax = 2, kMax = 0.2})
  T.eq(#candidates, 0)
  T.eq(visited, 3)
end)

T.test("turnfit: joins a parallel lane with opposite arcs", function()
  local pose = {x = 0, y = 0, fx = 1, fy = 0}
  for _, h in ipairs({0, rad(6), rad(-6)}) do
    local lane = {{x = 8, y = 1, s = 0}, {x = 8 + 2 * cos(h), y = 1 + 2 * sin(h), s = 2}}
    local candidates = F.fit(pose, lane, {sMin = 0, sMax = 0, kMax = 0.2, step = 0.2})
    local opposite = false
    for _, candidate in ipairs(candidates) do
      checkJoin(candidate, pose, lane, 0.2, 0.2)
      opposite = opposite or candidate.pts[1].k * candidate.pts[#candidate.pts].k < 0
    end
    T.ok(opposite, "S turn to a nearly parallel lane")
  end
end)

T.test("turnfit: starts directly on a single circular arc", function()
  local pose = {x = 0, y = 0, fx = 1, fy = 0}
  local lane = {{x = 5, y = 5, s = 0}, {x = 5, y = 6, s = 1}}
  local candidates = F.fit(pose, lane, {sMin = 0, sMax = 0, kMax = 0.2, step = 0.2})
  T.eq(#candidates, 1, "identical geometries at a join are only returned once")
  checkJoin(candidates[1], pose, lane, 0.2, 0.2)
  for _, p in ipairs(candidates[1].pts) do T.near(p.k, -0.2, 1e-9, "left arc") end
end)

T.test("turnfit: an early and a late turn-in, each turn once", function()
  local pose = {x = -11.1, y = 0, fx = 1, fy = 0}
  local lane = {{x = 0, y = 0, s = 0}, {x = 0, y = 25, s = 25}}
  T.eq(#F.fit(pose, lane, {sMin = 1, sMax = 5, kMax = 0.2}), 0, "the tight arc starts 6.1 m ahead")
  local candidates = F.fit(pose, lane, {sMin = 1, sMax = 25, kMax = 0.2, leadMax = 15})
  local kLo, kHi, joins = math.huge, 0, {}
  for i, c in ipairs(candidates) do
    checkJoin(c, pose, lane, 0.2, 0.25)
    kLo, kHi = math.min(kLo, c.kMax), math.max(kHi, c.kMax)
    joins[c.joinS] = (joins[c.joinS] or 0) + 1
    T.ok(joins[c.joinS] <= 2, "at most two lines per join")
    for j = 1, i - 1 do T.ok(math.abs(candidates[j].kMax - c.kMax) > 1e-3, "another arc, not a later join of it") end
  end
  T.near(kHi, 0.2, 1e-6, "late: the tightest arc")
  T.ok(kLo < 0.1, "early: a wide arc")
end)
