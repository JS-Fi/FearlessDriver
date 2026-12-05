-- fearless/lanes: directed lane counts of a map edge and the divider between
-- the own and the oncoming lanes (docs/v0.4-traffic-plan.md 3.8, 10.8;
-- docs/api-notes.md "Kaistat ja ajopuoli"). Pure maths, no game globals.
--
-- An edge's lanes string lists its lanes from left to right looking along
-- inNode -> outNode: "+" drives inNode -> outNode, "-" the other way, "0" is
-- unknown (ge/map.lua flipLanes, vehicle/ai.lua getEdgeLaneConfig). Driving
-- the edge from outNode the string is reversed and its signs swapped.
-- Lateral offsets are right-positive (fearless/path) across a road of
-- half-width hw around the route.
local M = {}

local floor, max, min = math.floor, math.max, math.min

local function flip(s)
  local out = {}
  for i = #s, 1, -1 do
    local ch = s:sub(i, i)
    out[#out + 1] = ch == "+" and "-" or ch == "-" and "+" or "0"
  end
  return table.concat(out)
end

-- The lanes string as seen driving the edge from fromNode (the game AI's
-- `edge.inNode == fromNode and lanes or flipLanes(lanes)`); nil when lanes
-- is not a string.
function M.forTravel(lanes, inNode, fromNode)
  if type(lanes) ~= "string" then return nil end
  if inNode == fromNode then return lanes end
  return flip(lanes)
end

-- The lanes of a directed string: lf ("+", along the travel), lb ("-",
-- against it) and mixed = true when the signs are not in two blocks (e.g.
-- "+-+": only the counts are usable, the divider is not). "0" counts for
-- neither. Not a string: 0, 0, false.
function M.count(s)
  if type(s) ~= "string" then return 0, 0, false end
  local lf, lb, changes, last = 0, 0, 0, nil
  for i = 1, #s do
    local ch = s:sub(i, i)
    if ch == "+" or ch == "-" then
      if ch == "+" then lf = lf + 1 else lb = lb + 1 end
      if last and ch ~= last then changes = changes + 1 end
      last = ch
    end
  end
  return lf, lb, changes > 1
end

-- The game's lanes of an edge without lane data, along inNode -> outNode
-- (ge/map.lua numOfLanesFromRadius, getEdgeLaneConfig): r1, r2 the end
-- nodes' radii (r2 may be nil), rhd = left-hand traffic.
function M.fromRadius(r1, r2, oneWay, rhd)
  local n = max(1, floor(min(r1, r2 or math.huge) * 2 / 3.61 + 0.5))
  if oneWay then return string.rep("+", n) end
  local half = max(1, floor(n * 0.5))
  if rhd then return string.rep("+", half) .. string.rep("-", half) end
  return string.rep("-", half) .. string.rep("+", half)
end

-- The divider between the oncoming and the own lanes as a lateral offset
-- (right-positive) on a road of half-width hw with lf own and lb oncoming
-- lanes of equal width 2 hw / (lf + lb). Right-hand traffic (rhd false):
-- the oncoming lanes are on the left, d = -hw + lb * 2 hw / (lf + lb); rhd
-- mirrors it. A one-way road (lf or lb 0) or no width: nil.
function M.divider(lf, lb, hw, rhd)
  if type(lf) ~= "number" or type(lb) ~= "number" or lf <= 0 or lb <= 0 then return nil end
  if type(hw) ~= "number" or hw <= 0 then return nil end
  local w = 2 * hw / (lf + lb)
  if rhd then return hw - lb * w end
  return -hw + lb * w
end

return M
