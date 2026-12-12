-- fearless/level: the one driving level (q103, docs/briefs/q103_level.md). Pure, no game globals.
--
-- The menu's setting, 30-150 % in 10 % steps, default 100 %. level.of(L) returns every parameter the level means
-- as ONE table; no other module compares L itself. 100 % is the learned Fearless as it drives today (data mode
-- off): of(100) holds no experiment and none of the calm side's limits.
--   * below 100 % (the calm side): comfort limits on top of today's drive (ceiling, bend grip share, acceleration
--     share, headway, the extra sight of a new pass). Phase 1 only carries the numbers; later phases wire them.
--   * above 100 % (experiments): `explore` = {p, kMin, kMax, optK}: the share of leads with an experiment, the
--     range of the pass sight scale k and the two discrete scales the draw picks from. At 110 % it is exactly
--     today's data mode (share 0.25, k 0.8 / 0.6). `bendOver` is the bend's lateral grip asked over the learned
--     value (wired in a later phase).
-- The game AI's aggression follows the level: 30 -> 0.3, 100 -> 0.6, 150 -> 1.0, linear between.
local M = {}

M.MIN, M.MAX, M.STEP, M.DEFAULT = 30, 150, 10, 100

-- Starting values, tuned in the game. Each row: {level, value}; the value between two rows is linear.
local AGGRESSION = {{30, 0.3}, {100, 0.6}, {150, 1.0}}
local CEILING = {{30, 1.0}, {50, 1.15}, {70, 1.4}, {90, 2.0}}            -- x road pace; none from 100
local GRIP = {{30, 0.40}, {50, 0.55}, {70, 0.72}, {90, 0.90}, {100, 1.0}}  -- bend grip share
local ACCEL = {{30, 0.4}, {50, 0.55}, {70, 0.7}, {90, 0.9}, {100, 1.0}}    -- acceleration request share
local HEADWAY = {{30, 1.8}, {50, 1.3}, {70, 0.9}, {90, 0.6}, {100, 0.5}}   -- s
local SIGHT_X = {{50, 1.6}, {70, 1.3}, {90, 1.1}, {100, 1.0}}              -- a NEW pass's extra sight; none below 50
local SHARE = {{110, 0.25}, {130, 0.4}, {150, 0.6}}                         -- the experiment share p
local K_MIN = {{110, 0.50}, {130, 0.40}, {150, 0.30}}
local K_MAX = {{110, 0.85}, {130, 0.78}, {150, 0.70}}
local BEND = {{110, 0.02}, {130, 0.06}, {150, 0.10}}

M.PASS_MIN = 50      -- the lowest level that passes (30 and 40 never overtake a moving car)
M.CEILING_FROM = 100 -- from this level there is no speed ceiling

local function interp(rows, L)
  if L <= rows[1][1] then return rows[1][2] end
  for i = 2, #rows do
    local a, b = rows[i - 1], rows[i]
    if L <= b[1] then return a[2] + (b[2] - a[2]) * (L - a[1]) / (b[1] - a[1]) end
  end
  return rows[#rows][2]
end

local function r2(x) return math.floor(x * 100 + 0.5) / 100 end

-- A level for the setting: a finite number, rounded to a step and held inside the range; nil for anything else.
function M.valid(v)
  if type(v) ~= "number" or v ~= v or v == math.huge or v == -math.huge then return nil end
  local L = math.floor(v / M.STEP + 0.5) * M.STEP
  return math.max(M.MIN, math.min(M.MAX, L))
end

-- The level `delta` steps from L (-1 / +1), held inside the range.
function M.step(L, delta) return M.valid((M.valid(L) or M.DEFAULT) + delta * M.STEP) end

-- The game AI's aggression at level L.
function M.aggression(L) return r2(interp(AGGRESSION, M.valid(L) or M.DEFAULT)) end

-- The level for a game AI aggression: the inverse of M.aggression, rounded to a step and held inside the range.
local function levelOfAggression(a)
  local L
  if a <= 0.6 then L = 30 + (a - 0.3) / 0.3 * 70 else L = 100 + (a - 0.6) / 0.4 * 50 end
  return M.valid(L) or M.DEFAULT
end

-- The level an old settings file stands for (no `level` in it): 110 when data mode was on (its experiments are now
-- the level's); else, for the game AI as the saved driver, the inverse of its old aggression; else the own AI's
-- limit cap (< 1) as a share of the level; else 100.
function M.fromLegacy(t)
  if type(t) ~= "table" then return M.DEFAULT end
  if t.dataMode == true then return 110 end
  local a = t.aggression
  if t.driver == "game" and type(a) == "number" and a == a and a ~= math.huge and a ~= -math.huge then
    return levelOfAggression(a)
  end
  local cap = t.cap
  if type(cap) == "number" and cap == cap and cap < 1 then
    return math.max(M.MIN, math.min(M.DEFAULT, M.valid(100 * cap) or M.DEFAULT))
  end
  return M.DEFAULT
end

-- Every parameter of level L (clamped; a bad value is the default 100).
function M.of(level)
  local L = M.valid(level) or M.DEFAULT
  local out = {level = L, aggression = M.aggression(L), learning = L > M.DEFAULT}
  if L < M.DEFAULT then
    out.ceiling = r2(interp(CEILING, L))
    out.gripShare = r2(interp(GRIP, L))
    out.accelShare = r2(interp(ACCEL, L))
    out.headway = r2(interp(HEADWAY, L))
    out.passes = L >= M.PASS_MIN
    out.sightX = out.passes and r2(interp(SIGHT_X, L)) or nil
  else
    out.gripShare, out.accelShare, out.headway, out.passes = 1.0, 1.0, 0.5, true
  end
  if L > M.DEFAULT then
    local kMin, kMax = r2(interp(K_MIN, L)), r2(interp(K_MAX, L))
    -- the two scales a draw picks from: the upper end less 0.05 and the lower end plus 0.10 (110 %: 0.8 / 0.6)
    out.explore = {p = r2(interp(SHARE, L)), kMin = kMin, kMax = kMax, optK = {r2(kMax - 0.05), r2(kMin + 0.10)}}
    out.bendOver = r2(interp(BEND, L))
  end
  return out
end

return M
