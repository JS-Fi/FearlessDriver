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
local GRIP = {{30, 0.40}, {50, 0.55}, {70, 0.72}, {90, 0.90}, {100, 1.0},
  {110, 1.03}, {130, 1.09}, {150, 1.15}}   -- bend grip share; above 100 % (q162) a permanent share > 1 on the bend speed
local ACCEL = {{30, 0.4}, {50, 0.55}, {70, 0.7}, {90, 0.9}, {100, 1.0}}    -- acceleration request share
local HEADWAY = {{30, 1.8}, {50, 1.3}, {70, 0.9}, {90, 0.6}, {100, 0.5}}   -- s
local SIGHT_X = {{50, 1.6}, {70, 1.3}, {90, 1.1}, {100, 1.0}}              -- a NEW pass's extra sight; none below 50
local SHARE = {{110, 0.5}, {130, 0.7}, {150, 0.85}}  -- the experiment share p (q162; was 0.4/0.6/0.7)
local K_MIN = {{110, 0.50}, {130, 0.40}, {150, 0.30}}
local K_MAX = {{110, 0.85}, {130, 0.78}, {150, 0.70}}
local BEND = {{110, 0.03}, {130, 0.09}, {150, 0.15}}   -- (q162) the overshoot over the permanent share (was 0.02/0.06/0.10)
-- (q165) the share of the lane-change lateral acceleration (vown LANE_ENTRY_LAT) a NON-urgent lane change may ask;
-- 100 % is today's value. Urgent moves (evade, guard, a close oncoming car) are not scaled.
local LANE = {{30, 0.70}, {70, 0.85}, {100, 1.0}, {150, 1.15}}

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

-- Road pace (the calm side's reference speed, m/s): the higher of the road's speed limit (when the window carries
-- one) and the median speed of the moving tracked cars over the last PACE_WINDOW s; PACE_DEFAULT when neither is
-- known. The buffer holds one sample a second: {t, v}, v the median speed of the moving cars then.
M.PACE_WINDOW, M.PACE_DEFAULT, M.PACE_MOVING = 60, 80 / 3.6, 2 -- s, m/s (80 km/h), m/s: the least speed of a moving car

-- The median of a list of numbers (nil for an empty one); the list is not changed.
function M.median(list)
  local n = #list
  if n == 0 then return nil end
  local s = {}
  for i = 1, n do s[i] = list[i] end
  table.sort(s)
  if n % 2 == 1 then return s[(n + 1) / 2] end
  return (s[n / 2] + s[n / 2 + 1]) / 2
end

-- Adds the speed v seen at time t to the buffer buf and drops what is older than PACE_WINDOW.
function M.paceAdd(buf, t, v)
  buf[#buf + 1] = {t = t, v = v}
  local i = 1
  while buf[i] and buf[i].t < t - M.PACE_WINDOW do i = i + 1 end
  if i > 1 then
    local n = #buf
    for k = 1, n do buf[k] = buf[k + i - 1] end
  end
end

-- The road pace (m/s) from the sample buffer and the speed limit (nil when unknown). With now (s), the samples older
-- than PACE_WINDOW are left out even when no new one has been added: an empty road falls back to the default.
function M.roadPace(buf, limit, now)
  local vs = {}
  for i = 1, #(buf or {}) do
    if not (now and buf[i].t < now - M.PACE_WINDOW) then vs[#vs + 1] = buf[i].v end
  end
  local pace = math.max(type(limit) == "number" and limit > 0 and limit or 0, M.median(vs) or 0)
  return pace > 0 and pace or M.PACE_DEFAULT
end

-- The calm side's speed ceiling (m/s) for the pace; nil from 100 %.
function M.ceilingSpeed(level, pace)
  local c = M.of(level).ceiling
  return c and c * pace or nil
end

-- Every parameter of level L (clamped; a bad value is the default 100).
function M.of(level)
  local L = M.valid(level) or M.DEFAULT
  local out = {level = L, aggression = M.aggression(L), learning = L > M.DEFAULT, laneShare = r2(interp(LANE, L))}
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
    out.gripShare = r2(interp(GRIP, L)) -- (q162) the permanent bend share above 100 % (the bend speed's lateral limit only)
  end
  return out
end

return M
