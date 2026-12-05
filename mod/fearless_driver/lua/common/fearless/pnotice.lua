-- fearless/pnotice: the profiling session's on-screen texts (docs/v0.3.7-
-- profiling-plan.md 3.2 and 3.9; docs/briefs/task-9.4-brief.md 1-2). Pure:
-- fearless_profiler maps its start refusals and stop codes here, the menu's
-- profile status reads the same lateral limit as the session's "done".
--   * M.refusal(code): start() refused (busy, running, moving, cars, traffic,
--     tilt; anything else "could not start (<code>)").
--   * M.CHECKING, M.plansText(plans) (the space check's result),
--     M.moveText(plan), M.RETURNING.
--   * M.stopText(reason): the session's end that is not "done": the space
--     check's own texts (no_room, slope, no_ground), else "profiling stopped
--     (<reason in words>) - results so far saved".
--   * M.latLimit(profile, surf, mu) -> {surf, g, c} | nil: the lateral bin
--     of surf with data and the highest confidence (ties: the lowest speed
--     bin), g = its est * mu (grip's k is a / (mu * g)); M.doneText(lim).
local GRIP = require("fearless/grip")

local M = {}

local PREFIX = "Fearless Driver: "

local REFUSAL = {
  running = "stop the AI first - profiling needs the car standing still",
  busy = "stop the AI first - profiling needs the car standing still",
  moving = "stop the car first",
  cars = "other cars within 300 m - profiling not started",
  traffic = "traffic is on - profiling not started",
  tilt = "the car is not level - profiling not started",
}

-- The space check's failures (3.2): their own texts, not "stopped".
local CHECK_FAIL = {
  no_room = "not enough room to profile (needs a flat 100 m straight or a 30 m circle)",
  slope = "the ground is not flat enough to profile",
  no_ground = "the ground is not flat enough to profile",
}

-- Stop reasons in plain words; any other code is shown as it is.
local REASON = {
  player = "you took control",
  crash = "damage in two moves in a row",
  damage = "damage",
  area = "the car left the checked area",
  stuck = "the car got stuck",
  return_failed = "the return to the start failed",
  button = "stopped from the menu",
  reset = "the car was reset",
  moved = "the car moved from the checked start",
  lost = "lost contact with the car",
  no_ack = "the car is not responding",
  vehicle = "the vehicle changed",
  level = "the level ended",
  cars = "other cars within 300 m",
  traffic = "traffic is on",
}

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function round(x) return math.floor(x + 0.5) end

function M.refusal(code)
  local t = REFUSAL[code]
  if t then return PREFIX .. t end
  return PREFIX .. "profiling could not start (" .. tostring(code) .. ")"
end

M.CHECKING = PREFIX .. "checking space for profiling"
M.RETURNING = PREFIX .. "returning to the start"

local function metres(x) return string.format("%d m", round(x)) end

-- "profiling - steering, straight 180 m, circles 20/40/80 m" (the moves planned).
function M.plansText(plans)
  local parts, L, radii, seen = {}, nil, {}, {}
  local m1 = false
  for _, p in ipairs(type(plans) == "table" and plans or {}) do
    if p.kind == "m1" then
      m1 = true
    elseif (p.kind == "m2a" or p.kind == "m2b") and num(p.L) then
      L = L or p.L
    elseif p.kind == "m3" and num(p.r) and not seen[p.r] then
      seen[p.r] = true
      radii[#radii + 1] = p.r
    end
  end
  table.sort(radii)
  if m1 then parts[#parts + 1] = "steering" end
  if L then parts[#parts + 1] = "straight " .. metres(L) end
  if #radii > 0 then
    local rs = {}
    for i, r in ipairs(radii) do rs[i] = tostring(round(r)) end
    parts[#parts + 1] = (#radii == 1 and "circle " or "circles ") .. table.concat(rs, "/") .. " m"
  end
  return PREFIX .. "profiling - " .. (#parts > 0 and table.concat(parts, ", ") or "nothing to drive")
end

-- "profiling M3 circle 40 m" at a move's start.
function M.moveText(plan)
  local k = type(plan) == "table" and plan.kind or nil
  local t
  if k == "m1" then
    t = "M1 steering"
  elseif (k == "m2a" or k == "m2b") and num(plan.L) then
    t = "M2 braking " .. metres(plan.L)
  elseif k == "m3" and num(plan.r) then
    t = "M3 circle " .. metres(plan.r)
  else
    t = tostring(k)
  end
  return PREFIX .. "profiling " .. t
end

function M.stopText(reason)
  local fail = CHECK_FAIL[reason]
  if fail then return PREFIX .. fail end
  return PREFIX .. "profiling stopped (" .. (REASON[reason] or tostring(reason)) .. ") - results so far saved"
end

function M.latLimit(profile, surf, mu)
  if type(surf) ~= "string" then return nil end
  local s = type(profile) == "table" and type(profile.surfaces) == "table" and profile.surfaces[surf] or nil
  local bins = type(s) == "table" and type(s.lat) == "table" and s.lat or nil
  if not bins then return nil end
  local best
  for _, b in ipairs(bins) do
    if GRIP.hasData(b) and num(b[GRIP.EST]) and num(b[GRIP.C]) and (not best or b[GRIP.C] > best[GRIP.C]) then
      best = b
    end
  end
  if not best then return nil end
  return {surf = surf, g = best[GRIP.EST] * (num(mu) and mu > 0 and mu or 1), c = best[GRIP.C]}
end

-- "lateral limit 0.98 g (confidence 100%)"
function M.limitText(lim)
  return string.format("lateral limit %.2f g (confidence %d%%)", lim.g, round(lim.c * 100))
end

function M.doneText(lim)
  if not lim then return PREFIX .. "profiling done - no lateral limit measured" end
  return PREFIX .. "profiling done - " .. lim.surf .. ", " .. M.limitText(lim)
end

return M
