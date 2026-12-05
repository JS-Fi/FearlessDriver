-- fearless_util: pure helpers shared by the Fearless Driver GE extensions.
-- Nothing here touches game state, so all of it is unit-testable offline.
local M = {}

local MAX_KEYS = 200          -- keys listed per described table
local MAX_STRING = 120        -- characters kept per described string
local MAX_KEY_STRING = 80     -- characters kept per table key
local SMALL_TABLE = 20        -- nested tables up to this size are expanded
local DEFAULT_LEVELS = 1      -- nested levels expanded below the top table
local COUNT_CAP = 100000      -- stop counting keys after this many
local SANITIZE_DEPTH = 16
local SANITIZE_KEYS = 5000
local SANITIZE_STRING = 4000
local MAX_CAPTURE_VALUES = 8
local EPS = 1e-9
local WORLD_UP = {0, 0, 1}
local UTF8_CONT_MIN, UTF8_CONT_MAX = 0x80, 0xBF -- continuation bytes

local floor, huge, sqrt, min = math.floor, math.huge, math.sqrt, math.min

-- Numbers -------------------------------------------------------------------

-- JSON has no NaN/inf; encode them as strings so findings stay parseable.
function M.safeNumber(n)
  if n ~= n then return "nan" end
  if n == huge then return "inf" end
  if n == -huge then return "-inf" end
  return n
end

function M.isFinite(n)
  return type(n) == "number" and n == n and n ~= huge and n ~= -huge
end

function M.finiteOrNil(n)
  if M.isFinite(n) then return n end
  return nil
end

-- Strings -------------------------------------------------------------------

-- Cuts at most n bytes without splitting a multi-byte UTF-8 character:
-- a split one makes the findings JSON unreadable for strict readers.
local function utf8Prefix(s, n)
  while n > 0 do
    local b = s:byte(n + 1)
    if not b or b < UTF8_CONT_MIN or b > UTF8_CONT_MAX then break end
    n = n - 1
  end
  return s:sub(1, n)
end

function M.truncate(s, maxLen)
  maxLen = maxLen or MAX_STRING
  s = s:gsub("[%z\1-\8\11\12\14-\31\127]", "?")
  if #s > maxLen then
    return utf8Prefix(s, maxLen) .. "...(" .. #s .. " chars)"
  end
  return s
end

-- tostring can run a raising __tostring; never let that escape.
function M.safeToString(v, maxLen)
  local ok, s = pcall(tostring, v)
  if ok and type(s) == "string" then return M.truncate(s, maxLen) end
  return "<tostring failed>"
end

function M.errText(e)
  return M.safeToString(e, SANITIZE_STRING)
end

-- Vectors (game vec3 is cdata or a table with x/y/z) -----------------------

local function readXYZ(v)
  local x, y, z = v.x, v.y, v.z
  if type(x) == "number" and type(y) == "number" and type(z) == "number" then
    return x, y, z
  end
  if type(v) == "table" then
    x, y, z = rawget(v, 1), rawget(v, 2), rawget(v, 3)
    if type(x) == "number" and type(y) == "number" and type(z) == "number" then
      return x, y, z
    end
  end
  return nil
end

-- Returns {x, y, z} or nil; indexing cdata with a missing field raises.
function M.vec(v)
  local t = type(v)
  if t ~= "table" and t ~= "cdata" and t ~= "userdata" then return nil end
  local ok, x, y, z = pcall(readXYZ, v)
  if ok and x then return {x, y, z} end
  return nil
end

function M.length(a)
  return sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3])
end

-- Describe ------------------------------------------------------------------

local function countKeys(t)
  local n = 0
  local ok = pcall(function()
    for _ in next, t do
      n = n + 1
      if n >= COUNT_CAP then break end
    end
  end)
  return n, (not ok) or n >= COUNT_CAP
end

local function keyString(k)
  if type(k) == "string" then return M.truncate(k, MAX_KEY_STRING) end
  return M.safeToString(k, MAX_KEY_STRING)
end

local function uniqueKey(map, k)
  local s = keyString(k)
  if map[s] == nil then return s end
  local i = 2
  while map[s .. "#" .. i] ~= nil do i = i + 1 end
  return s .. "#" .. i
end

-- Map of key -> Lua type for a table (raw iteration, capped).
function M.keyTypes(t, cap)
  cap = cap or MAX_KEYS
  local out, n = {}, 0
  local truncated = false
  if type(t) ~= "table" then return out, false end
  pcall(function()
    for k, v in next, t do
      if n >= cap then truncated = true break end
      out[uniqueKey(out, k)] = type(v)
      n = n + 1
    end
  end)
  return out, truncated
end

local describeValue

local function describeMeta(t, node)
  local ok, mt = pcall(getmetatable, t)
  if not ok or mt == nil then return end
  node.metatable = true
  if type(mt) == "table" then
    local idx = rawget(mt, "__index")
    if type(idx) == "table" then
      node.meta_index = M.keyTypes(idx)
    end
  end
end

local function describeFields(t, node, depth, levels)
  node.fields = {}
  local listed = 0
  local ok, err = pcall(function()
    for k, v in next, t do
      if listed >= MAX_KEYS then node.truncated = true break end
      node.fields[uniqueKey(node.fields, k)] = describeValue(v, depth + 1, levels)
      listed = listed + 1
    end
  end)
  if not ok then node.error = M.errText(err) end
end

local function describeTable(t, depth, levels)
  local count, capped = countKeys(t)
  local node = {type = "table", count = count}
  if capped then node.count_capped = true end
  if depth == 0 or (depth <= levels and count <= SMALL_TABLE) then
    describeFields(t, node, depth, levels)
  end
  describeMeta(t, node)
  return node
end

describeValue = function(v, depth, levels)
  local t = type(v)
  if t == "number" then return {type = t, value = M.safeNumber(v)} end
  if t == "string" then return {type = t, value = M.truncate(v)} end
  if t == "boolean" then return {type = t, value = v} end
  if t == "nil" or t == "function" then return {type = t} end
  if t == "table" then return describeTable(v, depth, levels) end
  local node = {type = t, value = M.safeToString(v)}
  local xyz = M.vec(v)
  if xyz then node.xyz = {M.safeNumber(xyz[1]), M.safeNumber(xyz[2]), M.safeNumber(xyz[3])} end
  return node
end

-- Safe, JSON-ready introspection of any value. `levels` = how many nested
-- levels below the top table are expanded (only for small tables).
function M.describe(v, levels)
  local ok, node = pcall(describeValue, v, 0, levels or DEFAULT_LEVELS)
  if ok then return node end
  return {type = type(v), error = M.errText(node)}
end

-- Sanitize (plain data -> JSON-safe) ---------------------------------------

local function arrayLength(t)
  local n, maxIndex = 0, 0
  for k in next, t do
    if type(k) ~= "number" or k < 1 or k ~= floor(k) then return nil end
    n = n + 1
    if k > maxIndex then maxIndex = k end
  end
  if n > 0 and n == maxIndex then return n end
  return nil
end

local sanitizeValue

local function sanitizeTable(t, depth)
  if depth >= SANITIZE_DEPTH then return "<depth cap>" end
  local out = {}
  local n = arrayLength(t)
  if n then
    for i = 1, min(n, SANITIZE_KEYS) do out[i] = sanitizeValue(t[i], depth + 1) end
    return out
  end
  local listed = 0
  for k, v in next, t do
    if listed >= SANITIZE_KEYS then out["<truncated>"] = true break end
    out[uniqueKey(out, k)] = sanitizeValue(v, depth + 1)
    listed = listed + 1
  end
  return out
end

sanitizeValue = function(v, depth)
  local t = type(v)
  if t == "number" then return M.safeNumber(v) end
  if t == "string" then return M.truncate(v, SANITIZE_STRING) end
  if t == "boolean" or t == "nil" then return v end
  if t == "table" then return sanitizeTable(v, depth) end
  return "<" .. t .. ">"
end

-- Deep copy of plain data with every value JSON-safe (no cdata, functions,
-- NaN/inf, mixed keys). Arrays stay arrays.
function M.sanitize(v)
  local ok, out = pcall(sanitizeValue, v, 0)
  if ok then return out end
  return {sanitize_error = M.errText(out)}
end

-- Deep copy of plain data with every non-integer finite number rounded to 3
-- decimals (log size). Integers, strings, booleans, NaN/inf and non-table
-- values pass through unchanged; run it after sanitize.
local ROUND_SCALE, ROUND_MAX, ROUND_DEPTH = 1000, 1e12, 16

local function roundValue(v, depth)
  local t = type(v)
  if t == "number" then
    if v ~= v or v == huge or v == -huge or v == floor(v) or v > ROUND_MAX or v < -ROUND_MAX then return v end
    return floor(v * ROUND_SCALE + 0.5) / ROUND_SCALE
  end
  if t ~= "table" or depth >= ROUND_DEPTH then return v end
  local out = {}
  for k, x in next, v do out[k] = roundValue(x, depth + 1) end
  return out
end

function M.roundNumbers(v)
  local ok, out = pcall(roundValue, v, 0)
  if ok then return out end
  return v
end

-- Calls ---------------------------------------------------------------------

local function pack(...)
  return {n = select("#", ...), ...}
end

-- First candidate {name, fn} that returns non-nil. Returns value, name and a
-- list of attempts so the findings show which getter worked.
function M.firstOk(candidates, ...)
  local attempts = {}
  for _, c in ipairs(candidates) do
    local ok, v = pcall(c[2], ...)
    if ok and v ~= nil then
      attempts[#attempts + 1] = {name = c[1], ok = true}
      return v, c[1], attempts
    end
    attempts[#attempts + 1] = {name = c[1], ok = false, error = ok and "returned nil" or M.errText(v)}
  end
  return nil, nil, attempts
end

-- Runs fn and records every return value (described) or the error.
function M.capture(fn, ...)
  local r = pack(pcall(fn, ...))
  if not r[1] then return {ok = false, error = M.errText(r[2])} end
  local values = {}
  for i = 2, min(r.n, MAX_CAPTURE_VALUES + 1) do
    values[#values + 1] = M.describe(r[i])
  end
  return {ok = true, count = r.n - 1, values = values}
end

-- Stats ---------------------------------------------------------------------

-- min/p50/p95/max/mean of the finite numbers in `list` (same percentile
-- rule as the Python brain: sorted[floor(q * n)]).
function M.stats(list)
  local s, sum, skipped = {}, 0, 0
  for i = 1, #(list or {}) do
    local v = list[i]
    if M.isFinite(v) then
      s[#s + 1] = v
      sum = sum + v
    else
      skipped = skipped + 1
    end
  end
  local n = #s
  if n == 0 then return {n = 0, nonfinite = skipped} end
  table.sort(s)
  local function pick(q) return s[min(n, floor(q * n) + 1)] end
  return {n = n, min = s[1], p50 = pick(0.5), p95 = pick(0.95), max = s[n], mean = sum / n, nonfinite = skipped}
end

-- Appends to a capped list; returns false when the item was dropped.
function M.push(list, item, cap)
  if #list >= cap then return false end
  list[#list + 1] = item
  return true
end

-- Local frame (x forward, y left, z up) ------------------------------------

local function dot(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end

local function cross(a, b)
  return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]}
end

local function normalize(a)
  if not a then return nil end
  local l = sqrt(dot(a, a))
  if not (l > EPS) then return nil end
  return {a[1] / l, a[2] / l, a[3] / l}
end

-- Orthonormal vehicle basis from world forward/up vectors ({x,y,z}).
-- Up is re-orthogonalised so a pitched car still gets a clean frame.
function M.basis(fwd, up)
  local f = normalize(fwd)
  if not f then return nil end
  local u0 = normalize(up) or WORLD_UP
  local d = dot(u0, f)
  local u = normalize({u0[1] - d * f[1], u0[2] - d * f[2], u0[3] - d * f[3]})
  if not u then return nil end
  return {f = f, l = cross(u, f), u = u}
end

function M.toLocal(v, basis)
  return {dot(v, basis.f), dot(v, basis.l), dot(v, basis.u)}
end

function M.pointToLocal(p, origin, basis)
  return M.toLocal({p[1] - origin[1], p[2] - origin[2], p[3] - origin[3]}, basis)
end

-- Host validation -----------------------------------------------------------

local HOST_HELP = "allowed: IPv4 literal in 127/8, 10/8, 172.16/12, 192.168/16, or 'localhost'"

local function isPrivate(a, b)
  return a == 127 or a == 10 or (a == 172 and b >= 16 and b <= 31) or (a == 192 and b == 168)
end

-- Returns the IPv4 literal to use, or nil + message. Names are never
-- resolved: DNS would block a frame and the game sandbox rejects them.
function M.validateHost(host)
  if type(host) ~= "string" then return nil, "host must be a string (" .. HOST_HELP .. ")" end
  host = host:match("^%s*(.-)%s*$")
  if host:lower() == "localhost" then return "127.0.0.1" end
  local p = {host:match("^(%d+)%.(%d+)%.(%d+)%.(%d+)$")}
  if #p ~= 4 then return nil, "host '" .. host .. "' is not an IPv4 literal (" .. HOST_HELP .. ")" end
  for i = 1, 4 do
    p[i] = tonumber(p[i])
    if p[i] > 255 then return nil, "host '" .. host .. "' is not a valid IPv4 address" end
  end
  if not isPrivate(p[1], p[2]) then
    return nil, "host '" .. host .. "' is not a private address (" .. HOST_HELP .. ")"
  end
  return table.concat(p, ".")
end

function M.validatePort(port)
  local n = tonumber(port)
  if not n or n ~= floor(n) or n < 1 or n > 65535 then
    return nil, "port must be an integer 1-65535"
  end
  return n
end

-- Misc ------------------------------------------------------------------------

function M.timestamp()
  local ok, s = pcall(os.date, "%Y%m%d_%H%M%S")
  if ok and type(s) == "string" then return s end
  return "unknown_time"
end

function M.quote(s)
  return string.format("%q", tostring(s))
end

-- A Lua literal of a plain value (tables of strings, numbers and booleans;
-- numbers exact, a non-finite one as nil) for a queued command.
function M.literal(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do
      if type(k) == "string" or type(k) == "number" then out[#out + 1] = "[" .. M.literal(k) .. "]=" .. M.literal(x) end
    end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then
    return string.format("%q", v)
  elseif t == "number" then
    if v ~= v or v == math.huge or v == -math.huge then return "nil" end
    return string.format("%.17g", v)
  elseif t == "boolean" then
    return tostring(v)
  end
  return "nil"
end

return M
