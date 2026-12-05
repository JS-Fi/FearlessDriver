-- Minimal pure-Lua JSON for the offline tests. Stands in for the game's
-- jsonEncode/jsonDecode and is deliberately strict: NaN/inf, functions,
-- cdata, userdata and mixed-key tables raise, so the tests catch values
-- that would not survive the real encoder.
local J = {}

local ESCAPES = {['"'] = '\\"', ["\\"] = "\\\\", ["\b"] = "\\b", ["\f"] = "\\f",
  ["\n"] = "\\n", ["\r"] = "\\r", ["\t"] = "\\t"}

local encodeValue

-- JSON text must be UTF-8 (Python's reader rejects anything else).
local function checkUtf8(s)
  local i, n = 1, #s
  while i <= n do
    local b = s:byte(i)
    local len = b < 0x80 and 1 or (b >= 0xC2 and b < 0xE0) and 2 or (b >= 0xE0 and b < 0xF0) and 3
      or (b >= 0xF0 and b < 0xF5) and 4 or nil
    if not len or i + len - 1 > n then error("json: invalid UTF-8 at byte " .. i) end
    for j = i + 1, i + len - 1 do
      local c = s:byte(j)
      if c < 0x80 or c > 0xBF then error("json: invalid UTF-8 at byte " .. j) end
    end
    i = i + len
  end
end

local function encodeString(s)
  checkUtf8(s)
  return '"' .. s:gsub('[%c"\\]', function(c)
    return ESCAPES[c] or string.format("\\u%04x", c:byte())
  end) .. '"'
end

local function encodeNumber(n)
  if n ~= n or n == math.huge or n == -math.huge then error("json: non-finite number") end
  if n == math.floor(n) and math.abs(n) < 1e15 then return string.format("%d", n) end
  return string.format("%.17g", n)
end

local function tableKind(t)
  local n, maxIndex, strings = 0, 0, 0
  for k in pairs(t) do
    n = n + 1
    if type(k) == "number" and k >= 1 and k == math.floor(k) then
      if k > maxIndex then maxIndex = k end
    elseif type(k) == "string" then
      strings = strings + 1
    else
      error("json: unsupported key type " .. type(k))
    end
  end
  if n == 0 then return "object" end
  if strings == n then return "object" end
  if strings == 0 and maxIndex == n then return "array", n end
  error("json: mixed or sparse table keys")
end

local function encodeTable(t, depth)
  if depth > 64 then error("json: too deep") end
  local kind, n = tableKind(t)
  local parts = {}
  if kind == "array" then
    for i = 1, n do parts[i] = encodeValue(t[i], depth + 1) end
    return "[" .. table.concat(parts, ",") .. "]"
  end
  for k, v in pairs(t) do
    parts[#parts + 1] = encodeString(k) .. ":" .. encodeValue(v, depth + 1)
  end
  table.sort(parts)
  return "{" .. table.concat(parts, ",") .. "}"
end

encodeValue = function(v, depth)
  local t = type(v)
  if t == "nil" then return "null" end
  if t == "boolean" then return tostring(v) end
  if t == "number" then return encodeNumber(v) end
  if t == "string" then return encodeString(v) end
  if t == "table" then return encodeTable(v, depth) end
  error("json: cannot encode " .. t)
end

function J.encode(v) return encodeValue(v, 0) end

-- Decoder ---------------------------------------------------------------------

local decodeValue

local function skip(s, i)
  return s:find("[^ \t\r\n]", i) or #s + 1
end

local function decodeString(s, i)
  local out, j = {}, i + 1
  while true do
    local c = s:sub(j, j)
    if c == "" then error("json: unterminated string") end
    if c == '"' then return table.concat(out), j + 1 end
    if c == "\\" then
      local e = s:sub(j + 1, j + 1)
      local map = {b = "\b", f = "\f", n = "\n", r = "\r", t = "\t", ['"'] = '"', ["\\"] = "\\", ["/"] = "/"}
      if e == "u" then
        local code = tonumber(s:sub(j + 2, j + 5), 16)
        out[#out + 1] = code < 128 and string.char(code) or "?"
        j = j + 6
      else
        out[#out + 1] = map[e] or error("json: bad escape")
        j = j + 2
      end
    else
      out[#out + 1] = c
      j = j + 1
    end
  end
end

local function decodeArray(s, i)
  local out = {}
  i = skip(s, i + 1)
  if s:sub(i, i) == "]" then return out, i + 1 end
  while true do
    local v
    v, i = decodeValue(s, i)
    out[#out + 1] = v
    i = skip(s, i)
    local c = s:sub(i, i)
    if c == "]" then return out, i + 1 end
    if c ~= "," then error("json: expected , or ]") end
    i = skip(s, i + 1)
  end
end

local function decodeObject(s, i)
  local out = {}
  i = skip(s, i + 1)
  if s:sub(i, i) == "}" then return out, i + 1 end
  while true do
    local k
    k, i = decodeString(s, i)
    i = skip(s, i)
    if s:sub(i, i) ~= ":" then error("json: expected :") end
    local v
    v, i = decodeValue(s, skip(s, i + 1))
    out[k] = v
    i = skip(s, i)
    local c = s:sub(i, i)
    if c == "}" then return out, i + 1 end
    if c ~= "," then error("json: expected , or }") end
    i = skip(s, i + 1)
  end
end

decodeValue = function(s, i)
  i = skip(s, i)
  local c = s:sub(i, i)
  if c == "{" then return decodeObject(s, i) end
  if c == "[" then return decodeArray(s, i) end
  if c == '"' then return decodeString(s, i) end
  if s:sub(i, i + 3) == "true" then return true, i + 4 end
  if s:sub(i, i + 4) == "false" then return false, i + 5 end
  if s:sub(i, i + 3) == "null" then return nil, i + 4 end
  local num = s:match("^-?%d+%.?%d*[eE]?[-+]?%d*", i)
  if num and #num > 0 then return tonumber(num), i + #num end
  error("json: unexpected character at " .. i)
end

function J.decode(s)
  if type(s) ~= "string" then error("json: decode expects a string") end
  local v, i = decodeValue(s, 1)
  if skip(s, i) <= #s then error("json: trailing data") end
  return v
end

return J
