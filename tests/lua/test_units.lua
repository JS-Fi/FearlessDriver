-- Items 1-3: syntax of every mod file, fearless_util helpers.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local json = require("json")
local ffi = require("ffi")

local function modFiles()
  local p = assert(io.popen("find mod/fearless_driver -name '*.lua' | sort"))
  local list = {}
  for line in p:lines() do list[#list + 1] = line end
  p:close()
  return list
end

T.test("syntax: every mod Lua file compiles", function()
  local files = modFiles()
  T.ok(#files >= 8, "expected at least 8 mod files, found " .. #files)
  for _, path in ipairs(files) do
    local chunk, err = loadfile(path)
    T.ok(chunk, path .. ": " .. tostring(err))
  end
end)

local function util()
  local env = E.newEnv({})
  local U = E.loadExtension(env, E.GE_DIR, "fearless_util")
  return U, env
end

-- describe ----------------------------------------------------------------------

T.test("util.describe: nested tables, functions and levels", function()
  local U, env = util()
  local d = U.describe({a = 1, s = "x", f = print, b = {c = "y", d = {e = 1}}})
  T.eq(d.type, "table", "top type")
  T.eq(d.count, 4, "top count")
  T.eq(d.fields.a.value, 1, "number value")
  T.eq(d.fields.f.type, "function", "function type")
  T.eq(d.fields.b.fields.c.value, "y", "one nested level expanded")
  T.eq(d.fields.b.fields.d.count, 1, "second level counted")
  T.eq(d.fields.b.fields.d.fields, nil, "second level not expanded by default")
  T.ok(U.describe({b = {d = {e = 1}}}, 2).fields.b.fields.d.fields.e, "levels=2 expands deeper")
  T.noThrow(function() json.encode(d) end, "describe output is strict JSON")
  T.eq(#E.leaks(env), 0, "no leaked globals")
end)

T.test("util.describe: cdata, vec3 cdata and NaN/inf", function()
  local U = util()
  local arr = U.describe(ffi.new("int[3]"))
  T.eq(arr.type, "cdata", "cdata type")
  T.eq(type(arr.value), "string", "cdata tostring")
  T.eq(arr.xyz, nil, "int[3] has no x/y/z (indexing raises, caught)")
  local v = U.describe(W.vec3(1, 2, 3))
  T.deepEq(v.xyz, {1, 2, 3}, "vec3 xyz")
  T.eq(U.describe(0 / 0).value, "nan", "nan")
  T.eq(U.describe(1 / 0).value, "inf", "inf")
  T.eq(U.describe(-1 / 0).value, "-inf", "-inf")
  T.noThrow(function() json.encode({arr, v, U.describe({x = 0 / 0, y = W.vec3(0 / 0, 1, 1)})}) end, "JSON-safe")
end)

T.test("util.describe: raising metatables never escape", function()
  local U = util()
  local boom = function() error("boom") end
  local evil = setmetatable({k = 1}, {__index = boom, __newindex = boom, __pairs = boom,
    __len = boom, __tostring = boom, __eq = boom})
  local d = U.describe(evil)
  T.eq(d.type, "table", "described")
  T.ok(d.metatable, "metatable flagged")
  T.eq(d.fields.k.value, 1, "raw fields still listed")
  local keyed = U.describe({[evil] = true})
  T.ok(keyed.fields["<tostring failed>"], "raising __tostring key is replaced")
  T.eq(U.vec(evil), nil, "vec on raising __index returns nil")
  local locked = U.describe(setmetatable({}, {__metatable = "locked"}))
  T.ok(locked.metatable, "protected metatable flagged")
  T.noThrow(function() json.encode({d, keyed, locked}) end, "JSON-safe")
end)

T.test("util.describe: big tables are capped, long strings truncated", function()
  local U = util()
  local big = {}
  for i = 1, 500 do big["k" .. i] = i end
  local d = U.describe(big)
  T.eq(d.count, 500, "full count")
  T.ok(d.truncated, "truncated flag")
  local n = 0
  for _ in pairs(d.fields) do n = n + 1 end
  T.eq(n, 200, "fields capped at 200")
  local s = U.describe(string.rep("a", 300))
  T.eq(s.value, string.rep("a", 120) .. "...(300 chars)", "string truncated to 120")
  T.eq(U.truncate("a\0b\1c"), "a?b?c", "control characters replaced")
  local cut = U.describe(string.rep("a", 119) .. string.rep("\195\164", 10)).value
  T.noThrow(function() json.encode(cut) end, "truncation keeps UTF-8 valid")
  T.eq(cut:sub(1, 119), string.rep("a", 119), "cut before the split character")
end)

T.test("util.sanitize: JSON-safe deep copy", function()
  local U = util()
  local s = U.sanitize({list = {1, 0 / 0, 1 / 0}, mixed = {1, 2, x = 3}, f = print, c = ffi.new("int[1]"),
    [1.5] = "frac", nested = {{a = true}}, empty = {}})
  T.deepEq(s.list, {1, "nan", "inf"}, "array stays array, non-finite as strings")
  T.eq(s.mixed["1"], 1, "mixed table becomes object")
  T.eq(s.f, "<function>", "function replaced")
  T.eq(s.c, "<cdata>", "cdata replaced")
  T.eq(s["1.5"], "frac", "number key stringified")
  T.noThrow(function() json.encode(s) end, "strict JSON")
end)

-- stats ---------------------------------------------------------------------------

T.test("util.stats: empty, single, percentiles, non-finite", function()
  local U = util()
  T.deepEq(U.stats({}), {n = 0, nonfinite = 0}, "empty")
  T.deepEq(U.stats(nil), {n = 0, nonfinite = 0}, "nil")
  local one = U.stats({5})
  T.eq(one.min, 5, "single min") T.eq(one.p50, 5, "single p50")
  T.eq(one.p95, 5, "single p95") T.eq(one.max, 5, "single max")
  local list = {}
  for i = 100, 1, -1 do list[#list + 1] = i end
  list[#list + 1] = 0 / 0
  local st = U.stats(list)
  T.eq(st.n, 100, "n") T.eq(st.min, 1, "min") T.eq(st.max, 100, "max")
  T.eq(st.p50, 51, "p50 = sorted[floor(0.5 n)] (0-based, as in Python)")
  T.eq(st.p95, 96, "p95") T.eq(st.nonfinite, 1, "NaN skipped") T.near(st.mean, 50.5, 1e-9, "mean")
end)

-- local frame -----------------------------------------------------------------------

T.test("util local frame: vehicle facing +Y", function()
  local U = util()
  local b = U.basis({0, 1, 0}, {0, 0, 1})
  local ahead = U.pointToLocal({0, 10, 0}, {0, 0, 0}, b)
  T.near(ahead[1], 10, 1e-9, "ahead x") T.near(ahead[2], 0, 1e-9, "ahead y")
  local left = U.pointToLocal({-5, 0, 0}, {0, 0, 0}, b)
  T.ok(left[2] > 0, "point to the left has y > 0") T.near(left[1], 0, 1e-9, "left x")
  local moved = U.pointToLocal({100, 210, 5}, {100, 200, 5}, b)
  T.near(moved[1], 10, 1e-9, "origin offset")
  local pitched = U.basis({0, 2, 0}, {0, 0.1, 1})   -- unnormalised, up not orthogonal
  T.near(U.toLocal({0, 3, 0}, pitched)[1], 3, 1e-9, "re-orthogonalised up")
  T.eq(U.basis({0, 0, 0}, {0, 0, 1}), nil, "zero forward gives nil")
  T.ok(U.basis({1, 0, 0}, nil), "missing up falls back to world up")
end)

T.test("util.validateHost / validatePort", function()
  local U = util()
  T.eq(U.validateHost("192.168.1.20"), "192.168.1.20", "private LAN")
  T.eq(U.validateHost(" localhost "), "127.0.0.1", "localhost")
  T.eq(U.validateHost("10.0.0.1"), "10.0.0.1", "10/8")
  T.eq(U.validateHost("172.31.255.1"), "172.31.255.1", "172.16/12")
  for _, bad in ipairs({"8.8.8.8", "gaming-pc.local", "172.32.0.1", "300.1.1.1", "1.2.3", "", 42}) do
    local ip, err = U.validateHost(bad)
    T.eq(ip, nil, "refused " .. tostring(bad))
    T.ok(type(err) == "string", "message for " .. tostring(bad))
  end
  T.eq(U.validatePort(47800), 47800, "port") T.eq(U.validatePort("47800"), 47800, "port string")
  T.eq(U.validatePort(0), nil, "port 0") T.eq(U.validatePort(1.5), nil, "fractional port")
end)

return T
