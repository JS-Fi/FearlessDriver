-- Tiny test runner and assertions (no busted available).
local T = {tests = {}}

function T.test(name, fn)
  T.tests[#T.tests + 1] = {name = name, fn = fn}
end

local function fail(msg, level)
  error(msg, (level or 1) + 2)
end

function T.ok(v, msg)
  if not v then fail("expected truthy: " .. tostring(msg)) end
  return v
end

function T.eq(actual, expected, msg)
  if actual ~= expected then
    fail(string.format("%s: expected %s, got %s", tostring(msg), tostring(expected), tostring(actual)))
  end
end

function T.near(actual, expected, tol, msg)
  if type(actual) ~= "number" or math.abs(actual - expected) > (tol or 1e-9) then
    fail(string.format("%s: expected ~%s, got %s", tostring(msg), tostring(expected), tostring(actual)))
  end
end

local function deepEqual(a, b, path)
  if a ~= a and b ~= b then return true end -- NaN == NaN for round trips
  if type(a) ~= type(b) then return false, path .. ": type " .. type(a) .. " vs " .. type(b) end
  if type(a) ~= "table" then
    if a == b then return true end
    return false, path .. ": " .. tostring(a) .. " vs " .. tostring(b)
  end
  for k, v in pairs(a) do
    local ok, where = deepEqual(v, b[k], path .. "." .. tostring(k))
    if not ok then return false, where end
  end
  for k in pairs(b) do
    if a[k] == nil then return false, path .. "." .. tostring(k) .. ": missing" end
  end
  return true
end

function T.deepEq(a, b, msg)
  local ok, where = deepEqual(a, b, "")
  if not ok then fail(tostring(msg) .. ": differs at " .. tostring(where)) end
end

function T.noThrow(fn, msg)
  local ok, err = pcall(fn)
  if not ok then fail(tostring(msg) .. ": threw " .. tostring(err)) end
end

function T.run()
  local passed, failed = 0, 0
  for _, t in ipairs(T.tests) do
    local ok, err = xpcall(t.fn, debug.traceback)
    if ok then
      passed = passed + 1
    else
      failed = failed + 1
      io.write("FAIL ", t.name, "\n  ", tostring(err), "\n")
    end
  end
  io.write(string.format("%d passed, %d failed, %d total\n", passed, failed, passed + failed))
  return failed == 0
end

return T
