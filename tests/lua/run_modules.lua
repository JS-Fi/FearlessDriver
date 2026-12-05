-- Runs the named test modules in one process: `luajit tests/lua/run_modules.lua test_a test_b`
-- from the repo root. Same setup as run_tests.lua (only package.path), so a module
-- behaves here as it does in the full suite. Used by tools/run_lua_tests.sh.
package.path = "tests/lua/?.lua;" .. package.path

local T = require("testlib")

if #arg == 0 then
  io.stderr:write("usage: luajit tests/lua/run_modules.lua <module> [module ...]\n")
  os.exit(2)
end

for _, name in ipairs(arg) do
  name = name:gsub("%.lua$", "")
  local ok, err = pcall(require, name)
  if not ok then
    io.stderr:write("ERROR: cannot load test module '", name, "': ", tostring(err), "\n")
    os.exit(2)
  end
end

os.exit(T.run() and 0 or 1)
