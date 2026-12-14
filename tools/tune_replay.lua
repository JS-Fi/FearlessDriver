-- Offline replay of the self-tuning thresholds (docs/self-tune-plan.md 9,
-- item 11): feeds the meet_sample, stand_sample and knob_sample events of JSONL logs
-- through the pure fearless/tune and prints every change and a summary.
--   luajit tools/tune_replay.lua <log.jsonl> [<log.jsonl> ...]   (from the repo root)
-- One tuning state runs through all the files in the order given, like a
-- game session's tune.json would. The mapping from a sample to outcomes is
-- fearless/tune's classify, the same function GE runs on the own AI's run;
-- a sample missing the fields it needs (an older car) is skipped.
package.path = "mod/fearless_driver/lua/common/?.lua;tests/lua/?.lua;" .. package.path

local TUNE = require("fearless/tune")
local json = require("json")

if #arg == 0 then
  io.stderr:write("usage: luajit tools/tune_replay.lua <log.jsonl> [...]\n")
  os.exit(2)
end

local MAPPING = {meet_sample = true, stand_sample = true, knob_sample = true}

local state = TUNE.new()
local stats = {}
for _, name in ipairs(TUNE.NAMES) do
  stats[name] = {start = TUNE.value(state, name), path = {TUNE.value(state, name)}, changes = 0, samples = 0}
end
local used, skipped, undecodable = {}, {}, 0

local function apply(file, lineNo, rec, kind, name, arg)
  local ch
  if kind == "veto" then
    ch = TUNE.veto(state, name, "*", arg)
  elseif kind == "track" then
    ch = TUNE.track(state, name, "*", arg)
  else
    ch = TUNE.stair(state, name, "*", arg)
  end
  stats[name].samples = stats[name].samples + 1
  if ch then
    local s = stats[name]
    s.changes = s.changes + 1
    s.path[#s.path + 1] = ch.new
    print(string.format("%s:%d t=%s %-14s %s -> %s (%s%s, n=%d)", file:match("[^/]*$"), lineNo,
      tostring(rec.ge_t or "?"), name, ch.old, ch.new, ch.why, ch.q and (", q=" .. ch.q) or "", ch.n))
  end
end

for _, file in ipairs(arg) do
  local fh, err = io.open(file, "r")
  if not fh then
    io.stderr:write("cannot open " .. file .. ": " .. tostring(err) .. "\n")
    os.exit(1)
  end
  local lineNo = 0
  for line in fh:lines() do
    lineNo = lineNo + 1
    local ev = line:match('"event":"([%a_]+)"')
    if ev and MAPPING[ev] then
      local ok, rec = pcall(json.decode, line)
      if not ok or type(rec) ~= "table" then
        undecodable = undecodable + 1
      else
        local list = (rec.drv == nil or rec.drv == "own") and TUNE.classify(ev, rec) or {}
        if #list > 0 then
          used[ev] = (used[ev] or 0) + 1
          for _, c in ipairs(list) do apply(file, lineNo, rec, c.kind, c.name, c.arg) end
        else
          skipped[ev] = (skipped[ev] or 0) + 1
        end
      end
    end
  end
  fh:close()
end

print("")
print("== summary ==")
for _, ev in ipairs({"meet_sample", "stand_sample", "knob_sample"}) do
  print(string.format("%-13s used %d, skipped %d", ev, used[ev] or 0, skipped[ev] or 0))
end
if undecodable > 0 then print("undecodable lines: " .. undecodable) end
for _, name in ipairs(TUNE.NAMES) do
  local s, P = stats[name], TUNE.PARAMS[name]
  local parts = {}
  for i, v in ipairs(s.path) do
    if i > 12 then parts[#parts + 1] = "..." break end
    parts[#parts + 1] = tostring(v)
  end
  print(string.format("%-14s %s%s: start %s, tuned %s, applied %s, %d changes from %d samples; trajectory %s",
    name, P.kind, P.shadow and " (shadow)" or "", s.start, TUNE.value(state, name), TUNE.applied(state, name),
    s.changes, s.samples, table.concat(parts, " > ")))
end
