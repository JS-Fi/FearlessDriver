-- Black-box tests for the GE log (fearless_log) and the log contents written
-- through fearless_main, from docs/v0.2-plan.md §5.2 ("Loki") and §7 -- not
-- from the implementation.
-- Interpretations of the contract (also listed in the task report):
--   * `open(level, info)`: `info` carries `veh_id` and `jbeam` (the header
--     fields that are not the level, the schema or the module's own version).
--   * Header timing is not specified, so batch counts start after
--     open() + flush(), when the header is surely written.
--   * Records are told apart as: header (`type = "header"`), event
--     (`event` field), sample (anything else).
--   * "Ylimenevät pudotetaan": records arriving while the buffer is full are
--     the ones dropped; the buffered oldest 600 are kept.
--   * Counter and timing field names are not in the contract: stats() and
--     log_stats are searched for numbers by key fragments (p50, p95, write)
--     and by how much a counter grows.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FI = require("fake_input")
local json = require("json")

local LOG_PREFIX = "/fearless/logs/"
local LEVEL = "west_coast_usa"
local BATCH = 24
local BUFFER_LIMIT = 600
local NAME_PATTERN = "^/fearless/logs/" .. LEVEL .. "_%d%d%d%d%d%d%d%d_%d%d%d%d%d%d[_%d]*%.jsonl$"

-- Helpers ------------------------------------------------------------------

local function logPaths(game)
  local out = {}
  for path in pairs(game.files) do
    if path:sub(1, #LOG_PREFIX) == LOG_PREFIX then out[#out + 1] = path end
  end
  table.sort(out)
  return out
end

-- Every line of the file must decode (strict JSON) and the file must not end
-- in a partial line.
local function readJsonl(game, path)
  local data = game.files[path]
  T.ok(data ~= nil, "log file exists: " .. tostring(path))
  if #data > 0 then T.eq(data:sub(-1), "\n", path .. " ends with a newline") end
  local out, lineNo = {}, 0
  for line in data:gmatch("([^\n]*)\n") do
    lineNo = lineNo + 1
    T.ok(line ~= "", path .. ": no empty line (line " .. lineNo .. ")")
    local ok, rec = pcall(json.decode, line)
    T.ok(ok, path .. " line " .. lineNo .. " is valid JSON: " .. tostring(rec) .. " | " .. line:sub(1, 200))
    T.eq(type(rec), "table", path .. " line " .. lineNo .. " is a JSON object")
    out[#out + 1] = rec
  end
  return out
end

-- Like readJsonl, but after a failed write: returns the decoded records,
-- the number of lines that do not decode (a line cut by a partial write)
-- and the number of empty lines (the "\n" a retry starts with).
local function readJsonlLoose(game, path)
  local data = game.files[path]
  T.ok(data ~= nil, "log file exists: " .. tostring(path))
  if #data > 0 then T.eq(data:sub(-1), "\n", path .. " ends with a newline") end
  local out, broken, empty = {}, 0, 0
  for line in data:gmatch("([^\n]*)\n") do
    if line == "" then
      empty = empty + 1
    else
      local ok, rec = pcall(json.decode, line)
      if ok and type(rec) == "table" then out[#out + 1] = rec else broken = broken + 1 end
    end
  end
  return out, broken, empty
end

local function isHeader(r) return r.type == "header" end
local function isEvent(r) return r.event ~= nil end
local function isSample(r) return not isHeader(r) and not isEvent(r) end

local function filter(list, pred)
  local out = {}
  for _, r in ipairs(list) do if pred(r) then out[#out + 1] = r end end
  return out
end

local function eventsNamed(list, name)
  return filter(list, function(r) return r.event == name end)
end

local function opensWithMode(game, mode)
  local n = 0
  for _, o in ipairs(game.ioOpens) do if o.mode == mode then n = n + 1 end end
  return n
end

local function errorLogs(game)
  local n = 0
  for _, l in ipairs(game.logs) do if l.level == "E" then n = n + 1 end end
  return n
end

-- {"a.b.c" = number} for every number in a (nested) table.
local function flattenNumbers(t, prefix, out, depth)
  out = out or {}
  depth = depth or 0
  if type(t) ~= "table" or depth > 6 then return out end
  for k, v in pairs(t) do
    local key = (prefix and (prefix .. ".") or "") .. tostring(k)
    if type(v) == "number" then out[key] = v
    elseif type(v) == "table" then flattenNumbers(v, key, out, depth + 1) end
  end
  return out
end

-- A counter in `after` that grew by exactly `delta` from `before`.
local function counterGrewBy(before, after, delta)
  for k, v in pairs(after) do
    if v - (before[k] or 0) == delta then return k end
  end
  return nil
end

local function keysOf(t)
  local out = {}
  for k in pairs(t) do out[#out + 1] = k end
  table.sort(out)
  return table.concat(out, ", ")
end

-- A game with only fearless_log (and its dependency) loaded.
local function logGame()
  local game = W.gameLikeGE()
  local L = E.loadExtension(game.genv, E.GE_DIR, "fearless_log")
  return game, L
end

local function openLog(L)
  L.open(LEVEL, {veh_id = W.VEH_ID, jbeam = "etk800"})
end

-- Opens a file and makes sure the header is on disk; returns its path.
local function openFlushed(game, L)
  openLog(L)
  L.flush()
  local paths = logPaths(game)
  T.eq(#paths, 1, "one log file after open + flush")
  return paths[1]
end

local function addSamples(L, from, to)
  for i = from, to do L.sample({seq = i, speed = 1.5}) end
end

-- Full fearless_main ----------------------------------------------------------

local function main(game) return rawget(game.genv, "fearless_main") end
local function logMod(game) return rawget(game.genv, "fearless_log") end

-- fearless_main loaded as the mod manager would; car messages counted by kind
-- (the car looks up fearless_main.onVehicleMessage at every call, so a
-- wrapper on the module table sees them all).
local function mainGame()
  local game = W.gameLikeGE()
  local M = E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  game.received = {}
  local orig = M.onVehicleMessage
  M.onVehicleMessage = function(m, ...)
    local kind = type(m) == "table" and m.kind or "?"
    game.received[kind] = (game.received[kind] or 0) + 1
    return orig(m, ...)
  end
  S.steps(game, 3)
  return game, M
end

local function stepUntil(game, cond, maxFrames)
  for i = 1, maxFrames do
    S.step(game)
    if cond(game) then return i end
  end
  return nil
end

-- toggle() with the GPS route a -> b -> c until GE mirrors DRIVING.
local function startRun(game)
  W.setGpsRoute(game, {"a", "b", "c"})
  main(game).toggle()
  local n = stepUntil(game, function(g) return main(g).getState().state == "driving" end, 60)
  T.ok(n, "AI run reached driving; GE state: " .. tostring(main(game).getState().state))
  return main(game).getState().run_id
end

local function allRecords(game)
  local out = {}
  for _, path in ipairs(logPaths(game)) do
    for _, r in ipairs(readJsonl(game, path)) do out[#out + 1] = r end
  end
  return out
end

-- fearless_log alone ------------------------------------------------------------

T.test("log: header first, every line valid JSONL, file name <level>_<YYYYmmdd_HHMMSS>[_n].jsonl", function()
  local game, L = logGame()
  openLog(L)
  addSamples(L, 1, 5)
  L.event("test_event", {value = 3})
  L.flush()
  local paths = logPaths(game)
  T.eq(#paths, 1, "one log file")
  T.ok(paths[1]:match(NAME_PATTERN), "file name pattern: " .. paths[1])
  local recs = readJsonl(game, paths[1])
  local h = recs[1]
  T.eq(h.type, "header", "first line is the header")
  T.eq(h.schema, 1, "header.schema")
  T.eq(type(h.mod_version), "string", "header.mod_version is a string")
  T.eq(h.level, LEVEL, "header.level")
  T.eq(h.veh_id, W.VEH_ID, "header.veh_id")
  T.eq(#filter(recs, isHeader), 1, "exactly one header")
  local samples = filter(recs, isSample)
  T.eq(#samples, 5, "five samples")
  for i, s in ipairs(samples) do T.eq(s.seq, i, "sample order") end
  local ev = eventsNamed(recs, "test_event")
  T.eq(#ev, 1, "one test_event")
  T.eq(ev[1].value, 3, "event field kept")

  -- A second file in the same second gets a distinct name.
  openLog(L)
  L.flush()
  local paths2 = logPaths(game)
  T.eq(#paths2, 2, "open() starts a new file")
  for _, p in ipairs(paths2) do T.ok(p:match(NAME_PATTERN), "file name pattern: " .. p) end
end)

T.test("log: one io.open(path, 'a') per 24 records; flush() writes at once", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  local opens0 = opensWithMode(game, "a")
  local lines0 = #readJsonl(game, path)
  addSamples(L, 1, BATCH - 1)
  T.eq(opensWithMode(game, "a") - opens0, 0, "no write before 24 records")
  T.eq(#readJsonl(game, path), lines0, "nothing written yet")
  addSamples(L, BATCH, BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 1, "one append open at 24 records")
  T.eq(#game.ioOpens > 0 and game.ioOpens[#game.ioOpens].path, path, "the append goes to the current file")
  T.eq(#filter(readJsonl(game, path), isSample), BATCH, "24 samples written in one batch")
  addSamples(L, BATCH + 1, BATCH + 5)
  T.eq(opensWithMode(game, "a") - opens0, 1, "5 more records stay buffered")
  L.flush()
  T.eq(opensWithMode(game, "a") - opens0, 2, "flush() opens once")
  local samples = filter(readJsonl(game, path), isSample)
  T.eq(#samples, BATCH + 5, "all 29 samples on disk after flush")
  for i, s in ipairs(samples) do T.eq(s.seq, i, "sample order") end
end)

T.test("log: buffer limit 600 drops and counts; the next successful write starts with log_dropped(n)", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  local stats0 = flattenNumbers(L.stats())
  game.ioFail = true
  addSamples(L, 1, BUFFER_LIMIT + 100)
  local dropKey = counterGrewBy(stats0, flattenNumbers(L.stats()), 100)
  T.ok(dropKey, "stats() has a counter that grew by the 100 dropped records; stats: " .. keysOf(flattenNumbers(L.stats())))
  game.ioFail = false
  L.flush()
  local recs = readJsonl(game, path)
  local afterHeader = filter(recs, function(r) return not isHeader(r) end)
  T.ok(afterHeader[1], "records written after the failure")
  T.eq(afterHeader[1].event, "log_dropped", "first record after the failure is log_dropped")
  T.eq(afterHeader[1].n, 100, "log_dropped.n")
  local samples = filter(recs, isSample)
  T.eq(#samples, BUFFER_LIMIT, "the buffer kept 600 records")
  -- Interpretation: the buffered (oldest) records survive, the newest are dropped.
  T.eq(samples[1].seq, 1, "first kept sample")
  T.eq(samples[#samples].seq, BUFFER_LIMIT, "last kept sample")
  T.eq(#eventsNamed(recs, "log_dropped"), 1, "one log_dropped")
  T.eq(#eventsNamed(recs, "log_retry"), 0, "no log_retry after an open error (nothing was written)")
end)

T.test("log: an open error is logged once per file; retried after 24 new records, not on every record", function()
  local game, L = logGame()
  openFlushed(game, L)
  local opens0, errs0 = opensWithMode(game, "a"), errorLogs(game)
  game.ioFail = true
  addSamples(L, 1, BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 1, "first attempt at 24 records")
  T.eq(errorLogs(game) - errs0, 1, "the failure is logged with log('E')")
  addSamples(L, BATCH + 1, 2 * BATCH - 1)
  T.eq(opensWithMode(game, "a") - opens0, 1, "no retry before 24 new records")
  addSamples(L, 2 * BATCH, 2 * BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 2, "retry after 24 new records")
  addSamples(L, 2 * BATCH + 1, 5 * BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 5, "one attempt per 24 records")
  T.eq(errorLogs(game) - errs0, 1, "still only one error line for this file")
  -- A new file gets its own (single) error line.
  openLog(L)
  addSamples(L, 1, 3 * BATCH)
  T.eq(errorLogs(game) - errs0, 2, "one error line for the second file")
  -- Writing recovers.
  game.ioFail = false
  L.flush()
  local paths = logPaths(game)
  T.ok(#paths >= 1, "a log file exists after recovery")
end)

for _, mode in ipairs({"ioWriteFail", "ioCloseFail"}) do
  T.test("log: " .. mode .. " (nil, err without raising) keeps the buffer, logs once, retries after 24 records", function()
    local game, L = logGame()
    local path = openFlushed(game, L)
    local opens0, errs0 = opensWithMode(game, "a"), errorLogs(game)
    local samples0 = #filter(readJsonl(game, path), isSample)
    game[mode] = true
    addSamples(L, 1, BATCH)
    T.eq(opensWithMode(game, "a") - opens0, 1, "first attempt at 24 records")
    T.eq(errorLogs(game) - errs0, 1, "the failure is logged with log('E')")
    T.eq(#filter(readJsonl(game, path), isSample), samples0, "nothing on disk")
    addSamples(L, BATCH + 1, 2 * BATCH - 1)
    T.eq(opensWithMode(game, "a") - opens0, 1, "no retry before 24 new records")
    addSamples(L, 2 * BATCH, 2 * BATCH)
    T.eq(opensWithMode(game, "a") - opens0, 2, "retry after 24 new records")
    T.eq(errorLogs(game) - errs0, 1, "still only one error line")
    game[mode] = false
    addSamples(L, 2 * BATCH + 1, 3 * BATCH)
    T.eq(opensWithMode(game, "a") - opens0, 3, "the next retry succeeds")
    local recs, broken, empty = readJsonlLoose(game, path)
    T.eq(broken, 0, "no broken line (nothing reached the file)")
    T.eq(empty, 1, "the retry starts with one newline")
    local samples = filter(recs, isSample)
    T.eq(#samples, 3 * BATCH, "every buffered record written after recovery")
    for i, sm in ipairs(samples) do T.eq(sm.seq, i, "sample order") end
    local retry = eventsNamed(recs, "log_retry")
    T.eq(#retry, 1, "one log_retry")
    T.eq(retry[1].failed_writes, 2, "log_retry.failed_writes")
    T.eq(retry[1].records, 3 * BATCH, "log_retry.records")
  end)
end

T.test("log: a partial write then failure -> retry starts with \\n + log_retry; at most one broken line, nothing lost", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  L.event("before", {})
  L.flush()
  local opens0, len0 = opensWithMode(game, "a"), #game.files[path]
  game.ioWritePartial = 150 -- a few whole lines and a cut one
  addSamples(L, 1, BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 1, "one failed attempt")
  T.eq(#game.files[path], len0 + 150, "150 bytes of the batch reached the file")
  T.ok(game.files[path]:sub(-1) ~= "\n", "the failed write left a cut line")
  game.ioWritePartial = nil
  addSamples(L, BATCH + 1, 2 * BATCH)
  T.eq(opensWithMode(game, "a") - opens0, 2, "the retry succeeds")
  local data = game.files[path]
  T.ok(data:find("\n\n", 1, true) == nil, "the newline ends the cut line (no empty line)")
  local recs, broken, empty = readJsonlLoose(game, path)
  T.eq(broken, 1, "exactly one broken line")
  T.eq(empty, 0, "no empty line")
  local seen = {}
  for _, sm in ipairs(filter(recs, isSample)) do seen[sm.seq] = (seen[sm.seq] or 0) + 1 end
  for i = 1, 2 * BATCH do T.ok(seen[i], "sample " .. i .. " present") end
  T.ok((seen[1] or 0) == 2, "the first sample of the failed batch appears twice (dedupe in analysis)")
  local retry = eventsNamed(recs, "log_retry")
  T.eq(#retry, 1, "one log_retry")
  T.eq(retry[1].failed_writes, 1, "log_retry.failed_writes")
  T.eq(retry[1].records, 2 * BATCH, "log_retry.records = buffered records retried")
  T.ok(type(retry[1].error) == "string" and retry[1].error:find("No space", 1, true), "log_retry.error")
  T.ok(retry[1].ge_frame ~= nil and retry[1].ge_t ~= nil, "log_retry has ge_frame and ge_t")
  -- The retry record comes right after the newline that ends the cut line.
  local cutEnd = data:find("\n", len0 + 151, true)
  T.ok(cutEnd and data:sub(cutEnd + 1):find('"log_retry"', 1, true) < data:sub(cutEnd + 1):find("\n", 1, true),
    "log_retry is the first line after the cut line")
  -- A later write carries no new marker.
  addSamples(L, 2 * BATCH + 1, 3 * BATCH)
  T.eq(#eventsNamed((readJsonlLoose(game, path)), "log_retry"), 1, "log_retry only once")
end)

T.test("log: no log_retry and no empty line when no write failed", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  addSamples(L, 1, 3 * BATCH)
  L.flush()
  local recs = readJsonl(game, path)
  T.eq(#eventsNamed(recs, "log_retry"), 0, "no log_retry")
end)

T.test("log: an unencodable record (function, NaN, inf) does not break the file", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  L.sample({seq = 1})
  L.sample({seq = 2, bad = function() end})
  L.sample({seq = 3, bad = 0 / 0})
  L.sample({seq = 4, bad = math.huge})
  L.event("bad_event", {bad = function() end})
  L.sample({seq = 5})
  L.flush()
  addSamples(L, 6, 6 + BATCH)  -- a full batch after the bad records
  L.flush()
  local recs = readJsonl(game, path) -- asserts every line is valid JSON
  local seqs = {}
  for _, s in ipairs(filter(recs, isSample)) do seqs[s.seq] = (seqs[s.seq] or 0) + 1 end
  T.eq(seqs[1], 1, "the record before the bad ones is written")
  T.eq(seqs[5], 1, "the record after the bad ones is written")
  for i = 6, 6 + BATCH do T.eq(seqs[i], 1, "later record " .. i .. " written once") end
end)

T.test("log: close() writes log_stats (p50/p95 ms, write time > 0) and flushes; closed log ignores records", function()
  local game, L = logGame()
  local path = openFlushed(game, L)
  game.ioWriteCost = 0.002
  addSamples(L, 1, BATCH + 6) -- one batch written, 6 left in the buffer
  L.close()
  local recs = readJsonl(game, path)
  T.eq(#filter(recs, isSample), BATCH + 6, "close() flushed the remaining records")
  local st = eventsNamed(recs, "log_stats")
  T.eq(#st, 1, "one log_stats event")
  local nums = flattenNumbers(st[1])
  local p50, p95, writePositive
  for k, v in pairs(nums) do
    if k:find("p50") then p50 = true end
    if k:find("p95") then p95 = true end
    if k:find("write") and (k:find("p50") or k:find("p95")) and v > 0 then writePositive = true end
  end
  T.ok(p50, "log_stats has a p50 value; fields: " .. keysOf(nums))
  T.ok(p95, "log_stats has a p95 value; fields: " .. keysOf(nums))
  T.ok(writePositive, "write time p50/p95 > 0 with ioWriteCost > 0; fields: " .. keysOf(nums))

  -- Closed: records are skipped (and counted), nothing is opened.
  local opens, data = #game.ioOpens, game.files[path]
  local stats0 = flattenNumbers(L.stats())
  addSamples(L, 1, 2)
  L.event("late", {})
  L.flush()
  T.eq(#game.ioOpens, opens, "no io.open while closed")
  T.eq(game.files[path], data, "file unchanged while closed")
  T.eq(#logPaths(game), 1, "no new file while closed")
  T.ok(counterGrewBy(stats0, flattenNumbers(L.stats()), 3),
    "stats() counts the 3 skipped records; stats: " .. keysOf(flattenNumbers(L.stats())))
end)

T.test("log: never opened -> sample/event create no file", function()
  local game, L = logGame()
  addSamples(L, 1, 2 * BATCH)
  L.event("x", {})
  L.flush()
  T.eq(#logPaths(game), 0, "no log file")
  T.eq(#game.ioOpens, 0, "no io.open")
end)

T.test("log: stats() returns counters", function()
  local game, L = logGame()
  openFlushed(game, L)
  local s0 = L.stats()
  T.eq(type(s0), "table", "stats() returns a table")
  addSamples(L, 1, BATCH)
  local s1 = L.stats()
  T.eq(type(s1), "table", "stats() returns a table")
  local nums = flattenNumbers(s1)
  T.ok(next(nums) ~= nil, "stats() has numeric counters")
  T.ok(counterGrewBy(flattenNumbers(s0), nums, BATCH) or counterGrewBy(flattenNumbers(s0), nums, 1),
    "a counter grew with the 24 written records (by 24 records or 1 batch); stats: " .. keysOf(nums))
end)

-- Through fearless_main --------------------------------------------------------

T.test("log via fearless_main: car samples carry the §7 car fields and the GE fields; AI events logged", function()
  local game, M = mainGame()
  -- A refusal first (no GPS route) -> ai_refused(source ge).
  W.clearGpsRoute(game)
  M.toggle()
  S.steps(game, 2)
  local runId = startRun(game)
  T.eq(type(runId), "string", "run id")
  S.inject(game, "steering", 0.02, FI.FILTER_KBD) -- sub-threshold: lastInputs.local exists
  S.steps(game, 90)
  S.inject(game, "throttle", 0.5, FI.FILTER_KBD)    -- the player takes over
  local n = stepUntil(game, function(g) return main(g).getState().state == "manual" end, 10)
  T.ok(n, "override -> GE manual")
  S.steps(game, 3)
  logMod(game).flush()
  T.ok(#logPaths(game) >= 1, "fearless_main opened a log file on load (level loaded)")
  local recs = allRecords(game)

  local driving = filter(recs, function(r) return isSample(r) and r.ge_state == "driving" end)
  T.ok(#driving >= 20, "samples logged while driving: " .. #driving)
  local s = driving[#driving]
  T.eq(s.kind, nil, "sample.kind removed")
  for _, k in ipairs({"driver", "input", "elec", "local", "speed", "pos", "dir", "vframe", "state",
      "ge_frame", "ge_t", "ge_state", "dist_to_goal", "route"}) do
    T.ok(s[k] ~= nil, "sample field " .. k)
  end
  T.eq(s.driver, "ai", "sample.driver while driving")
  T.eq(s.state, "driving", "sample.state (car)")
  T.eq(s.run_id, runId, "sample.run_id")
  T.eq(type(s.ge_frame), "number", "sample.ge_frame")
  T.eq(type(s.ge_t), "number", "sample.ge_t")
  -- Car at the origin, first path point at node a (origin): 0 + distToTarget.
  local dist = (50 + math.sqrt(20 * 20 + 30 * 30))
  T.near(s.dist_to_goal, dist, 1e-3, "sample.dist_to_goal")
  T.eq(type(s.route), "table", "sample.route")
  T.ok(#s.route >= 1 and #s.route <= 10, "route has 1..10 points: " .. #s.route)
  local sawB, sawC = false, false
  for _, p in ipairs(s.route) do
    T.eq(#p, 3, "route point {forward, left, up}")
    if math.abs(p[1] - 50) < 1e-6 and math.abs(p[2]) < 1e-6 then sawB = true end
    if math.abs(p[1] - 80) < 1e-6 and math.abs(p[2] - 20) < 1e-6 then sawC = true end
  end
  T.ok(sawB, "route has node b 50 m ahead")
  T.ok(sawC, "route has node c 80 m ahead, 20 m left")
  for i = 2, #driving do
    T.ok(driving[i].ge_frame >= driving[i - 1].ge_frame, "ge_frame does not go back")
  end

  local refused = eventsNamed(recs, "ai_refused")
  T.ok(#refused >= 1, "ai_refused logged")
  T.eq(refused[1].reason, "no_route", "ai_refused.reason")
  T.eq(refused[1].source, "ge", "ai_refused.source")
  for _, name in ipairs({"ai_start_sent", "ai_on", "override"}) do
    local ev = eventsNamed(recs, name)
    T.ok(#ev >= 1, name .. " logged")
    T.eq(ev[1].run_id, runId, name .. ".run_id")
    T.eq(type(ev[1].ge_frame), "number", name .. ".ge_frame")
    T.eq(type(ev[1].ge_t), "number", name .. ".ge_t")
    T.eq(ev[1].veh_id, W.VEH_ID, name .. ".veh_id")
  end
  T.ok(game.received.sample and game.received.sample > 0, "samples arrived")
end)

T.test("log via fearless_main: new file on mission start and vehicle switch (old one flushed first); mission end closes", function()
  local game, M = mainGame()
  local L = logMod(game)
  L.flush()
  local paths0 = logPaths(game)
  T.eq(#paths0, 1, "one file after load")
  local first = paths0[1]
  startRun(game)
  S.steps(game, 190) -- ~63 samples: not a multiple of 24, some are still buffered
  local received = game.received.sample or 0
  T.ok(received > BATCH, "samples received: " .. received)

  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  local inFirst = #filter(readJsonl(game, first), isSample)
  T.eq(inFirst, received, "every sample received before the switch is in the old file")
  L.flush()
  local paths1 = logPaths(game)
  T.eq(#paths1, 2, "vehicle switch starts a new file")

  S.steps(game, 5)
  E.hook(game.genv, "onClientStartMission", "levels/" .. LEVEL .. "/main.level.json")
  L.flush()
  local paths2 = logPaths(game)
  T.eq(#paths2, 3, "mission start starts a new file")
  for _, p in ipairs(paths2) do
    local recs = readJsonl(game, p)
    T.eq(recs[1] and recs[1].type, "header", p .. ": header first")
  end

  -- Which file is the current one: the one not in paths1.
  local seen, current = {}, nil
  for _, p in ipairs(paths1) do seen[p] = true end
  for _, p in ipairs(paths2) do if not seen[p] then current = p end end
  S.steps(game, 5)
  E.hook(game.genv, "onClientEndMission")
  local recs = readJsonl(game, current)
  T.eq(#eventsNamed(recs, "log_stats"), 1, "mission end closed the file (log_stats written)")
  local opens = #game.ioOpens
  S.inject(game, "throttle", 0.5, FI.FILTER_KBD) -- the old car keeps sending samples
  S.steps(game, 2 * BATCH)
  L.flush()
  T.eq(#game.ioOpens, opens, "nothing written after the mission end")
  T.eq(#logPaths(game), 3, "no new file after the mission end")
end)

-- Log slimming (v0.3 §8) -----------------------------------------------------------

local function simulatedDrive(fps, seconds)
  local oldDt = W.FRAME_DT
  W.FRAME_DT = 1 / fps
  local game, M = mainGame()
  local ok, err = pcall(function()
    startRun(game)
    local from = #allRecords(game)
    logMod(game).flush()
    from = #allRecords(game)
    S.steps(game, math.floor(fps * seconds))
    logMod(game).flush()
    game.driveRecords = {}
    local all = allRecords(game)
    for i = from + 1, #all do game.driveRecords[#game.driveRecords + 1] = all[i] end
  end)
  W.FRAME_DT = oldDt
  if not ok then error(err, 0) end
  return game, M
end

T.test("log slimming: samples are logged at ~20 Hz at 68 fps", function()
  local game = simulatedDrive(68, 10)
  local n = #filter(game.driveRecords, function(r) return isSample(r) end)
  T.ok(n >= 190 and n <= 210, "samples in 10 simulated seconds: " .. n)
end)

T.test("log slimming: route on every 5th sample only", function()
  local game = simulatedDrive(68, 5)
  local samples = filter(game.driveRecords, function(r) return isSample(r) end)
  local withRoute = filter(samples, function(r) return r.route ~= nil end)
  T.ok(#withRoute >= 1, "some samples keep the route")
  T.ok(#withRoute <= math.ceil(#samples / 5) + 1, "route on about every 5th: " .. #withRoute .. "/" .. #samples)
  T.ok(#withRoute < #samples, "not on every sample")
end)

T.test("log slimming: size budget, <= 16000 bytes per simulated second", function()
  local game = simulatedDrive(68, 10)
  local bytes = 0
  for _, path in ipairs(logPaths(game)) do bytes = bytes + #game.files[path] end
  local perSecond = bytes / 10
  local sampleBytes = 0
  for _, r in ipairs(filter(game.driveRecords, isSample)) do sampleBytes = sampleBytes + #json.encode(r) + 1 end
  print(string.format("  sample bytes/s %.0f, other %.0f", sampleBytes / 10, perSecond - sampleBytes / 10))
  print(string.format("  measured log size: %.0f bytes/s (%.1f MB/h)", perSecond, perSecond * 3600 / 1e6))
  T.ok(perSecond <= 16000, "bytes per simulated second: " .. perSecond)
end)

T.test("util.roundNumbers: floats to 3 decimals, integers/strings/non-finite unchanged", function()
  local U = E.loadExtension(E.newEnv({}), E.GE_DIR, "fearless_util")
  local r = U.roundNumbers({a = 1.23456, b = -2.34567, c = 5, d = "x1.23456", e = {f = 0.0004, g = {-1.0005, 7}},
    list = {0.12349, 2}, nan = 0 / 0, inf = 1 / 0, ninf = -1 / 0, t = true})
  T.eq(r.a, 1.235, "positive")
  T.eq(r.b, -2.346, "negative")
  T.eq(r.c, 5, "integer")
  T.eq(r.d, "x1.23456", "string")
  T.eq(r.e.f, 0, "tiny rounds to zero")
  T.ok(1 / r.e.f > 0, "no negative zero")
  T.ok(r.e.g[1] == -1 or r.e.g[1] == -1.001 or r.e.g[1] == -1.0, "nested negative: " .. tostring(r.e.g[1]))
  T.eq(r.e.g[2], 7, "nested integer")
  T.eq(r.list[1], 0.123, "array float")
  T.eq(r.list[2], 2, "array integer")
  T.ok(r.nan ~= r.nan, "nan kept")
  T.eq(r.inf, math.huge, "inf kept")
  T.eq(r.ninf, -math.huge, "-inf kept")
  T.eq(r.t, true, "boolean")
  T.eq(U.roundNumbers("s"), "s", "non-table")
  local src = {x = 1.23456}
  U.roundNumbers(src)
  T.eq(src.x, 1.23456, "input not mutated")
end)

T.test("log slimming: logged floats have at most 3 decimals", function()
  local game = simulatedDrive(68, 3)
  local checked = 0
  for _, r in ipairs(game.driveRecords) do
    if isSample(r) and type(r.speed) == "number" then
      checked = checked + 1
      T.ok(math.abs(r.speed * 1000 - math.floor(r.speed * 1000 + 0.5)) < 1e-6, "speed rounded: " .. r.speed)
    end
  end
  T.ok(checked > 0, "samples checked")
end)

T.test("log slimming: ai_mode and route_done only for the run's or the player's car", function()
  local game = mainGame()
  startRun(game)
  logMod(game).flush()
  local before = #allRecords(game)
  E.hook(game.genv, "onAiModeChange", W.OTHER_ID + 50, "traffic")
  E.hook(game.genv, "onAiRouteDone", W.OTHER_ID + 50)
  E.hook(game.genv, "onAiModeChange", W.VEH_ID, "span")
  E.hook(game.genv, "onAiRouteDone", W.VEH_ID)
  logMod(game).flush()
  local all, mine = allRecords(game), {}
  for i = before + 1, #all do mine[#mine + 1] = all[i] end
  for _, r in ipairs(mine) do
    if r.event == "ai_mode" or r.event == "route_done" then
      T.eq(r.ai_veh_id, W.VEH_ID, r.event .. " only for our car")
    end
  end
  T.ok(#eventsNamed(mine, "ai_mode") >= 1, "own ai_mode logged")
  T.ok(#eventsNamed(mine, "route_done") >= 1, "own route_done logged")
end)

T.test("log slimming: button release logs released once (no stale duplicate)", function()
  local game = mainGame()
  local runId = startRun(game)
  main(game).toggle() -- release
  S.steps(game, 40)
  logMod(game).flush()
  local rel = filter(eventsNamed(allRecords(game), "released"), function(r) return true end)
  T.eq(#rel, 1, "released logged once")
  T.eq(rel[1].source, "ge", "the GE entry is the one kept")
  T.ok(runId ~= nil, "had a run")
end)

return T
