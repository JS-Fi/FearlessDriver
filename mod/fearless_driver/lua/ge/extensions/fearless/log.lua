-- fearless_log: JSONL drive log of the Fearless Driver mod (docs/v0.2-plan.md 5.2, 7).
--
-- One file per level load / vehicle switch:
--   /fearless/logs/<level>_<YYYYmmdd_HHMMSS>[_n].jsonl (user folder)
-- The first line is a header, then one JSON object per sample or event.
-- Records are buffered and written in batches of 24 with one
-- io.open(path, "a") per batch, like the game's rally/vehicleCapture.lua,
-- so a frame never pays for more than one file open. The buffer is capped
-- at 600 records (10 s at 60 fps); overflow is dropped, counted and
-- reported with a `log_dropped` event at the start of the next write.
-- A failed file:write / file:close may leave part of the batch in the file;
-- the whole batch is retried (no data loss), and the next successful write
-- starts with "\n" (ends a cut line) and a `log_retry` event, so at most
-- one line per failed attempt is broken and the records of the failed
-- batch may appear twice.
-- Nothing here raises: a logging failure must never break the caller's
-- frame or block commands to the car.
local M = {}
M.dependencies = {"fearless_util"}

local LOG_TAG = "fearless"
local LOG_DIR = "/fearless/logs"
local SCHEMA = 1
local DEFAULT_MOD_VERSION = "0.4.16"
local BATCH = 24                 -- records per write
local BUFFER_CAP = 600           -- records kept while the file cannot be written
local STATS_INTERVAL_S = 60      -- log_stats event period (real time)
local TIMING_CAP = 2000          -- batch timings kept for p50/p95
local MAX_NAME_N = 999           -- _n suffixes tried for a unique file name
local SCAN_DEPTH = 16

local huge, floor = math.huge, math.floor

local file = nil                 -- per-file state while open, nil when closed
local ignored = 0                -- records offered while closed
local tickFrames, tickT = 0, 0   -- for the log's own events
local statsTimer = 0
local usedPaths = {}             -- names handed out this session

local function U() return rawget(_G, "fearless_util") end

local function logMsg(level, msg)
  local f = rawget(_G, "log")
  if type(f) == "function" then pcall(f, level, LOG_TAG, msg) end
end

local function errText(e)
  local u = U()
  if u then return u.errText(e) end
  return tostring(e)
end

-- os.clockhp (seconds, high resolution) with os.clock as the fallback.
local function clock()
  local o = rawget(_G, "os")
  local f = o and (rawget(o, "clockhp") or rawget(o, "clock"))
  if type(f) ~= "function" then return 0 end
  local ok, t = pcall(f)
  if ok and type(t) == "number" then return t end
  return 0
end

-- Encoding --------------------------------------------------------------------

local function nonFinite(v, depth)
  local t = type(v)
  if t == "number" then return v ~= v or v == huge or v == -huge end
  if t ~= "table" then return t == "cdata" or t == "userdata" or t == "function" end
  if depth > SCAN_DEPTH then return true end
  for k, x in next, v do
    if type(k) == "number" and nonFinite(k, depth + 1) then return true end
    if nonFinite(x, depth + 1) then return true end
  end
  return false
end

-- JSON line for one record, or nil + error. Non-finite numbers (and values
-- JSON cannot hold) are replaced by util.sanitize first: the game encoder
-- would write them as 9e999, which strict readers reject.
local function encode(rec)
  local je = rawget(_G, "jsonEncode")
  if type(je) ~= "function" then return nil, "jsonEncode missing" end
  local ok, dirty = pcall(nonFinite, rec, 0)
  if not ok or dirty then
    local u = U()
    if not u then return nil, "fearless_util missing" end
    rec = u.sanitize(rec)
  end
  local uR = U()
  if uR then rec = uR.roundNumbers(rec) end
  local okE, s = pcall(je, rec)
  if not okE then return nil, errText(s) end
  if type(s) ~= "string" then return nil, "jsonEncode returned " .. type(s) end
  return s
end

-- Paths -----------------------------------------------------------------------

local function fileExists(path)
  local fs = rawget(_G, "FS")
  if not fs then return false end
  local ok, r = pcall(function() return fs:fileExists(path) end)
  return ok and r == true
end

local function createDir()
  local fs = rawget(_G, "FS")
  if not fs then return end
  local ok, err = pcall(function() return fs:directoryCreate(LOG_DIR, true) end)
  if not ok then logMsg("W", "FS:directoryCreate(" .. LOG_DIR .. ") failed: " .. errText(err)) end
end

local function safeName(s)
  if type(s) ~= "string" or s == "" then return "nolevel" end
  return (s:gsub("[^%w%-]", "_"))
end

local function timestamp()
  local u = U()
  if u then return u.timestamp() end
  return "unknown_time"
end

local function uniquePath(level)
  local base = LOG_DIR .. "/" .. safeName(level) .. "_" .. timestamp()
  local path = base .. ".jsonl"
  local n = 1
  while (usedPaths[path] or fileExists(path)) and n < MAX_NAME_N do
    n = n + 1
    path = base .. "_" .. n .. ".jsonl"
  end
  usedPaths[path] = true
  return path
end

-- Timings ---------------------------------------------------------------------

local function pushTiming(list, ms)
  if #list >= TIMING_CAP then table.remove(list, 1) end
  list[#list + 1] = ms
end

local function summary(list)
  local u = U()
  local s = u and u.stats(list) or {n = 0}
  return {n = s.n, p50 = s.p50, p95 = s.p95, max = s.max}
end

local function fileStats(f)
  return {path = f and f.path or nil, open = f ~= nil, batches = f and f.batches or 0,
    records = f and f.records or 0, buffered = f and #f.buffer or 0, dropped = f and f.dropped or 0,
    dropped_total = f and f.droppedTotal or 0, encode_errors = f and f.encodeErrors or 0,
    open_errors = f and f.openErrors or 0, ignored = ignored,
    encode_ms = summary(f and f.encodeMs or {}), write_ms = summary(f and f.writeMs or {})}
end

-- Writing ---------------------------------------------------------------------

local function ownEvent(name, fields)
  local rec = {event = name, ge_frame = tickFrames, ge_t = tickT, veh_id = file and file.vehId or nil}
  for k, v in pairs(fields or {}) do rec[k] = v end
  return rec
end

-- One batch: encode everything buffered (plus a pending header, a
-- log_retry and a log_dropped event), then one io.open(path, "a"). Returns
-- true on success.
-- After a failed write or close part of the previous attempt may already be
-- in the file (possibly a cut line). The retry then starts with "\n", which
-- ends that line (at most one broken line per failed attempt), and a
-- log_retry event; records
-- of the failed batch may appear twice, which the analysis dedupes by
-- (type, vframe) for samples and (event, ge_frame) for events.
local function writeBatch(f)
  local main = rawget(_G, "fearless_main")
  local cost = main and main.cost
  local start = cost and cost.clock()
  local t0 = clock()
  local lines = {}
  if f.header then lines[1] = f.header end
  if f.writeFailures > 0 then
    local s = encode(ownEvent("log_retry", {failed_writes = f.writeFailures, records = #f.buffer,
      error = f.lastWriteError}))
    if s then lines[#lines + 1] = s end
  end
  if f.dropped > 0 then
    local s = encode(ownEvent("log_dropped", {n = f.dropped}))
    if s then lines[#lines + 1] = s end
  end
  local encoded = 0
  for i = 1, #f.buffer do
    local s, err = encode(f.buffer[i])
    if s then
      lines[#lines + 1] = s
      encoded = encoded + 1
    else
      f.encodeErrors = f.encodeErrors + 1
      if f.encodeErrors == 1 then logMsg("W", "log record dropped (encode failed): " .. tostring(err)) end
    end
  end
  local t1 = clock()
  local encodedAt = cost and cost.clock()
  if cost then cost:add("log_encode", (encodedAt - start) * 1000) end
  if #lines == 0 then
    f.buffer, f.sinceFail, f.failed = {}, 0, false
    return true
  end
  local data = table.concat(lines, "\n") .. "\n"
  if f.writeFailures > 0 then data = "\n" .. data end
  local io_ = rawget(_G, "io")
  local okO, h, openErr = pcall(function() return io_.open(f.path, "a") end)
  if not okO or not h then
    if cost then cost:add("log_write", (cost.clock() - encodedAt) * 1000) end
    f.openErrors = f.openErrors + 1
    f.failed, f.sinceFail = true, 0
    if not f.errorLogged then
      f.errorLogged = true
      logMsg("E", "cannot open " .. f.path .. " for writing: " .. errText(okO and openErr or h))
    end
    return false
  end
  -- file:write and file:close report a failure as (nil, message) without
  -- raising: a falsy return counts as a write failure too.
  local closed = false
  local okW, werr = pcall(function()
    local okWrite, wErr = h:write(data)
    if not okWrite then error(wErr or "write failed", 0) end
    closed = true
    local okClose, cErr = h:close()
    if not okClose then error(cErr or "close failed", 0) end
  end)
  local t2 = clock()
  if cost then cost:add("log_write", (cost.clock() - encodedAt) * 1000) end
  if not okW then
    if not closed then pcall(function() h:close() end) end
    f.openErrors = f.openErrors + 1
    f.failed, f.sinceFail = true, 0
    f.writeFailures, f.lastWriteError = f.writeFailures + 1, errText(werr)
    if not f.errorLogged then
      f.errorLogged = true
      logMsg("E", "cannot write " .. f.path .. ": " .. errText(werr))
    end
    return false
  end
  f.header, f.dropped = nil, 0
  f.writeFailures, f.lastWriteError = 0, nil
  f.records = f.records + encoded
  f.rowsWritten, f.bytesWritten = f.rowsWritten + #lines, f.bytesWritten + #data
  f.batches = f.batches + 1
  f.buffer, f.sinceFail, f.failed = {}, 0, false
  pushTiming(f.encodeMs, (t1 - t0) * 1000)
  pushTiming(f.writeMs, (t2 - t1) * 1000)
  return true
end

local function add(rec)
  local f = file
  if not f then
    ignored = ignored + 1
    return false
  end
  local kept = true
  if #f.buffer >= BUFFER_CAP then
    f.dropped = f.dropped + 1
    f.droppedTotal = f.droppedTotal + 1
    kept = false
  else
    f.buffer[#f.buffer + 1] = rec
  end
  if f.failed then
    f.sinceFail = f.sinceFail + 1
    if f.sinceFail >= BATCH then writeBatch(f) end
  elseif #f.buffer >= BATCH then
    writeBatch(f)
  end
  return kept
end

-- Public API --------------------------------------------------------------------

-- Closes the current file (if any) and starts a new one.
-- info: {veh_id, jbeam, mod_version}. Returns the path.
function M.open(level, info)
  local ok, res = pcall(function()
    if file then M.close() end
    info = type(info) == "table" and info or {}
    createDir()
    local path = uniquePath(level)
    local f = {path = path, vehId = info.veh_id, buffer = {}, dropped = 0, droppedTotal = 0,
      encodeErrors = 0, openErrors = 0, records = 0, batches = 0, rowsWritten = 0, bytesWritten = 0, failed = false, sinceFail = 0,
      writeFailures = 0, lastWriteError = nil, errorLogged = false, encodeMs = {}, writeMs = {}}
    f.header = encode({type = "header", schema = SCHEMA, mod_version = info.mod_version or DEFAULT_MOD_VERSION,
      level = level, veh_id = info.veh_id, jbeam = info.jbeam, created = timestamp()})
    file = f
    statsTimer = 0
    logMsg("I", "logging to " .. path)
    return path
  end)
  if ok then return res end
  logMsg("E", "log open failed: " .. errText(res))
  return nil
end

-- A sample: the car's fields (kind removed) plus the GE fields.
function M.sample(rec)
  if type(rec) ~= "table" then return false end
  rec.kind = nil
  local ok, kept = pcall(add, rec)
  return ok and kept
end

function M.event(name, fields)
  if type(name) ~= "string" then return false end
  local ok, kept = pcall(function()
    local rec = {event = name}
    if type(fields) == "table" then
      for k, v in pairs(fields) do if k ~= "event" then rec[k] = v end end
    end
    if rec.ge_frame == nil then rec.ge_frame = tickFrames end
    if rec.ge_t == nil then rec.ge_t = tickT end
    return add(rec)
  end)
  return ok and kept
end

-- Writes the buffer now. Returns true when nothing is left unwritten.
function M.flush()
  local f = file
  if not f then return false end
  if #f.buffer == 0 and not f.header and f.dropped == 0 then return true end
  local ok, res = pcall(writeBatch, f)
  return ok and res
end

-- Writes a final log_stats event, flushes and closes.
function M.close()
  local f = file
  if not f then return false end
  pcall(function()
    f.buffer[#f.buffer + 1] = ownEvent("log_stats", fileStats(f))
  end)
  local ok = M.flush()
  file = nil
  return ok
end

-- Per-frame clock (dtReal) for the log's own events and the periodic
-- log_stats event.
function M.tick(dtReal)
  if type(dtReal) ~= "number" or dtReal ~= dtReal or dtReal < 0 or dtReal == huge then dtReal = 0 end
  tickFrames = tickFrames + 1
  tickT = tickT + dtReal
  if not file then return end
  statsTimer = statsTimer + dtReal
  if statsTimer >= STATS_INTERVAL_S then
    statsTimer = statsTimer - floor(statsTimer / STATS_INTERVAL_S) * STATS_INTERVAL_S
    pcall(add, ownEvent("log_stats", fileStats(file)))
  end
end

-- Counters and batch timings (p50/p95 ms) of the current file.
function M.stats()
  local ok, s = pcall(fileStats, file)
  if ok then return s end
  return {open = file ~= nil, error = errText(s)}
end

function M.costCounts()
  if not file then return 0, 0 end
  return file.rowsWritten, file.bytesWritten
end

function M.isOpen() return file ~= nil end

function M.onExtensionUnloaded()
  if file then pcall(M.close) end
end

return M
