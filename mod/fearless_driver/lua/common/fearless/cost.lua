-- Inclusive elapsed times. Sections can overlap, so their times do not add
-- up to the total. Clock functions return seconds, including injected clocks.
-- Per section the row also counts the frames in which it alone took over 8,
-- 16 and 33 ms (how often it stutters), and per row the worst frame's context:
-- its total, the sections that took over HOT_MS in it and the caller's
-- situation tag (m.situation, an optional function returning a short string).
local COST = {}
local Meter = {INTERVAL = 10, HOT_MS = 4}
Meter.__index = Meter
local floor, max = math.floor, math.max

function COST.clock()
  local name = "HighPerfTimer"
  local constructor = rawget(_G, name)
  if type(constructor) ~= "function" then
    name = "hptimer"
    constructor = rawget(_G, name)
  end
  if type(constructor) == "function" then
    local ok, timer = pcall(constructor)
    if ok and timer then
      -- The in-game Lua timer's stop() reads milliseconds without resetting.
      local function seconds() return timer:stop() / 1000 end
      local readable, value = pcall(seconds)
      if readable and value == value and value >= 0 and value < math.huge then return seconds, name end
    end
  end
  return os.clock, "os.clock"
end

-- totalName: the section that wraps a whole frame (the worst-frame context).
function COST.new(clock, names, totalName)
  local source = "injected"
  if not clock then clock, source = COST.clock() end
  local m = setmetatable({clock = clock, source = source, sections = {}, totalName = totalName or "frame",
    hot = {}}, Meter)
  for _, name in ipairs(names or {}) do m:register(name) end
  m:reset()
  return m
end

function Meter:register(name)
  local section = {calls = 0, total = 0, peak = 0, over = 0, over16 = 0, over33 = 0, frame = 0, ms = 0}
  self.sections[name] = section
  if name == self.totalName then self.total = section end
  return section
end

function Meter:reset()
  self.frames, self.timedFrames, self.seconds, self.maxDt, self.over33, self.over66 = 0, 0, 0, 0, 0, 0
  self.nhot, self.late, self.worstMs, self.worst, self.lastDt, self.tag = 0, 0, 0, nil, nil, nil
  for _, s in pairs(self.sections) do
    s.calls, s.total, s.peak, s.over, s.over16, s.over33, s.frame, s.ms, s.started = 0, 0, 0, 0, 0, 0, 0, 0, nil
  end
end

-- Work between updates (such as a debug draw or a queued message) is charged
-- to the most recent frame, or to the first one if the window just opened.
function Meter:add(name, ms)
  local s = self.sections[name] or self:register(name)
  local frame = max(1, self.frames)
  if s.frame ~= frame then s.frame, s.ms = frame, 0 end
  local before, after = s.ms, s.ms + ms
  if before <= 8 and after > 8 then s.over = s.over + 1 end
  if before <= 16 and after > 16 then s.over16 = s.over16 + 1 end
  if before <= 33 and after > 33 then s.over33 = s.over33 + 1 end
  if before <= self.HOT_MS and after > self.HOT_MS and s ~= self.total then
    self.nhot = self.nhot + 1
    self.hot[self.nhot] = name
  end
  -- outside the frame section (added after it ended): part of the frame's cost
  local total = self.total
  if total and s ~= total and total.frame == frame and total.ms > 0 then self.late = self.late + ms end
  s.calls, s.total, s.ms = s.calls + 1, s.total + ms, after
  s.peak = max(s.peak, after)
  -- Read the situation as the frame ends, but only for a frame that may be
  -- the row's worst (the tag is a string built per call).
  if s == total and after > self.worstMs then self.tag = self:situationTag() end
end

function Meter:situationTag()
  if not self.situation then return nil end
  local ok, value = pcall(self.situation)
  if ok and type(value) == "string" then return value end
  return nil
end

function Meter:start(name)
  local s = self.sections[name] or self:register(name)
  s.started = self.clock()
end

function Meter:stop(name)
  local s = self.sections[name]
  if not s or s.started == nil then return end
  local ms = (self.clock() - s.started) * 1000
  s.started = nil
  self:add(name, ms)
end

local function measured(m, name, started, ...)
  m:add(name, (m.clock() - started) * 1000)
  return ...
end

-- Preserve all return values without a closure or a result table per call.
function COST.measure(self, name, fn, ...)
  if not self then return fn(...) end
  return measured(self, name, self.clock(), fn(...))
end

Meter.measure = COST.measure

-- The frame that just ended competes for the row's worst one. It allocates
-- only when a new worst appears.
function Meter:settle()
  local total = self.total
  if not total or total.frame ~= max(1, self.frames) then return end
  local ms = total.ms + self.late
  if ms <= self.worstMs then return end
  local sections = {}
  for i = 1, self.nhot do
    local name = self.hot[i]
    sections[name] = floor(self.sections[name].ms * 100 + 0.5) / 100
  end
  local tag = self.tag or self:situationTag()
  self.worstMs = ms
  self.worst = {ms = floor(ms * 100 + 0.5) / 100, dt_ms = self.lastDt and floor(self.lastDt * 100000 + 0.5) / 100 or nil,
    tag = tag, sections = sections}
end

function Meter:frame(realDt)
  if self.frames > 0 then
    self:settle()
    self.nhot, self.late, self.tag = 0, 0, nil
  end
  self.frames = self.frames + 1
  self.lastDt = type(realDt) == "number" and realDt > 0 and realDt < math.huge and realDt or nil
  if type(realDt) ~= "number" or realDt <= 0 or realDt ~= realDt or realDt == math.huge then return end
  self.timedFrames = self.timedFrames + 1
  self.seconds = self.seconds + realDt
  self.maxDt = max(self.maxDt, realDt)
  if realDt > 0.033 then self.over33 = self.over33 + 1 end
  if realDt > 0.066 then self.over66 = self.over66 + 1 end
end

local function round(n) return floor(n * 100 + 0.5) / 100 end

function Meter:flush()
  if self.frames == 0 then return nil end
  self:settle()
  local n, secs = self.frames, self.seconds
  local row = {clock = self.source, frames = n, timed_frames = self.timedFrames,
    fps = secs > 0 and round(self.timedFrames / secs) or nil,
    mean_frame_ms = secs > 0 and round(1000 * secs / self.timedFrames) or nil,
    max_frame_ms = round(1000 * self.maxDt), over_33_ms = self.over33, over_66_ms = self.over66, sections = {}}
  for name, s in pairs(self.sections) do
    if s.calls > 0 then
      row.sections[name] = {calls = s.calls, total_ms = round(s.total), mean_ms = round(s.total / n),
        max_ms = round(s.peak), over_8_ms = s.over}
      -- rare: only when present, to keep the rows small
      if s.over16 > 0 then row.sections[name].over_16_ms = s.over16 end
      if s.over33 > 0 then row.sections[name].over_33_ms = s.over33 end
    end
  end
  row.worst_frame = self.worst
  self:reset()
  return row
end

function Meter.driverName(driver)
  if driver == "game" then return "game AI" end
  return driver or "manual"
end

return COST
