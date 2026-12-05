-- Inclusive elapsed times. Sections can overlap, so their times do not add
-- up to the total. Clock functions return seconds, including injected clocks.
local COST = {}
local Meter = {INTERVAL = 10}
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

function COST.new(clock, names)
  local source = "injected"
  if not clock then clock, source = COST.clock() end
  local m = setmetatable({clock = clock, source = source, sections = {}}, Meter)
  for _, name in ipairs(names or {}) do m:register(name) end
  m:reset()
  return m
end

function Meter:register(name)
  local section = {calls = 0, total = 0, peak = 0, over = 0, frame = 0, ms = 0}
  self.sections[name] = section
  return section
end

function Meter:reset()
  self.frames, self.timedFrames, self.seconds, self.maxDt, self.over33, self.over66 = 0, 0, 0, 0, 0, 0
  for _, s in pairs(self.sections) do
    s.calls, s.total, s.peak, s.over, s.frame, s.ms, s.started = 0, 0, 0, 0, 0, 0, nil
  end
end

-- Work between updates (such as a debug draw or a queued message) is charged
-- to the most recent frame, or to the first one if the window just opened.
function Meter:add(name, ms)
  local s = self.sections[name] or self:register(name)
  local frame = max(1, self.frames)
  if s.frame ~= frame then s.frame, s.ms = frame, 0 end
  if s.ms <= 8 and s.ms + ms > 8 then s.over = s.over + 1 end
  s.calls, s.total, s.ms = s.calls + 1, s.total + ms, s.ms + ms
  s.peak = max(s.peak, s.ms)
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

function Meter:frame(realDt)
  self.frames = self.frames + 1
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
  local n, secs = self.frames, self.seconds
  local row = {clock = self.source, frames = n, timed_frames = self.timedFrames,
    fps = secs > 0 and round(self.timedFrames / secs) or nil,
    mean_frame_ms = secs > 0 and round(1000 * secs / self.timedFrames) or nil,
    max_frame_ms = round(1000 * self.maxDt), over_33_ms = self.over33, over_66_ms = self.over66, sections = {}}
  for name, s in pairs(self.sections) do
    if s.calls > 0 then
      row.sections[name] = {calls = s.calls, total_ms = round(s.total), mean_ms = round(s.total / n),
        max_ms = round(s.peak), over_8_ms = s.over}
    end
  end
  self:reset()
  return row
end

function Meter.driverName(driver)
  if driver == "game" then return "game AI" end
  return driver or "manual"
end

return COST
