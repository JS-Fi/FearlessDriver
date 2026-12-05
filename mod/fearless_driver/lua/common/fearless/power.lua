-- fearless/power: the car's full-throttle acceleration envelope, learned
-- during the run (docs/briefs/v0.4.3-traffic.md Part 3, 0.4.3 5f). Pure
-- maths, no game globals: fearless_vown feeds it every frame and its pass's
-- wish profile (VEH.wishProf) takes the envelope where it is measured. The
-- driving profile plans the grip estimate's acceleration at every speed
-- (fearless/speed has no engine model): a weak car is over-estimated, a
-- strong one treated the same, and above the speed where the engine (not
-- the grip) limits every car is over-estimated (the 27.11. etkk: 7.6 m/s^2
-- realised at 10-20 m/s and 2.3 at 50-55 against a planned ~4.2-4.5).
--
--   new() -> e
--   step(e, dt, u, grade, ok) -> a | nil
--        one frame: u the forward speed (m/s), grade the sine of the climb
--        (+ uphill), ok = full throttle (pedal >= FULL), no brake, no shift,
--        no slip / traction intervention, no slide, a plain drive. After
--        SETTLE s of ok frames (the engine's torque follows the pedal with a
--        lag) each WIN s span's mean acceleration plus gravity's pull
--        (g * grade: the level road's equivalent) is one sample of the
--        span's mean speed's BIN m/s bin; a not-ok frame drops the span.
--        Returns the sample when one closes.
--   add(e, v, a)  one sample at speed v (step's, and the tests')
--   at(e, v) -> a, measured | nil
--        the envelope at v: a bin counts with N_MIN samples, its value the
--        P-th percentile of its last KEEP samples (robust: a gust, a bump).
--        Between two adjacent counted bins' centres linear; within a counted
--        bin towards a side with no adjacent counted bin flat (its own
--        value); above the highest bin's centre the constant-power
--        extrapolation a_m v_m / v (measured = true within that bin, false
--        beyond it); a highest bin centred below POWER_V is flat within it
--        and unknown (nil) beyond it (0.4.8 fix B: a launch is no power limit;
--        fix D M3: only with a >= POWER_TRACTION_A, a lower a is the engine's power: constant power). A speed in no counted bin below the highest (a gap
--        between counted bins: a shift or a weak gear may lie there, Codex
--        5e/5f #3), below the lowest bin, no counted bin: nil (unknown, the
--        caller keeps today's value).
--   accel(e, v, aToday, traction) -> a
--        the pass's acceleration at v: the envelope where measured, capped
--        by the physical traction (the grip limit without its estimate
--        share); beyond the highest bin the extrapolation only lowers
--        today's value (constant power is an upper bound: drag grows, a
--        higher gear pulls less); unknown -> aToday.
--   bins(e) -> {{v = centre, a = value, n = samples}, ...} (the counted bins, for the log)
--   (0.4.7 pass-047 4) A traction-limited sample (the shadowed manual
--   driving's wheelspin past the own TCS's working slip: fearless_vown
--   powerManual) is the car's shown floor, not its envelope: the force at the
--   ground was the surface's, the engine had more, and the AI's own TCS
--   drives another slip. step(e, dt, u, grade, ok, floor) / addFloor(e, v, a)
--   keep it apart (a span changing between the two drops); floorAt(e, v) ->
--   its bin's value (N_MIN samples, the P-th percentile; only v's own bin) or
--   nil; floors(e) as bins. accel takes the floor where it lies over the
--   value it would plan (the car did that much at v: "never more than the
--   car has shown"), the traction cap over both: a floor never lowers
--   today's value (a spin on gravel is no engine limit on asphalt).
--   (0.4.7 pass-047 6, Codex M5) A floor is its surface class's (cls:
--   "asphalt" / "loose" / nil unknown; step's and addFloor's last argument,
--   floorAt / floors / accel take the plan's current class): a spin on
--   gravel is no floor on asphalt, and where the envelope measured v's bin
--   (at's measured) the measurement wins over any floor (a measured 1.4
--   stayed 4.0 under another surface's spin record).
--   (Codex m1) A span belongs to one measuring stretch: step's span (the
--   caller's run id, "watch") changing, or a frame's speed jump beyond
--   A_MAX (a gap, a respawn), drops the unfinished sample (11 -> 13 m/s
--   across two runs read 6.67 m/s^2); finished bins stay.
--   (L1, docs/learning-plan.md 3) The envelope outlives a vehicle reload in
--   the car's profile (fearless/profile's optional power field):
--   dump(e, budget) -> data | nil  the bins' sample history, nil for an empty e
--     (or when not even one bin fits budget);
--     data = {v = SAVE_V, bins = {{b, n, s}, ...}, ["floor.<cls>"] = ...}
--     (dense lists: JSON-safe), b the bin, n its sample count, s its latest
--     samples oldest first, 2 characters each (CODE: the sample in 0.01
--     m/s^2 steps from A_MIN; a restored sample is the original rounded to
--     0.01). The literal stays under budget bytes (default and at most
--     SAVE_MAX; fearless/profile's encode passes less when the rest of a big
--     profile leaves less of MAX_LITERAL: a smaller envelope, never the
--     defaults because of it): the envelope's bins
--     first, each with its latest N samples, N the largest from KEEP down
--     to N_MIN that fits (all bins up to 80 m/s fit at N = KEEP); the floors
--     take the rest the same way (a bin that does not fit even at N_MIN is
--     left out). A bin stored whole (N >= its samples) keeps its n and its
--     ring order, so the next sample replaces the same one as it would have
--     without the reload; a cut bin restarts with n = N.
--   clean(data) -> data | nil  the valid part (a bad entry dropped alone,
--     unknown keys dropped: only "bins" and the floor keys floorKey makes,
--     SAVE_KEYS), nil without one (fearless/profile's validate). A valid part
--     over SAVE_MAX (a hand-edited or foreign file) is refitted through
--     restore + dump (lossless at the stored precision where it fits).
--   restore(data, cur) -> e  a new envelope from data (clean() first), then
--     cur's samples (the same car's, learned before the profile was known:
--     the watch) added on top in their order; data nil -> cur itself.
local M = {}

local floor, min, max, abs = math.floor, math.min, math.max, math.abs

M.GRAVITY = 9.81
M.FULL = 0.95   -- pedal share that counts as full throttle (the caller's gate)
M.BIN = 5       -- m/s per bin
M.SETTLE = 0.2  -- s of full throttle before a span starts
M.WIN = 0.3     -- s per sample (a strong car crosses a 5 m/s bin in < 1 s)
M.N_MIN = 3     -- samples before a bin counts
M.KEEP = 24     -- samples kept per bin (the latest: the car's state now)
M.P = 0.8       -- the bin's percentile
M.MIN_V = 1     -- m/s: no sample from a creep (the speed's noise)
-- m/s: the constant-power extrapolation's lowest bin centre (0.4.8 fix B, F5): below it a car's full throttle is
-- the traction's or the first gear's, not the engine's power (the 29.11. luxsedan's launch bin, 3.59 m/s^2 at
-- 2.5 m/s, read 0.45 at 20 m/s), so beyond such a highest bin the envelope is unknown (today's value)
M.POWER_V = 10
-- m/s^2: (0.4.8 fix D, M3) such a low bin's value from this on is the launch's traction (the luxsedan's 3.59);
-- below it the engine's power already limits there (Codex's weak car, 1.1 at 7.5 m/s), so constant power holds
M.POWER_TRACTION_A = 2.5
M.A_MIN, M.A_MAX = -2, 15 -- m/s^2: a span outside is a measuring fault (a jump, a respawn)

function M.new() return {bins = {}, floor = {}, w = nil} end

-- The p-th percentile of xs (linear between the order statistics).
local function pct(xs, p)
  local s = {}
  for i = 1, #xs do s[i] = xs[i] end
  table.sort(s)
  local n = #s
  if n == 0 then return nil end
  local x = 1 + p * (n - 1)
  local i = floor(x)
  if i >= n then return s[n] end
  return s[i] + (s[i + 1] - s[i]) * (x - i)
end
M.pct = pct

-- The floor bins' key of surface class cls.
local function floorKey(cls) return type(cls) == "string" and ("floor." .. cls) or "floor" end
M.floorKey = floorKey

local function addTo(e, key, v, a)
  if type(e) ~= "table" or type(v) ~= "number" or type(a) ~= "number" then return end
  if v < M.MIN_V or a < M.A_MIN or a > M.A_MAX then return end
  e[key] = e[key] or {}
  local b = floor(v / M.BIN)
  local bin = e[key][b]
  if not bin then
    bin = {n = 0, xs = {}}
    e[key][b] = bin
  end
  bin.n = bin.n + 1
  bin.xs[(bin.n - 1) % M.KEEP + 1] = a
  bin.val = bin.n >= M.N_MIN and pct(bin.xs, M.P) or nil
  e.ver = (e.ver or 0) + 1
end

function M.add(e, v, a) addTo(e, "bins", v, a) end
function M.addFloor(e, v, a, cls) addTo(e, floorKey(cls), v, a) end

function M.step(e, dt, u, grade, ok, fl, span, cls)
  if type(e) ~= "table" then return nil end
  if not ok or type(u) ~= "number" or type(grade) ~= "number" or type(dt) ~= "number" or dt <= 0 or u < M.MIN_V then
    e.w = nil
    return nil
  end
  local w = e.w
  fl = fl == true
  if w and w.fl ~= fl then w = nil end -- (a span is one kind: envelope or floor)
  if w and (w.span ~= span or (fl and w.cls ~= cls)) then w = nil end -- (one stretch, one surface)
  if w and w.lu and abs(u - w.lu) / dt > M.A_MAX then w = nil end -- (a gap: the speed jumped)
  if not w then
    w = {on = 0, fl = fl, span = span, cls = cls}
    e.w = w
  end
  w.lu = u
  w.on = w.on + dt
  if w.on < M.SETTLE then return nil end
  if not w.t then
    w.t, w.u0, w.gs = 0, u, 0
    return nil
  end
  w.t, w.gs = w.t + dt, w.gs + M.GRAVITY * grade * dt
  if w.t < M.WIN then return nil end
  local a = (u - w.u0) / w.t + w.gs / w.t
  if fl then M.addFloor(e, (u + w.u0) / 2, a, cls) else M.add(e, (u + w.u0) / 2, a) end
  w.t, w.u0, w.gs = 0, u, 0
  return a
end

-- The counted bins in speed order (key: "bins", or "floor").
local function counted(e, key)
  local out = {}
  for b, bin in pairs(type(e) == "table" and e[key or "bins"] or {}) do
    if bin.val then out[#out + 1] = {b = b, v = (b + 0.5) * M.BIN, a = bin.val, n = bin.n} end
  end
  table.sort(out, function(x, y) return x.b < y.b end)
  return out
end

function M.bins(e) return counted(e) end
function M.floors(e, cls) return counted(e, floorKey(cls)) end

function M.floorAt(e, v, cls)
  local fb = type(e) == "table" and e[floorKey(cls)] or nil
  if type(fb) ~= "table" or type(v) ~= "number" then return nil end
  local bin = fb[floor(v / M.BIN)]
  return bin and bin.val or nil
end

function M.at(e, v)
  if type(v) ~= "number" then return nil end
  local c = counted(e)
  if #c == 0 then return nil end
  local hi = c[#c]
  if v >= hi.v then
    local within = v < (hi.b + 1) * M.BIN
    -- (0.4.8 fix B, F5) a highest bin below POWER_V with a launch's traction: flat within it, unknown beyond it;
    -- (0.4.8 fix D, M3) a weaker one is the engine's power (a weak car): constant power as before
    if hi.v < M.POWER_V and hi.a >= M.POWER_TRACTION_A then
      if within then return hi.a, true end
      return nil
    end
    return hi.a * hi.v / max(v, 1e-6), within
  end
  local b = floor(v / M.BIN)
  for i = 1, #c do
    local x = c[i]
    if x.b == b then
      -- the neighbour on v's side, only when it is the adjacent bin
      local y = v > x.v and c[i + 1] or c[i - 1]
      if y and abs(y.b - x.b) == 1 then return x.a + (y.a - x.a) * (v - x.v) / (y.v - x.v), true end
      return x.a, true
    end
  end
  return nil
end

function M.accel(e, v, aToday, traction, cls)
  local a, measured = M.at(e, v)
  local fl = not measured and M.floorAt(e, v, cls) or nil
  if a == nil and fl == nil then return aToday end
  if a == nil then
    a = aToday
  elseif not measured then
    a = min(a, aToday)
  end
  if fl and fl > a then a = fl end
  if type(traction) == "number" then a = min(a, traction) end
  if a == nil or a ~= a then return aToday end
  return max(a, 0)
end

-- Persistence (L1) ---------------------------------------------------------------------

M.SAVE_V = 1      -- the stored form's version (another one is dropped)
M.SAVE_MAX = 1300 -- bytes: the power field's literal at most (fearless/profile's MAX_LITERAL budget)
M.CODE = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_"
M.B_MAX = 200     -- the highest bin index a stored entry may name (1000 m/s)
local CODE, NCODE = M.CODE, #M.CODE
local DIGIT = {}
for i = 1, NCODE do DIGIT[M.CODE:sub(i, i)] = i - 1 end
local C_MAX = floor((M.A_MAX - M.A_MIN) * 100 + 0.5)
-- (Codex L1 review) the stored keys: the envelope's and the floors' floorKey
-- makes (fearless_vown powerSurf: learn's surfaceClass "asphalt" / "loose",
-- nil unknown); any other key in a stored field is dropped
M.SAVE_KEYS = {bins = true, floor = true, ["floor.asphalt"] = true, ["floor.loose"] = true}
local SAVE_KEYS = M.SAVE_KEYS

local function encodeA(a)
  local c = floor(a * 100 + 0.5) - floor(M.A_MIN * 100 + 0.5)
  c = min(max(c, 0), C_MAX)
  local hi, lo = floor(c / NCODE), c % NCODE
  return CODE:sub(hi + 1, hi + 1) .. CODE:sub(lo + 1, lo + 1)
end

-- s's samples, or nil when s is no valid sample string.
local function decodeS(s)
  if type(s) ~= "string" or #s < 2 or #s > 2 * M.KEEP or #s % 2 ~= 0 then return nil end
  local out, base = {}, floor(M.A_MIN * 100 + 0.5)
  for i = 1, #s, 2 do
    local hi, lo = DIGIT[s:sub(i, i)], DIGIT[s:sub(i + 1, i + 1)]
    if not hi or not lo then return nil end
    local c = hi * NCODE + lo
    if c > C_MAX then return nil end
    out[#out + 1] = (c + base) / 100
  end
  return out
end

-- bin's samples oldest first (its ring: the next one replaces slot n % KEEP + 1).
local function history(bin)
  local k, out = min(bin.n, M.KEEP), {}
  for j = 1, k do out[j] = bin.xs[(bin.n - k + j - 1) % M.KEEP + 1] end
  return out
end

-- The entries {b, n, s} of e[key] with the latest nKeep samples each.
local function entries(e, key, nKeep)
  local bs, out = {}, {}
  for b, bin in pairs(type(e[key]) == "table" and e[key] or {}) do
    if type(b) == "number" and type(bin) == "table" and (bin.n or 0) > 0 then bs[#bs + 1] = b end
  end
  table.sort(bs)
  for _, b in ipairs(bs) do
    local bin, h = e[key][b], history(e[key][b])
    local m = min(nKeep, #h)
    local s = {}
    for j = #h - m + 1, #h do s[#s + 1] = encodeA(h[j]) end
    out[#out + 1] = {b, m == #h and bin.n or m, table.concat(s)}
  end
  return out
end

-- An upper bound of the literal's bytes of key = {entries} (fearless/profile's literal).
local function size(key, list)
  local n = #key + 8
  for _, x in ipairs(list) do n = n + #tostring(x[1]) + #tostring(x[2]) + #x[3] + 8 end
  return n
end

-- The largest N (KEEP..N_MIN) whose entries of key fit budget; else N_MIN's
-- entries in speed order while they fit. Returns the list and its size.
local function fit(e, key, budget)
  for n = M.KEEP, M.N_MIN, -1 do
    local list = entries(e, key, n)
    local sz = size(key, list)
    if #list == 0 then return list, 0 end
    if sz <= budget then return list, sz end
  end
  local all, list = entries(e, key, M.N_MIN), {}
  for _, x in ipairs(all) do
    list[#list + 1] = x
    if size(key, list) > budget then list[#list] = nil break end
  end
  return list, #list > 0 and size(key, list) or 0
end

function M.dump(e, budget)
  if type(e) ~= "table" then return nil end
  budget = type(budget) == "number" and min(budget, M.SAVE_MAX) or M.SAVE_MAX
  local out, left, any = {v = M.SAVE_V}, budget - 8, false
  local keys = {}
  for key in pairs(e) do
    if key ~= "bins" and SAVE_KEYS[key] then keys[#keys + 1] = key end
  end
  table.sort(keys)
  table.insert(keys, 1, "bins")
  for _, key in ipairs(keys) do
    local list, sz = fit(e, key, left)
    if #list > 0 then out[key], left, any = list, left - sz, true end
  end
  return any and out or nil
end

-- data's valid part without the size bound (clean's, restore's).
local function cleanParts(data)
  if type(data) ~= "table" or data.v ~= M.SAVE_V then return nil end
  local out = {v = M.SAVE_V}
  for key, list in pairs(data) do
    if SAVE_KEYS[key] and type(list) == "table" then
      local seen, kept = {}, {}
      for i = 1, #list do
        local x = list[i]
        local b, n, s = type(x) == "table" and x[1], type(x) == "table" and x[2], type(x) == "table" and x[3]
        local xs = decodeS(s)
        if xs and type(b) == "number" and b == floor(b) and b >= 0 and b <= M.B_MAX and not seen[b]
          and type(n) == "number" and n == floor(n) and n >= #xs and n < 1e12 then
          seen[b] = true
          kept[#kept + 1] = {b, n, s}
        end
      end
      if #kept > 0 then out[key] = kept end
    end
  end
  return out
end

-- An upper bound of data's literal bytes (dump's own count: a dump always passes clean's bound).
local function dataSize(data)
  local n = 8
  for key, list in pairs(data) do
    if key ~= "v" then n = n + size(key, list) end
  end
  return n
end
M.dataSize = dataSize

function M.clean(data)
  local out = cleanParts(data)
  if out and dataSize(out) > M.SAVE_MAX then
    -- over the bound (not dump's): refit as dump would (nil when nothing fits)
    out = M.dump(M.restore(out))
  end
  return out
end

function M.restore(data, cur)
  data = cleanParts(data)
  if not data then return cur end
  local e = M.new()
  for key, list in pairs(data) do
    if key ~= "v" then
      e[key] = {}
      for _, x in ipairs(list) do
        local b, n, xs = x[1], x[2], decodeS(x[3])
        if #xs < min(n, M.KEEP) then n = #xs end -- a cut history restarts its ring
        local bin = {n = n, xs = {}}
        for j = 1, #xs do bin.xs[(n - #xs + j - 1) % M.KEEP + 1] = xs[j] end
        bin.val = n >= M.N_MIN and pct(bin.xs, M.P) or nil
        e[key][b] = bin
      end
    end
  end
  e.ver = 1
  if type(cur) == "table" then
    -- cur's samples in their order (the speed of a bin's centre: its own bin)
    for key, bins in pairs(cur) do
      if SAVE_KEYS[key] and type(bins) == "table" then
        for b, bin in pairs(bins) do
          if type(b) == "number" and type(bin) == "table" and (bin.n or 0) > 0 then
            for _, a in ipairs(history(bin)) do addTo(e, key, (b + 0.5) * M.BIN, a) end
          end
        end
      end
    end
  end
  return e
end

return M
