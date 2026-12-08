-- fearless/profile: the per-car profile's pure part (docs/v0.3.5-grip-plan.md
-- 3.1, docs/v0.3-plan.md 7.1). Runs in both VMs and in the offline tests: no
-- game API, no I/O (fearless_profiles does the files in GE, fearless_vdrive
-- keeps the run's copy in the car).
--   * key = "model|pcFile|hash": hash = FNV-1a 32 of the sorted parts
--     (slot path -> chosen part, from config.partsTree or the flat
--     config.parts) and config.vars (name -> value, numbers "%.6g"), so any
--     part or tuning change (tyre pressure too) is a new car and the order
--     of the tables never matters;
--   * schema 1: {schema, key, model, config, hash, updated, stats = {runs, km,
--     events = {own, game_ai, profile}}, surfaces = {}, steer = {}, gear = {},
--     profiled = {at, surf, moves, mu}} (a stats.bins of task 3a is dropped on
--     validate: the bins hold the counts; events.profile and profiled are
--     0.3.7's, an older profile without them is valid: docs/v0.3.7-profiling-plan.md
--     3.5; profiled = the last auto-profiling, optional: at = its time, surf =
--     its surface, moves = the moves that gave observations, mu = the
--     friction prior its notice scaled the limit with).
--     surfaces = fearless/grip's bins (task 3: surfaces[material][dir] =
--     5 bins {ok, est, c, own, game_ai, loss}); steer = {g0 = G0 (1/m, one
--     for the car: the wheel angle's geometry does not depend on the
--     surface), k = {[material] = {k = understeer K (s^2/m^2), s = steady
--     learning seconds on it, up to STEER_S_MAX}}} (task 5, plan 3.7: the
--     next run's bounded start values); gear = {launch = {[material] = {g =
--     launch gear 1..fearless/gear's LAUNCH_MAX, n = launches learnt}}}
--     (task 6, plan 3.9; the shadow pedal model of task 5b, fearless/shadow,
--     is the run's alone and not stored until the logs show it holds).
--     lat_v = the lateral bins' learning version (LAT_V): validate() drops
--     every surface's lat bins of a profile with an older one (none: before
--     0.4.2's fix of the line losses, fearless/grip LINE_MIN_K) and sets it,
--     so a car whose lateral est only line errors took down starts again
--     from the default (brake, accel, steer and gear are kept);
--     power = fearless/power's dump (L1, docs/learning-plan.md 3: the car's
--     full-throttle envelope's sample history, optional, at most
--     fearless/power SAVE_MAX bytes as a literal);
--     brake = {noabs = a car without ABS's measured stopping share of the
--     emergency base (q111, fearless/control noAbsStep)}, optional, dropped
--     alone when bad;
--     validate() checks the known fields (grip.validSurfaces for surfaces; a
--     bad steer, gear or power field is dropped alone: power is checked
--     apart from the rest, so even a non-finite number in it never drops the
--     profile) and keeps unknown ones as they are (forward compatible);
--   * literal() / encode(): the profile as a Lua table literal for the
--     start command, under MAX_LITERAL bytes (otherwise the defaults, why
--     "too_big"). (Codex L1 review) The power field never makes it too big:
--     a profile over the limit with power has its envelope refitted into the
--     bytes the rest leaves (fearless/power dump's budget: fewer samples per
--     bin, fewer bins), or dropped when not even that fits; the defaults
--     only when the profile without power is too big (a car that got the
--     defaults would save them over its learned grip, steer and gear).
local GRIP = require("fearless/grip")
local GEAR = require("fearless/gear")
local PW = require("fearless/power")
local CT = require("fearless/control")

local M = {}

M.SCHEMA = 1
M.MAX_LITERAL = 8192
M.SOURCES = {"own", "game_ai", "profile"}
M.STEER_K_MAX = 0.01   -- s^2/m^2, fearless_vown's K_MAX
M.STEER_S_MAX = 3600   -- s: the steady seconds a surface's K counts, at most
M.LAT_V = 1            -- the lateral bins' learning version (0.4.2: the line losses' fix);
                       -- raise it to drop the lateral bins of every older profile once

local floor, huge = math.floor, math.huge
local bit = rawget(_G, "bit") or bit

local function isFinite(n) return type(n) == "number" and n == n and n ~= huge and n ~= -huge end

-- Hashing ------------------------------------------------------------------------

local TWO32, TWO24 = 4294967296, 16777216

-- FNV-1a 32 as 8 lowercase hex digits. The multiply by the prime
-- 16777619 = 2^24 + 403 is split so every step stays exact in a double.
function M.fnv1a32(s)
  s = tostring(s)
  local h = 2166136261
  for i = 1, #s do
    h = bit.bxor(h, s:byte(i)) % TWO32
    h = ((h % 256) * TWO24 + h * 403) % TWO32
  end
  return bit.tohex(h, 8)
end

local function valueText(v)
  if type(v) == "number" then
    if not isFinite(v) then return tostring(v) end
    return string.format("%.6g", v)
  end
  return tostring(v)
end

-- 0.40: config.partsTree = {children = {[slotId] = {path, chosenPartName,
-- children}}} (core/vehicle/partmgmt.lua partsTreeToPartsMap); flattened to
-- path -> chosen part (an empty slot keeps "").
local function flattenTree(node, out, depth)
  if type(node) ~= "table" or depth > 64 then return end
  local children = node.children
  if type(children) ~= "table" then return end
  for slotId, child in pairs(children) do
    if type(child) == "table" then
      local path = child.path or child.partPath or tostring(slotId)
      out[#out + 1] = "p\t" .. tostring(path) .. "=" .. tostring(child.chosenPartName or "")
      flattenTree(child, out, depth + 1)
    end
  end
end

-- The canonical text the hash is taken from (sorted, so order-free).
function M.canonical(config)
  local lines = {}
  if type(config) == "table" then
    if type(config.partsTree) == "table" then
      flattenTree(config.partsTree, lines, 0)
    elseif type(config.parts) == "table" then
      for slot, part in pairs(config.parts) do
        lines[#lines + 1] = "p\t" .. tostring(slot) .. "=" .. tostring(part)
      end
    end
    if type(config.vars) == "table" then
      for name, v in pairs(config.vars) do
        lines[#lines + 1] = "v\t" .. tostring(name) .. "=" .. valueText(v)
      end
    end
  end
  table.sort(lines)
  return table.concat(lines, "\n")
end

function M.configHash(config) return M.fnv1a32(M.canonical(config)) end

function M.key(model, pcFile, hash)
  return tostring(model or "") .. "|" .. tostring(pcFile or "") .. "|" .. tostring(hash or "")
end

-- Profile -------------------------------------------------------------------------

-- meta: {model, config (the .pc file or ""), hash}.
function M.defaults(key, meta)
  meta = meta or {}
  return {schema = M.SCHEMA, key = key, model = meta.model or "", config = meta.config or "",
    hash = meta.hash or "", updated = "", lat_v = M.LAT_V,
    stats = {runs = 0, km = 0, events = {own = 0, game_ai = 0, profile = 0}},
    surfaces = {}, steer = {}, gear = {}}
end

local function deepCopy(v, depth)
  if type(v) ~= "table" then return v end
  if depth > 32 then error("too deep", 0) end
  local out = {}
  for k, x in pairs(v) do out[k] = deepCopy(x, depth + 1) end
  return out
end

M.copy = function(v) return deepCopy(v, 0) end

-- The first non-finite number (or a value no file or literal can hold).
local function badValue(v, depth, path)
  local t = type(v)
  if t == "number" then return not isFinite(v) and path or nil end
  if t == "string" or t == "boolean" then return nil end
  if t ~= "table" then return path end
  if depth > 32 then return path end
  for k, x in pairs(v) do
    local kt = type(k)
    if kt ~= "string" and kt ~= "number" then return path end
    local bad = badValue(x, depth + 1, path .. "." .. tostring(k))
    if bad then return bad end
  end
  return nil
end

local function count(v) return isFinite(v) and v >= 0 end

-- Steering (task 5) ---------------------------------------------------------------

local function validG0(v) return isFinite(v) and v > 0 and v < 1 end
local function validK(v) return isFinite(v) and v >= 0 and v <= M.STEER_K_MAX end

-- steer with its bad known fields dropped (unknown ones kept): a g0 out of
-- (0, 1), a k that is not a table, a surface entry without a valid k, an s
-- under 0 (over STEER_S_MAX is capped). Works on validate's copy.
local function cleanSteer(steer)
  if not validG0(steer.g0) then steer.g0 = nil end
  if not validG0(steer.lock) then steer.lock = nil end
  if steer.k ~= nil and type(steer.k) ~= "table" then steer.k = nil end
  for surf, e in pairs(steer.k or {}) do
    if type(surf) ~= "string" or type(e) ~= "table" or not validK(e.k) then
      steer.k[surf] = nil
    elseif e.s ~= nil and not count(e.s) then
      e.s = nil
    elseif e.s then
      e.s = math.min(e.s, M.STEER_S_MAX)
    end
  end
  return steer
end

-- Gear (task 6) -------------------------------------------------------------------

-- gear with its bad known fields dropped (unknown ones kept): a launch that
-- is not a table, a surface entry without a valid g (an integer
-- 1..GEAR.LAUNCH_MAX), an n under 0 (over GEAR.LAUNCH_N_MAX is capped).
-- Works on validate's copy.
local function cleanGear(gear)
  if gear.launch ~= nil and type(gear.launch) ~= "table" then gear.launch = nil end
  for surf, e in pairs(gear.launch or {}) do
    if type(surf) ~= "string" or type(e) ~= "table" or not GEAR.validLaunch(e.g) then
      gear.launch[surf] = nil
    elseif e.n ~= nil and not count(e.n) then
      e.n = nil
    elseif e.n then
      e.n = math.min(e.n, GEAR.LAUNCH_N_MAX)
    end
  end
  return gear
end

-- The run's start values from profile.steer: K of the surface's entry (or,
-- without one or a surface, of the entry with the most steady seconds), the
-- car's g0, and the surface the K came from. Each nil when the profile has none.
function M.steerStart(profile, surf)
  local steer = type(profile) == "table" and type(profile.steer) == "table" and profile.steer or nil
  if not steer then return nil, nil, nil end
  local g0 = validG0(steer.g0) and steer.g0 or nil
  local ks = type(steer.k) == "table" and steer.k or {}
  local e = surf ~= nil and ks[surf] or nil
  if type(e) == "table" and validK(e.k) then return e.k, g0, surf end
  local best, bestS, bestK = nil, -1, nil
  for name, x in pairs(ks) do
    local s = type(x) == "table" and count(x.s) and x.s or 0
    -- ties by name, so the choice never depends on the table's order
    if type(x) == "table" and validK(x.k) and (s > bestS or s == bestS and tostring(name) < tostring(best)) then
      best, bestS, bestK = name, s, x.k
    end
  end
  return bestK, g0, best
end

-- One steady K learning step of dt seconds on surf: its entry takes the
-- run's K, its seconds grow (up to STEER_S_MAX). No-op without a profile,
-- a surface or a valid K.
function M.steerRecordK(profile, surf, k, dt)
  if type(profile) ~= "table" or type(surf) ~= "string" or not validK(k) or not count(dt) then return end
  if type(profile.steer) ~= "table" then profile.steer = {} end
  local steer = profile.steer
  if type(steer.k) ~= "table" then steer.k = {} end
  local e = type(steer.k[surf]) == "table" and steer.k[surf] or {}
  steer.k[surf] = e
  e.k = k
  e.s = math.min((count(e.s) and e.s or 0) + dt, M.STEER_S_MAX)
end

-- (q107) The full-lock curvature must agree with the car's steering gain.
function M.validSteerLock(lock, g0)
  return validG0(lock) and isFinite(g0) and lock >= 0.9 * g0 and lock <= 1.6 * g0
end

-- The car's G0 into the profile (a valid one only).
function M.steerRecordG0(profile, g0, lock)
  if type(profile) ~= "table" or not validG0(g0) then return end
  if type(profile.steer) ~= "table" then profile.steer = {} end
  profile.steer.g0 = g0
  if M.validSteerLock(lock, g0) then profile.steer.lock = lock end
end

-- Braking without ABS (q111) ------------------------------------------------------

-- The stored share, or nil.
function M.noAbsShare(profile)
  local b = type(profile) == "table" and profile.brake
  local v = type(b) == "table" and b.noabs or nil
  return CT.validNoAbsShare(v) and v or nil
end

-- A valid share into the profile.
function M.noAbsRecord(profile, share)
  if type(profile) ~= "table" or not CT.validNoAbsShare(share) then return end
  if type(profile.brake) ~= "table" then profile.brake = {} end
  profile.brake.noabs = share
end

-- A checked copy of t (missing known fields filled from the defaults,
-- unknown fields kept), or nil and the reason. expectKey: the key the
-- caller looks for (nil = any).
function M.validate(t, expectKey)
  if type(t) ~= "table" then return nil, "not_table" end
  if t.schema ~= M.SCHEMA then return nil, "schema" end
  -- (L1) the power field apart: a broken one is dropped, never the profile
  local power = t.power
  if power ~= nil then
    local rest = {}
    for k, v in pairs(t) do if k ~= "power" then rest[k] = v end end
    t = rest
  end
  if type(t.key) ~= "string" or t.key == "" then return nil, "key_type" end
  if expectKey ~= nil and t.key ~= expectKey then return nil, "key" end
  local bad = badValue(t, 0, "profile")
  if bad then return nil, "value:" .. bad end
  for _, f in ipairs({"model", "config", "hash", "updated"}) do
    if t[f] ~= nil and type(t[f]) ~= "string" then return nil, "type:" .. f end
  end
  for _, f in ipairs({"stats", "surfaces", "steer", "gear"}) do
    if t[f] ~= nil and type(t[f]) ~= "table" then return nil, "type:" .. f end
  end
  local s = t.stats or {}
  if s.runs ~= nil and not count(s.runs) then return nil, "type:stats.runs" end
  if s.km ~= nil and not count(s.km) then return nil, "type:stats.km" end
  if s.events ~= nil and type(s.events) ~= "table" then return nil, "type:stats.events" end
  for _, src in ipairs(M.SOURCES) do
    local n = s.events and s.events[src]
    if n ~= nil and not count(n) then return nil, "type:stats.events." .. src end
  end
  local p = t.profiled
  if p ~= nil then
    if type(p) ~= "table" then return nil, "type:profiled" end
    if p.at ~= nil and not count(p.at) then return nil, "type:profiled.at" end
    if p.surf ~= nil and type(p.surf) ~= "string" then return nil, "type:profiled.surf" end
    if p.moves ~= nil and not count(p.moves) then return nil, "type:profiled.moves" end
    if p.mu ~= nil and not (type(p.mu) == "number" and p.mu > 0 and p.mu < math.huge) then
      return nil, "type:profiled.mu"
    end
  end
  local okS, whyS = GRIP.validSurfaces(t.surfaces)
  if not okS then return nil, "type:" .. whyS end
  local out = deepCopy(t, 0)
  local d = M.defaults(t.key)
  for k, v in pairs(d) do if out[k] == nil then out[k] = v end end
  for k, v in pairs(d.stats) do if out.stats[k] == nil then out.stats[k] = v end end
  for k, v in pairs(d.stats.events) do if out.stats.events[k] == nil then out.stats.events[k] = v end end
  out.stats.bins = nil -- task 3a's copy of the bins' counts (size, 3b)
  if t.lat_v ~= M.LAT_V then -- before the defaults filled it in
    for _, surf in pairs(out.surfaces) do surf.lat = nil end
    out.lat_v = M.LAT_V
  end
  cleanSteer(out.steer)
  cleanGear(out.gear)
  if type(out.brake) ~= "table" then out.brake = nil end
  if out.brake and not CT.validNoAbsShare(out.brake.noabs) then out.brake.noabs = nil end
  out.power = PW.clean(power)
  return out
end

-- Literal -------------------------------------------------------------------------

local IDENT = "^[%a_][%w_]*$"
local RESERVED = {["and"] = true, ["break"] = true, ["do"] = true, ["else"] = true, ["elseif"] = true,
  ["end"] = true, ["false"] = true, ["for"] = true, ["function"] = true, ["goto"] = true, ["if"] = true,
  ["in"] = true, ["local"] = true, ["nil"] = true, ["not"] = true, ["or"] = true, ["repeat"] = true,
  ["return"] = true, ["then"] = true, ["true"] = true, ["until"] = true, ["while"] = true}

local function numText(n)
  if not isFinite(n) then return "0" end
  if n == floor(n) and n > -1e15 and n < 1e15 then return string.format("%d", n) end
  return string.format("%.12g", n)
end

local literalInto

local function keyText(k)
  if type(k) == "string" and k:match(IDENT) and not RESERVED[k] then return k end
  if type(k) == "number" then return "[" .. numText(k) .. "]" end
  return "[" .. string.format("%q", tostring(k)) .. "]"
end

local function tableInto(t, out, depth)
  if depth > 32 then error("profile too deep", 0) end
  out[#out + 1] = "{"
  local n = #t
  for i = 1, n do
    literalInto(t[i], out, depth + 1)
    out[#out + 1] = ","
  end
  local keys = {}
  for k in pairs(t) do
    local kt = type(k)
    local inArray = kt == "number" and k >= 1 and k <= n and k == floor(k)
    if not inArray and (kt == "string" or kt == "number") then keys[#keys + 1] = k end
  end
  table.sort(keys, function(a, b)
    if type(a) == type(b) then return a < b end
    return type(a) == "number"
  end)
  for _, k in ipairs(keys) do
    out[#out + 1] = keyText(k) .. "="
    literalInto(t[k], out, depth + 1)
    out[#out + 1] = ","
  end
  out[#out + 1] = "}"
end

literalInto = function(v, out, depth)
  local t = type(v)
  if t == "number" then out[#out + 1] = numText(v)
  elseif t == "string" then out[#out + 1] = string.format("%q", v)
  elseif t == "boolean" then out[#out + 1] = tostring(v)
  elseif t == "table" then tableInto(v, out, depth)
  else out[#out + 1] = "nil" end
end

-- Plain data -> Lua literal (numbers, strings, booleans, nested tables).
function M.literal(v)
  local out = {}
  literalInto(v, out, 0)
  return table.concat(out)
end

-- bytes kept free of the power field's refit budget: its "power=" and "," and the literal's strict "<"
M.POWER_MARGIN = 16

-- The literal for the car, or the defaults' literal and "too_big". A third
-- value tells a power field cut to fit ("power_cut") or left out ("power_dropped").
function M.encode(profile)
  local ok, lit = pcall(M.literal, profile)
  if ok and #lit < M.MAX_LITERAL then return lit, nil end
  if ok and type(profile) == "table" and profile.power ~= nil then
    local rest = {}
    for k, v in pairs(profile) do if k ~= "power" then rest[k] = v end end
    local ok0, lit0 = pcall(M.literal, rest)
    if ok0 and #lit0 < M.MAX_LITERAL then
      local budget = M.MAX_LITERAL - #lit0 - M.POWER_MARGIN
      local power = budget > 0 and PW.dump(PW.restore(profile.power), budget) or nil
      if power then
        rest.power = power
        local ok1, lit1 = pcall(M.literal, rest)
        if ok1 and #lit1 < M.MAX_LITERAL then return lit1, nil, "power_cut" end
      end
      return lit0, nil, "power_dropped"
    end
  end
  local p = type(profile) == "table" and profile or {}
  local d = M.defaults(p.key, {model = p.model, config = p.config, hash = p.hash})
  return M.literal(d), ok and "too_big" or "literal_failed"
end

-- The number of learned surfaces and the best confidence over their bins
-- (fearless/grip); nil while nothing is learned.
function M.surfaceSummary(profile) return GRIP.summary(profile) end

-- The menu's grip line: per learned surface its confirmed limits (fearless/grip summaryText).
function M.surfaceText(profile) return GRIP.summaryText(profile) end

return M
