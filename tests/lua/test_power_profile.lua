-- (L1, docs/learning-plan.md 3) fearless/power's envelope in the car's
-- profile: dump -> profile literal / JSON -> validate -> restore keeps every
-- bin's value and its ring (the next sample does what it would have done
-- without the reload), a broken power field is dropped alone, and a full
-- profile with a full envelope fits MAX_LITERAL with a kB to spare.
local T = require("testlib")
local E = require("env")
local json = require("json")

local env = E.newEnv()
local PW = env.require("fearless/power")
local PR = env.require("fearless/profile")
local G = env.require("fearless/grip")

-- A sample on the 0.01 grid (the stored form's step): restored exactly.
local function grid(i) return math.floor(((i * 37) % 1100) - 150) / 100 end

-- An envelope with bins 0..nb-1 (n samples per bin varying around N_MIN and KEEP).
local function envelope(nb, floors)
  local e, i = PW.new(), 0
  for b = 0, nb - 1 do
    local n = ({1, 2, 3, 7, 24, 25, 57, 100})[b % 8 + 1]
    for _ = 1, n do
      i = i + 1
      PW.add(e, (b + 0.5) * PW.BIN, grid(i))
    end
  end
  for _, cls in ipairs(floors or {}) do
    for b = 0, 7 do
      for _ = 1, 30 do
        i = i + 1
        PW.addFloor(e, (b + 0.5) * PW.BIN, grid(i), cls)
      end
    end
  end
  return e
end

local function fresh()
  return PR.defaults("pickup|vehicles/pickup/d15_4wd_A.pc|ffffffff", {model = "pickup",
    config = "vehicles/pickup/d15_4wd_A.pc", hash = "ffffffff"})
end

-- profile.power through the start command's literal and validate, restored.
local function roundTrip(e)
  local p = fresh()
  p.power = PW.dump(e)
  local back = assert(PR.validate(assert(loadstring("return " .. PR.literal(p)))(), p.key))
  return PW.restore(back.power), back
end

local function sameBins(a, b, key, msg)
  for bi, bin in pairs(a[key] or {}) do
    local x = b[key] and b[key][bi]
    T.ok(x ~= nil, msg .. ": bin " .. bi .. " restored")
    if x then
      T.eq(x.n, bin.n, msg .. ": bin " .. bi .. " n")
      T.eq(x.val, bin.val, msg .. ": bin " .. bi .. " value")
    end
  end
end

T.test("power profile: an empty envelope stores nothing; absent / empty data restores today's", function()
  T.eq(PW.dump(PW.new()), nil, "empty: no field")
  T.eq(PW.dump(nil), nil, "no envelope")
  local cur = PW.new()
  T.ok(PW.restore(nil, cur) == cur, "no data: the same envelope (bit-for-bit today's)")
  T.eq(PW.restore(nil, nil), nil, "nothing")
  local p = assert(PR.validate(fresh()))
  T.eq(p.power, nil, "an old profile has no power after validate")
end)

T.test("power profile: save -> literal -> validate -> load keeps at(v) for every bin (16 bins, N = KEEP)", function()
  local e = envelope(16)
  local d = PW.dump(e)
  for _, x in ipairs(d.bins) do T.ok(#x[3] == 2 * math.min(x[2], PW.KEEP), "bin " .. x[1] .. " whole") end
  local r = roundTrip(e)
  sameBins(e, r, "bins", "round trip")
  for v = 0, 85, 0.25 do
    local a1, m1 = PW.at(e, v)
    local a2, m2 = PW.at(r, v)
    T.eq(a2, a1, "at(" .. v .. ")")
    T.eq(m2, m1, "measured at " .. v)
  end
  T.deepEq(PW.bins(r), PW.bins(e), "the log's bins")
  -- JSON (the GE's file) the same
  local p = fresh()
  p.power = d
  local j = assert(PR.validate(json.decode(json.encode(p)), p.key))
  sameBins(e, PW.restore(j.power), "bins", "JSON")
end)

T.test("power profile: after a load the next samples change each bin as without the reload", function()
  local e = envelope(16, {"asphalt"})
  local r = roundTrip(e)
  sameBins(e, r, "bins", "loaded")
  sameBins(e, r, PW.floorKey("asphalt"), "floors loaded")
  for i = 1, 60 do
    for b = 0, 15 do
      local v, a = (b + 0.3) * PW.BIN, grid(i * 7 + b)
      PW.add(e, v, a)
      PW.add(r, v, a)
    end
    sameBins(e, r, "bins", "sample " .. i)
  end
  for v = 0, 85, 0.5 do T.eq(PW.at(r, v), PW.at(e, v), "at(" .. v .. ") after 60 more") end
end)

T.test("power profile: a cut history (N < KEEP) continues as without the reload within its N samples", function()
  -- every bin over KEEP samples and 3 floor classes: the budget cuts N
  local e, i = PW.new(), 0
  for b = 0, 15 do
    for _ = 1, 40 do i = i + 1 PW.add(e, (b + 0.5) * PW.BIN, grid(i)) end
  end
  for _, cls in ipairs({"asphalt", "loose", false}) do
    for b = 0, 15 do
      for _ = 1, 40 do i = i + 1 PW.addFloor(e, (b + 0.5) * PW.BIN, grid(i), cls or nil) end
    end
  end
  local d = PW.dump(e)
  local lit = PR.literal(d)
  T.ok(#lit <= PW.SAVE_MAX, "power literal " .. #lit .. " <= " .. PW.SAVE_MAX)
  local nEnv = #d.bins[1][3] / 2
  io.write(string.format("power profile: the extreme envelope (16 bins + 3 x 16 floor bins, 40 samples each): "
    .. "%d bytes, envelope N = %d, floor N = %s\n", #lit, nEnv, d.floor and tostring(#d.floor[1][3] / 2) or "none"))
  T.ok(nEnv >= PW.N_MIN, "envelope N >= N_MIN")
  -- with N samples per bin: a fresh envelope fed the same N, then both continue
  local N = nEnv
  local e2 = PW.new()
  for b = 0, 15 do for k = 1, N do PW.add(e2, (b + 0.5) * PW.BIN, grid(k * 3 + b)) end end
  local r2 = PW.restore(PW.dump(e2))
  for k = 1, N do
    for b = 0, 15 do
      PW.add(e2, (b + 0.5) * PW.BIN, grid(k * 11 + b))
      PW.add(r2, (b + 0.5) * PW.BIN, grid(k * 11 + b))
    end
    sameBins(e2, r2, "bins", "within N, sample " .. k)
  end
end)

T.test("power profile: a broken power field is dropped alone, the profile loads", function()
  local good = PW.dump(envelope(4))
  local cases = {
    {"a string", "x"},
    {"another version", {v = 2, bins = good.bins}},
    {"a NaN", {v = 1, bins = {{1, 0 / 0, "AA"}}}},
    {"an infinity", {v = 1, bins = {{math.huge, 3, "AAAAAA"}}}},
    {"a bad character", {v = 1, bins = {{1, 3, "!!AAAA"}}}},
    {"an odd string", {v = 1, bins = {{1, 3, "AAA"}}}},
    {"too long", {v = 1, bins = {{1, 99, string.rep("A", 2 * PW.KEEP + 2)}}}},
    {"a code out of range", {v = 1, bins = {{1, 1, "__"}}}},
    {"n under its samples", {v = 1, bins = {{1, 1, "AAAA"}}}},
    {"a non-integer bin", {v = 1, bins = {{1.5, 1, "AA"}}}},
    {"a table key", {v = 1, [{}] = 1}},
  }
  for _, c in ipairs(cases) do
    local p = fresh()
    p.stats.runs = 7
    p.power = c[2]
    local v, why = PR.validate(p, p.key)
    T.ok(v ~= nil, c[1] .. ": the profile loads (" .. tostring(why) .. ")")
    if v then
      T.eq(v.stats.runs, 7, c[1] .. ": the rest kept")
      local b = v.power and v.power.bins
      T.eq(b == nil or #b == 0, true, c[1] .. ": no envelope from it")
      local e = PW.restore(v.power, nil)
      T.eq(e and #PW.bins(e) or 0, 0, c[1] .. ": restores empty")
    end
  end
  -- one bad entry beside good ones: the good stay
  local p = fresh()
  p.power = {v = 1, bins = {good.bins[1], {2, 1, "!!"}, good.bins[3]}, junk = 5}
  local v = assert(PR.validate(p, p.key))
  T.eq(#v.power.bins, 2, "the good entries kept")
  T.eq(v.power.junk, nil, "unknown keys dropped")
end)

-- The size: grip's full profile (8 surfaces x 3 dirs x 5 bins, test_grip), a full steer, the gear reserve,
-- and the fullest envelope the budget lets in.
local SURFS = {"ASPHALT", "ASPHALT_WET", "COBBLESTONE", "DIRT_DUSTY", "SANDY_ROAD", "GRAVEL", "FOLIAGE_THIN", "SNOW"}
local function fullProfile()
  local p = fresh()
  p.updated = "2026-11-23T12:00:00"
  p.profiled = {at = 1764000000, surf = "ASPHALT", moves = 9999}
  p.stats.runs, p.stats.km, p.stats.events = 999, 12345.678901, {own = 99999, game_ai = 99999, profile = 99999}
  for _, s in ipairs(SURFS) do
    p.surfaces[s] = {}
    for _, dir in ipairs(G.DIRS) do
      local bins = {}
      for i = 1, G.NBINS do
        bins[i] = {0.123 + i / 1000, 1.234 - i / 1000, 0.567, G.COUNT_MAX, G.COUNT_MAX, G.COUNT_MAX}
      end
      p.surfaces[s][dir] = bins
    end
  end
  p.steer = {g0 = 0.123456789012, k = {}}
  for i = 1, 6 do p.steer.k[SURFS[i]] = {k = 0.00123456789012 + i * 1e-9, s = 3599.12345678901} end
  local reserve = {}
  for i = 1, 9 do reserve[i] = {r = {12.345, 23.456, 34.567, 45.678, 56.789, 67.891}, n = 9999} end
  p.gear = {launch = {ASPHALT = {g = 2, n = 99}, GRAVEL = {g = 2, n = 99}, DIRT = {g = 1, n = 99}}, shift = reserve}
  return p
end

T.test("power profile: a full profile with a full envelope fits MAX_LITERAL with 1 kB to spare", function()
  local base = fullProfile()
  local baseLit = #PR.encode(base)
  local function check(name, e)
    local p = fullProfile()
    p.power = PW.dump(e)
    local powerLit = #PR.literal(p.power)
    local enc, why = PR.encode(p)
    T.eq(why, nil, name .. ": fits")
    T.ok(powerLit <= PW.SAVE_MAX, name .. ": power " .. powerLit .. " <= " .. PW.SAVE_MAX)
    T.ok(#enc <= PR.MAX_LITERAL - 1024, name .. ": " .. #enc .. " <= " .. (PR.MAX_LITERAL - 1024))
    local fl = p.power.floor or p.power["floor.asphalt"]
    io.write(string.format("power profile: %s: base %d + power %d = %d bytes (limit %d), envelope N = %d, "
      .. "floor N = %s\n", name, baseLit, powerLit, #enc, PR.MAX_LITERAL, #p.power.bins[1][3] / 2,
      fl and tostring(#fl[1][3] / 2) or "-"))
    local back = assert(PR.validate(assert(loadstring("return " .. enc))(), p.key))
    T.ok(back.power ~= nil, name .. ": the power field survives")
  end
  -- 16 bins (to 80 m/s), every one past KEEP with 4-digit counts and the widest codes
  local e = PW.new()
  for b = 0, 15 do for k = 1, 9999 do PW.add(e, (b + 0.5) * PW.BIN, (k % 2 == 0) and 14.99 or -1.99) end end
  check("16 envelope bins", e)
  for _, cls in ipairs({"asphalt", "loose"}) do
    for b = 0, 7 do for k = 1, 9999 do PW.addFloor(e, (b + 0.5) * PW.BIN, 10 + k % 5, cls) end end
  end
  check("16 envelope bins + 2 x 8 floor bins", e)
  for b = 0, 15 do for k = 1, 9999 do PW.addFloor(e, (b + 0.5) * PW.BIN, 10 + k % 5, nil) end end
  check("16 envelope bins + 40 floor bins", e)
end)

-- (Codex L1 review, critical) the power field never drops the profile: a profile near the limit (the
-- review's 13 surfaces, 7627 bytes: here the full 8-surface one padded to that size by an unknown field,
-- which validate keeps) plus a full envelope keeps its grip, steer and gear and gets a smaller envelope;
-- with no room left the envelope is left out; only a profile too big without power falls back to the
-- defaults.
local function bigProfile(target)
  local p = fullProfile()
  p.note = ""
  local pad = target - #PR.literal(p)
  assert(pad >= 0, "base over target")
  p.note = string.rep("x", pad)
  return p
end

local function fullEnvelope()
  local e = PW.new()
  for b = 0, 15 do for k = 1, 99 do PW.add(e, (b + 0.5) * PW.BIN, (k % 2 == 0) and 14.99 or -1.99) end end
  for b = 0, 7 do for k = 1, 99 do PW.addFloor(e, (b + 0.5) * PW.BIN, 10 + k % 5, "asphalt") end end
  return e
end

T.test("power profile: a big profile's power is refitted, never the defaults (Codex L1 A)", function()
  local p = bigProfile(7627)
  p.power = PW.dump(fullEnvelope())
  local full = #PR.literal(p)
  T.ok(full >= PR.MAX_LITERAL, "the case is over the limit: " .. full)
  local enc, why, how = PR.encode(p)
  T.eq(why, nil, "no fallback")
  T.eq(how, "power_cut", "the envelope cut to fit")
  T.ok(#enc < PR.MAX_LITERAL, "fits: " .. #enc)
  local back = assert(PR.validate(assert(loadstring("return " .. enc))(), p.key))
  local n = 0
  for _ in pairs(back.surfaces) do n = n + 1 end
  T.eq(n, #SURFS, "the surfaces kept")
  T.eq(back.steer.g0, p.steer.g0, "steer kept")
  T.eq(back.gear.launch.ASPHALT.g, 2, "gear kept")
  T.ok(back.power ~= nil and back.power.bins ~= nil, "a power field survives")
  T.ok(#PR.literal(back.power) < #PR.literal(p.power), "a smaller one")
  -- the refit keeps the stored samples it keeps: each kept bin's value from its latest N
  local e = PW.restore(back.power)
  T.ok(#PW.bins(e) > 0, "the cut envelope still counts bins")
  T.eq(p.power.bins ~= back.power.bins, true, "the caller's profile untouched")
  -- no room for even one bin: left out, the rest kept
  local q = bigProfile(PR.MAX_LITERAL - 20)
  q.power = PW.dump(fullEnvelope())
  local enc2, why2, how2 = PR.encode(q)
  T.eq(why2, nil, "no fallback without room")
  T.eq(how2, "power_dropped", "the envelope left out")
  local back2 = assert(PR.validate(assert(loadstring("return " .. enc2))(), q.key))
  T.eq(back2.power, nil, "no power field")
  T.eq(back2.steer.g0, q.steer.g0, "steer kept")
  -- too big without power: the defaults as before
  local r = bigProfile(PR.MAX_LITERAL + 10)
  r.power = PW.dump(fullEnvelope())
  local enc3, why3 = PR.encode(r)
  T.eq(why3, "too_big", "too big on its own")
  T.ok(#enc3 < 1000, "the defaults")
  -- a broken power field over the limit: dropped, never the defaults
  local s = bigProfile(8100)
  s.power = {v = 1, bins = {{1, 3, string.rep("!", 200)}}}
  local _, why4, how4 = PR.encode(s)
  T.eq(why4, nil, "a broken power: no fallback")
  T.eq(how4, "power_dropped", "a broken power: left out")
end)

T.test("power profile: clean keeps only the stored keys and bounds the field to SAVE_MAX (Codex L1 A)", function()
  local good = PW.dump(envelope(4))
  local d = {v = 1, bins = good.bins, floor = good.bins, ["floor.loose"] = good.bins, ["floor.asphalt"] = good.bins,
    ["floor.xyz"] = good.bins, floorX = good.bins, ["floor.loose.x"] = good.bins, [string.rep("floor.", 50)] = good.bins}
  local c = PW.clean(d)
  for _, k in ipairs({"bins", "floor", "floor.loose", "floor.asphalt"}) do T.ok(c[k] ~= nil, k .. " kept") end
  for _, k in ipairs({"floor.xyz", "floorX", "floor.loose.x", string.rep("floor.", 50)}) do
    T.eq(c[k], nil, k:sub(1, 20) .. " dropped")
  end
  -- an oversized field (40 bins x KEEP samples in every key, valid entry by entry): refitted
  local big = {v = 1}
  for k in pairs(PW.SAVE_KEYS) do
    big[k] = {}
    for b = 0, 39 do big[k][#big[k] + 1] = {b, 9999, string.rep("Az", PW.KEEP)} end
  end
  T.ok(#PR.literal(big) > PW.SAVE_MAX, "the case is over SAVE_MAX")
  local cb = PW.clean(big)
  T.ok(cb ~= nil and cb.bins ~= nil, "the envelope kept")
  T.ok(#PR.literal(cb) <= PW.SAVE_MAX, "bounded: " .. #PR.literal(cb))
  local p = fresh()
  p.power = big
  local v = assert(PR.validate(p, p.key))
  T.ok(#PR.literal(v.power) <= PW.SAVE_MAX, "validate bounds it too")
  -- a dump with a budget stays within it
  local e = fullEnvelope()
  for _, budget in ipairs({200, 400, 700}) do
    local x = PW.dump(e, budget)
    T.ok(x == nil or #PR.literal(x) <= budget, "dump within " .. budget)
  end
  T.eq(PW.dump(e, 10), nil, "no bin fits 10 bytes")
end)
