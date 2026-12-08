-- The per-car profile (docs/v0.3.5-grip-plan.md 3.1, 5; task 1): the key
-- (fearless/profile), the files (fearless_profiles), the run's copy in the
-- car (fearless_vdrive: runs, km, a profile message every 30 s and at the
-- end, frozen by damage), GE saving the car's messages (fearless_main) and
-- the menu's status and "Forget this car's learning".
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local H = require("ge_drive")
local json = require("json")

local function profileModule()
  return E.newEnv().require("fearless/profile")
end

local PR = profileModule()

-- A 0.40-style partsTree (children keyed by slot id) in a chosen order.
local function tree(order)
  local slots = {
    engine = {id = "etk800_engine", path = "/etk800_body/etk800_engine/", chosenPartName = "etk800_engine_i4"},
    tire_F = {id = "tire_F", path = "/etk800_body/tire_F/", chosenPartName = "tire_F_225_45_17_sport"},
    exhaust = {id = "etk800_exhaust", path = "/etk800_body/etk800_engine/etk800_exhaust/",
      chosenPartName = ""},
  }
  local root = {path = "/", chosenPartName = "etk800_body", children = {}}
  local engine = nil
  for _, name in ipairs(order) do
    local s = slots[name]
    local node = {id = s.id, path = s.path, chosenPartName = s.chosenPartName, children = {}}
    if name == "exhaust" then
      engine = engine or {id = slots.engine.id, path = slots.engine.path, chosenPartName = slots.engine.chosenPartName,
        children = {}}
      engine.children[s.id] = node
    elseif name == "engine" then
      local kids = engine and engine.children or {}
      engine = node
      engine.children = kids
    else
      root.children[s.id] = node
    end
  end
  root.children.etk800_engine = engine
  return root
end

-- Pure module ---------------------------------------------------------------------

T.test("profile: FNV-1a 32 test vectors", function()
  T.eq(PR.fnv1a32(""), "811c9dc5", "empty")
  T.eq(PR.fnv1a32("a"), "e40c292c", "a")
  T.eq(PR.fnv1a32("foobar"), "bf9cf968", "foobar")
end)

T.test("profile: the hash ignores the order of parts, vars and the partsTree", function()
  local a = {parts = {}, vars = {}}
  local b = {parts = {}, vars = {}}
  local partList = {{"tire_F", "tire_F_225"}, {"engine", "i4"}, {"exhaust", "sport"}, {"paint", ""}}
  for i = 1, #partList do a.parts[partList[i][1]] = partList[i][2] end
  for i = #partList, 1, -1 do b.parts[partList[i][1]] = partList[i][2] end
  a.vars.tirepressure_F, a.vars.spring_F = 32, 80000.5
  b.vars.spring_F, b.vars.tirepressure_F = 80000.5, 32
  T.eq(PR.configHash(a), PR.configHash(b), "flat parts + vars")
  local t1 = {partsTree = tree({"engine", "exhaust", "tire_F"}), vars = {tirepressure_F = 32}}
  local t2 = {partsTree = tree({"tire_F", "exhaust", "engine"}), vars = {tirepressure_F = 32}}
  T.eq(PR.configHash(t1), PR.configHash(t2), "partsTree in another order")
  T.ok(PR.canonical(t1):find("/etk800_body/etk800_engine/etk800_exhaust/=", 1, true), "nested slot flattened")
  T.ok(PR.configHash(t1) ~= PR.configHash({partsTree = tree({"engine", "tire_F"}), vars = {tirepressure_F = 32}}),
    "a missing slot is another car")
end)

T.test("profile: another config, even one var (tyre pressure), is another key", function()
  local base = {parts = {engine = "i4"}, vars = {tirepressure_F = 32}}
  local pressure = {parts = {engine = "i4"}, vars = {tirepressure_F = 30}}
  local part = {parts = {engine = "v6"}, vars = {tirepressure_F = 32}}
  local h0, h1, h2 = PR.configHash(base), PR.configHash(pressure), PR.configHash(part)
  T.ok(h0 ~= h1 and h0 ~= h2 and h1 ~= h2, "three hashes: " .. h0 .. " " .. h1 .. " " .. h2)
  T.ok(#h0 == 8 and h0:match("^%x+$"), "8 hex digits")
  T.eq(PR.key("etk800", "vehicles/etk800/854t_A.pc", h0), "etk800|vehicles/etk800/854t_A.pc|" .. h0, "key")
  T.eq(PR.key("etk800", "", h0), "etk800||" .. h0, "no .pc file")
end)

T.test("profile: validate keeps unknown fields, fills missing ones, rejects bad ones", function()
  local d = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  T.deepEq(PR.validate(d, "m|p|h"), d, "the defaults are valid")
  local t = PR.copy(d)
  t.future = {a = 1}
  t.stats.events = nil
  t.surfaces = {ASPHALT = {conf = {0.2, 0.5}}}
  local v = assert(PR.validate(t))
  T.deepEq(v.future, {a = 1}, "unknown field kept")
  T.deepEq(v.stats.events, {own = 0, game_ai = 0, profile = 0}, "missing events filled")
  T.eq(v.surfaces.ASPHALT.conf[2], 0.5, "surfaces kept")
  local function why(mut, key)
    local x = PR.copy(d)
    mut(x)
    local p, reason = PR.validate(x, key)
    T.eq(p, nil, "rejected: " .. tostring(reason))
    return reason
  end
  T.eq(why(function(x) x.schema = 2 end), "schema", "foreign schema")
  T.eq(why(function() end, "other|p|h"), "key", "wrong key")
  T.eq(why(function(x) x.key = 5 end), "key_type", "key type")
  T.eq(why(function(x) x.stats = "x" end), "type:stats", "stats type")
  T.eq(why(function(x) x.stats.runs = -1 end), "type:stats.runs", "negative runs")
  T.eq(why(function(x) x.stats.km = "1" end), "type:stats.km", "km type")
  T.eq(why(function(x) x.stats.events.own = 0 / 0 end), "value:profile.stats.events.own", "NaN")
  T.eq(why(function(x) x.surfaces = {A = {lat = {1 / 0}}} end), "value:profile.surfaces.A.lat.1", "inf deep")
  T.eq(select(2, PR.validate("x")), "not_table", "not a table")
end)

T.test("profile: 0.3.7's events.profile and profiled; an older profile without them is valid", function()
  local d = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  T.eq(d.stats.events.profile, 0, "the defaults count profile events")
  T.eq(d.profiled, nil, "never profiled: no profiled")
  local old = PR.copy(d)
  old.stats.events = {own = 3, game_ai = 2}
  local v = assert(PR.validate(old, "m|p|h"))
  T.deepEq(v.stats.events, {own = 3, game_ai = 2, profile = 0}, "events.profile filled with 0")
  T.eq(v.profiled, nil, "profiled stays absent")
  local t = PR.copy(d)
  t.stats.events.profile = 7
  t.profiled = {at = 1764000000, surf = "ASPHALT", moves = 3}
  v = assert(PR.validate(t, "m|p|h"))
  T.deepEq(v.profiled, t.profiled, "profiled kept")
  T.eq(v.stats.events.profile, 7)
  T.deepEq(assert(PR.validate(assert(loadstring("return " .. PR.literal(t)))(), "m|p|h")).profiled, t.profiled,
    "profiled survives the literal")
  local function why(mut)
    local x = PR.copy(t)
    mut(x)
    local p, reason = PR.validate(x)
    T.eq(p, nil, "rejected: " .. tostring(reason))
    return reason
  end
  T.eq(why(function(x) x.profiled = "yes" end), "type:profiled", "profiled type")
  T.eq(why(function(x) x.profiled.at = "now" end), "type:profiled.at", "at type")
  T.eq(why(function(x) x.profiled.surf = 4 end), "type:profiled.surf", "surf type")
  T.eq(why(function(x) x.profiled.moves = -1 end), "type:profiled.moves", "negative moves")
  T.eq(why(function(x) x.stats.events.profile = -1 end), "type:stats.events.profile", "negative profile events")
end)

-- Game test 25.11.: "nine"'s ASPHALT lat bins after 60 km of line losses
-- (0.365 / 0.365 / 0.228 / 0.178, no steady at all), brake learned.
T.test("profile: an older lat_v drops the lateral bins once (brake, accel, steer kept)", function()
  local d = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  T.eq(d.lat_v, PR.LAT_V, "the defaults carry the current lateral version")
  local function bins(...)
    local out = {}
    for i, e in ipairs({...}) do out[i] = {0, e, 0, 0, 0, e > 0 and 6 or 0} end
    return out
  end
  local old = PR.copy(d)
  old.lat_v = nil
  old.surfaces = {
    ASPHALT = {lat = bins(0.365, 0.365, 0.228, 0.178, 0), brake = {{0.725, 0.725, 0, 4, 0, 0},
      {0.51, 0.51, 0, 35, 0, 2}, {0.496, 0.496, 0.7, 51, 0, 1}, {0.507, 0.62, 1, 17, 0, 0}, {0, 0, 0, 0, 0, 0}}},
    GRASS = {lat = bins(0, 0, 0.456, 0, 0)}}
  old.steer = {g0 = 0.2056, k = {ASPHALT = {k = 0.00064, s = 1098}}}
  local v = assert(PR.validate(old, "m|p|h"))
  T.eq(v.lat_v, PR.LAT_V, "the version set")
  T.eq(v.surfaces.ASPHALT.lat, nil, "ASPHALT lat dropped")
  T.eq(v.surfaces.GRASS.lat, nil, "GRASS lat dropped")
  T.deepEq(v.surfaces.ASPHALT.brake, old.surfaces.ASPHALT.brake, "brake kept")
  T.deepEq(v.steer, old.steer, "steer kept")
  T.eq(old.surfaces.ASPHALT.lat[4][2], 0.178, "the input untouched")
  -- the reset profile limits as a fresh one, the brake still as learned
  local GRIP = E.newEnv().require("fearless/grip")
  T.eq(GRIP.limit(v, "ASPHALT", "lat", 65, 1).k, GRIP.K0, "lateral back to the default")
  T.eq(GRIP.limit(v, "ASPHALT", "brake", 65, 1).k, GRIP.limit(old, "ASPHALT", "brake", 65, 1).k, "brake as learned")
  -- once: a profile with the current version keeps what it learns after the reset
  v.surfaces.ASPHALT.lat = bins(0.6, 0.6, 0.6, 0.6, 0)
  local again = assert(PR.validate(v, "m|p|h"))
  T.deepEq(again.surfaces.ASPHALT.lat, v.surfaces.ASPHALT.lat, "the current version keeps its lat bins")
  local lit = assert(PR.validate(assert(loadstring("return " .. PR.literal(v)))(), "m|p|h"))
  T.deepEq(lit.surfaces.ASPHALT.lat, v.surfaces.ASPHALT.lat, "and through the literal (the car's round trip)")
  local foreign = PR.copy(v)
  foreign.lat_v = "x"
  T.eq(assert(PR.validate(foreign)).surfaces.ASPHALT.lat, nil, "a version not the current one drops them too")
end)

T.test("profile: literal round trip and the 8 kB limit", function()
  local d = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  d.stats.runs, d.stats.km = 3, 12.345678
  d.surfaces = {["ASPHALT"] = {v = {5, 10}, conf = {0.25, 1}}, ["end"] = {}}
  local lit, why = PR.encode(d)
  T.eq(why, nil, "fits")
  local back = assert(loadstring("return " .. lit))()
  T.deepEq(back, d, "round trip")
  local big = PR.copy(d)
  big.surfaces.BIG = {lat = {}}
  for i = 1, 2000 do big.surfaces.BIG.lat[i] = i + 0.123456 end
  local lit2, why2 = PR.encode(big)
  T.eq(why2, "too_big", "too big")
  T.ok(#lit2 < PR.MAX_LITERAL, "the defaults instead")
  local back2 = assert(loadstring("return " .. lit2))()
  T.eq(back2.key, "m|p|h", "same key")
  T.eq(back2.stats.runs, 0, "default stats")
  T.deepEq(back2.surfaces, {}, "no surfaces")
end)

-- Files (fearless_profiles) ----------------------------------------------------------

local CONFIG = {partsTree = tree({"engine", "exhaust", "tire_F"}), vars = {tirepressure_F = 32}}

local function vehicleManager(game)
  game.vehConfig = game.vehConfig or PR.copy(CONFIG)
  rawset(game.genv, "core_vehicle_manager", {getVehicleData = function(id)
    if id == W.VEH_ID then return {config = game.vehConfig} end
    return nil
  end})
end

local function geGame()
  local game = W.gameLikeGE()
  vehicleManager(game)
  E.loadExtension(game.genv, E.GE_DIR, "fearless_profiles")
  return game, rawget(game.genv, "fearless_profiles")
end

local function profileFiles(game)
  local out = {}
  for path in pairs(game.files) do
    if path:find("^/fearless/profiles/") then out[#out + 1] = path end
  end
  table.sort(out)
  return out
end

T.test("profiles: created, saved and loaded again (round trip)", function()
  local game, P = geGame()
  local p, info = P.forVehicle(game.gveh)
  T.eq(info.what, "created", "no file yet")
  local hash = PR.configHash(CONFIG)
  T.eq(info.key, "etk800|vehicles/etk800/854t_A.pc|" .. hash, "key")
  T.eq(info.path, "/fearless/profiles/etk800/" .. hash .. ".json", "path")
  T.eq(p.model, "etk800", "model")
  T.eq(#profileFiles(game), 0, "reading writes nothing")
  p.stats.runs, p.stats.km, p.stats.events.own = 2, 7.25, 4
  local bins = {}
  for i = 1, 5 do bins[i] = {0, 0, 0, 0, 0, 0} end
  bins[2] = {0.61, 0.63, 0.5, 5, 1, 0}
  p.surfaces.ASPHALT = {lat = bins}
  local tampered = PR.copy(p)
  tampered.hash = "00000000"
  T.eq(select(2, P.save(tampered)), "key_mismatch", "model and hash must match the key")
  T.ok(P.save(p), "saved")
  local onDisk = json.decode(game.files[info.path])
  T.eq(onDisk.stats.km, 7.25, "km on disk")
  T.ok(type(onDisk.updated) == "string" and onDisk.updated ~= "", "updated stamped")
  local again, info2 = P.forVehicle(game.gveh)
  T.eq(info2.what, "loaded", "loaded")
  T.eq(again.stats.runs, 2, "runs back")
  T.eq(again.stats.events.own, 4, "events back")
  T.deepEq(again.surfaces.ASPHALT.lat[2], {0.61, 0.63, 0.5, 5, 1, 0}, "surfaces back")
  T.eq(#again.surfaces.ASPHALT.lat, 5, "all five bins back")
  local st = P.status(game.gveh)
  T.eq(st.runs, 2, "status runs")
  T.eq(st.surfaces, 1, "status surfaces")
  T.eq(st.bestConf, 0.5, "status best confidence")
  -- 0.4.7: an old bin (6 fields) reads its confirmations from c (0.5 -> 5)
  T.eq(st.gripText, "1 surface learned: ASPHALT 5 confirmed limits (best confidence 50%)", "status grip line")
end)

T.test("profiles: another config (var or part order) -> same or other file", function()
  local game, P = geGame()
  local _, i1 = P.forVehicle(game.gveh)
  game.vehConfig = {partsTree = tree({"tire_F", "exhaust", "engine"}), vars = {tirepressure_F = 32}}
  local _, i2 = P.forVehicle(game.gveh)
  T.eq(i2.path, i1.path, "part order does not matter")
  game.vehConfig = {partsTree = tree({"tire_F", "exhaust", "engine"}), vars = {tirepressure_F = 29}}
  local _, i3 = P.forVehicle(game.gveh)
  T.ok(i3.path ~= i1.path, "tyre pressure: another file")
  game.gveh.partConfig = "{parts = {}}" -- an unsaved config: no .pc file in the key
  local _, i4 = P.forVehicle(game.gveh)
  T.eq(i4.key, "etk800||" .. PR.configHash(game.vehConfig), "unsaved config")
end)

T.test("profiles: broken JSON, a foreign schema and a wrong key -> defaults, invalid; kept until a save", function()
  local game, P = geGame()
  local _, info = P.forVehicle(game.gveh)
  local path = info.path
  game.files[path] = "{not json"
  local p, i = P.forVehicle(game.gveh)
  T.eq(i.what, "invalid", "broken")
  T.eq(i.why, "parse", "why parse")
  T.eq(p.stats.runs, 0, "defaults")
  T.eq(game.files[path], "{not json", "the broken file is not overwritten by reading")
  p.stats.runs = 1
  T.ok(P.save(p), "save")
  T.eq(game.files[path:gsub("%.json$", ".bad.json")], "{not json", "the broken file kept aside")
  T.eq(json.decode(game.files[path]).stats.runs, 1, "the new profile written")

  local d = PR.defaults(info.key, info.meta)
  d.schema = 2
  game.files[path] = json.encode(d)
  local _, i2 = P.forVehicle(game.gveh)
  T.eq(i2.what, "invalid", "foreign schema")
  T.eq(i2.why, "schema", "why schema")
  d.schema, d.key = 1, "pickup||00000000"
  game.files[path] = json.encode(d)
  local p3, i3 = P.forVehicle(game.gveh)
  T.eq(i3.why, "key", "wrong key")
  T.eq(p3.key, info.key, "defaults carry the right key")
end)

T.test("profiles: forget writes the defaults and logs reset", function()
  local game, P = geGame()
  local p, info = P.forVehicle(game.gveh)
  p.stats.runs, p.stats.km = 5, 40
  P.save(p)
  local logged = {}
  rawset(game.genv, "fearless_log", {event = function(name, rec) logged[#logged + 1] = {name = name, rec = rec} end})
  T.ok(P.forget(game.gveh), "forgotten")
  local back, i2 = P.forVehicle(game.gveh)
  T.eq(i2.what, "loaded", "the defaults are a valid file")
  T.eq(back.stats.runs, 0, "runs reset")
  T.eq(back.stats.km, 0, "km reset")
  T.eq(back.key, info.key, "same key")
  T.ok(logged[1] and logged[1].name == "profile" and logged[1].rec.what == "reset", "reset logged")
end)

-- Runs (GE + car) -----------------------------------------------------------------------

local SIM_DT = W.FRAME_DT

local function runGame(opts)
  opts = opts or {}
  return H.newGame({car = opts.car or {}, segments = opts.segments or {{len = 3000}}, setup = function(game)
    vehicleManager(game)
    if opts.setup then opts.setup(game) end
  end})
end

local function profileEvents(game, what, from)
  local out = {}
  for _, e in ipairs(H.events(game, "profile", from)) do
    if what == nil or e.rec.what == what then out[#out + 1] = e end
  end
  return out
end

local function carMsgs(game, kind, from)
  local out = {}
  for i = from or 1, #game.msgs do
    if game.msgs[i].kind == kind then out[#out + 1] = game.msgs[i] end
  end
  return out
end

local function profileOnDisk(game)
  local files = profileFiles(game)
  T.eq(#files, 1, "one profile file: " .. table.concat(files, ", "))
  return json.decode(game.files[files[1]])
end

local function steps(game, n) for _ = 1, n do H.step(game) end end

T.test("profile run: start carries the profile, 30 s saves, the end saves; runs and km grow", function()
  local game = runGame()
  local M = H.main(game)
  M.toggle()
  local start = H.sentCmds(game, "start")[1]
  T.ok(start and start.code:find("profile = {", 1, true), "start carries the profile")
  T.ok(profileEvents(game, "created")[1], "created logged")
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving; " .. H.trail(game))
  local runId = M.getState().run_id
  T.eq(#carMsgs(game, "profile"), 0, "nothing sent at once")
  local n = H.stepUntil(game, function(g) return #carMsgs(g, "profile") > 0 end, math.floor(32 / SIM_DT))
  T.ok(n and n * SIM_DT >= 29.9 and n * SIM_DT <= 30.2, "the first message at 30 s: " .. tostring(n and n * SIM_DT))
  local x, y = game.veh.pos[1], game.veh.pos[2]
  local sent = carMsgs(game, "profile")
  T.eq(#sent, 1, "one message at 30 s")
  T.eq(sent[1].run_id, runId, "of this run")
  local saved = profileEvents(game, "saved")
  T.eq(#saved, 1, "saved once")
  local disk = profileOnDisk(game)
  T.eq(disk.stats.runs, 1, "one run")
  T.ok(disk.stats.km > 0.05, "km counted: " .. tostring(disk.stats.km))
  local driven = math.sqrt(x * x + y * y) / 1000
  T.near(disk.stats.km, driven, 0.005, "km = the distance driven")
  -- GE ends the run (button): the car's final profile still arrives and is saved.
  M.toggle()
  steps(game, 5)
  local final = carMsgs(game, "profile")
  T.eq(#final, 2, "the final message")
  T.eq(final[2].final, true, "marked final")
  local releasedAt
  for i, m in ipairs(game.msgs) do if m.kind == "released" then releasedAt = i end end
  local finalAt
  for i, m in ipairs(game.msgs) do if m.kind == "profile" then finalAt = i end end
  T.ok(releasedAt and finalAt < releasedAt, "before the end message")
  T.eq(#profileEvents(game, "saved"), 2, "saved at the end")
  local disk2 = profileOnDisk(game)
  T.ok(disk2.stats.km >= disk.stats.km, "km kept growing")
  -- A second run reads the saved profile.
  steps(game, 30)
  M.toggle()
  T.ok(profileEvents(game, "loaded")[1], "loaded at the second start")
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving again")
  M.toggle()
  steps(game, 5)
  T.eq(profileOnDisk(game).stats.runs, 2, "two runs")
end)

T.test("profile run: arriving (parked) sends the final profile before parked, once", function()
  local game = runGame({segments = {{len = 200}}})
  local M = H.main(game)
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "parked" end, math.floor(60 / SIM_DT)),
    "parked; " .. H.trail(game))
  local order = {}
  for _, m in ipairs(game.msgs) do
    if m.kind == "profile" or m.kind == "parked" then order[#order + 1] = m.kind end
  end
  T.eq(table.concat(order, ","), "profile,parked", "the final profile before parked")
  T.eq(carMsgs(game, "profile")[1].final, true, "final")
  T.eq(profileOnDisk(game).stats.runs, 1, "saved")
  M.toggle() -- releases the parked car: no second final message
  steps(game, 5)
  T.eq(#carMsgs(game, "profile"), 1, "once per run")
end)

T.test("profile run: the game AI's run carries and saves the profile too", function()
  local game = runGame()
  local M = H.main(game)
  M.setDriver("game", true)
  M.toggle()
  local start = H.sentCmds(game, "start")[1]
  T.ok(start and start.code:find("obstacles = true, profile = {", 1, true), "game AI start carries the profile")
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving; " .. H.trail(game))
  steps(game, 30)
  M.toggle()
  steps(game, 5)
  T.eq(profileOnDisk(game).stats.runs, 1, "the game AI's run counted")
end)

T.test("profile run: damage +1000 freezes the profile, nothing saved after that", function()
  local game = runGame()
  local M = H.main(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 100
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving")
  steps(game, 60)
  bs.damage = 1200 -- a light knock: the run goes on, the car is no longer the profile's car
  steps(game, 3)
  local frozen = carMsgs(game, "profile_frozen")
  T.eq(#frozen, 1, "one profile_frozen")
  T.eq(frozen[1].why, "damage", "why damage")
  T.ok(profileEvents(game, "frozen")[1], "frozen logged")
  T.eq(H.geState(game), "driving", "the run goes on")
  steps(game, math.floor(31 / SIM_DT))
  M.toggle()
  steps(game, 5)
  T.eq(#carMsgs(game, "profile"), 0, "no profile messages after the freeze")
  T.eq(#profileEvents(game, "saved"), 0, "nothing saved")
  T.eq(#profileFiles(game), 0, "no file")
end)

T.test("profile run: a crash guard hit freezes the profile", function()
  local game = runGame()
  local M = H.main(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 0
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving")
  steps(game, 10)
  bs.damage = 20000
  T.ok(H.stepUntil(game, function(g) return #carMsgs(g, "stopping") > 0 end, 10), "crash stop")
  T.eq(carMsgs(game, "stopping")[1].reason, "crash", "crash")
  T.eq(carMsgs(game, "profile_frozen")[1].why, "crash", "frozen by the crash guard")
  H.stepUntil(game, function(g) return H.geState(g) ~= "stopping" end, 600)
  T.eq(#carMsgs(game, "profile"), 0, "no profile message at the end")
  T.eq(#profileFiles(game), 0, "nothing saved")
end)

T.test("profile messages: an unknown run or a wrong key is not saved", function()
  local game = runGame()
  local M = H.main(game)
  local d = PR.defaults("etk800||00000000", {model = "etk800", config = "", hash = "00000000"})
  M.onVehicleMessage({kind = "profile", run_id = "nope", veh_id = W.VEH_ID, profile = d})
  T.eq(profileEvents(game, "invalid")[1].rec.why, "unknown_run", "unknown run")
  M.toggle()
  local runId = M.getState().run_id
  M.onVehicleMessage({kind = "profile", run_id = runId, veh_id = W.VEH_ID, profile = d})
  local inv = profileEvents(game, "invalid")
  T.eq(inv[#inv].rec.why, "key", "wrong key")
  T.eq(#profileFiles(game), 0, "nothing written")
end)

-- Menu ------------------------------------------------------------------------------

local function menuItem(game, prefix)
  local items = rawget(game.genv, "fearless_menu").items()
  for _, it in ipairs(items) do
    if it.title:sub(1, #prefix) == prefix then return it end
  end
  return nil
end

T.test("profile menu: the status title and notice, forget refused while driving, then forgotten", function()
  local game = runGame()
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  local M = H.main(game)
  T.eq(menuItem(game, "Profile:").title, "Profile: 0 runs, 0.0 km", "a new car")
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving")
  steps(game, math.floor(31 / SIM_DT))
  local title = menuItem(game, "Profile:").title
  T.ok(title:match("^Profile: 1 run, %d+%.%d km$"), "runs and km in the title: " .. title)
  local s0 = #game.screen
  menuItem(game, "Profile:").onSelect()
  T.ok(H.screenHas(game, "etk800 - 1 run", s0), "notice: " .. tostring(game.screen[#game.screen]))
  -- the straight's speed-ups are accel steadies: learned by now (task 3)
  local seen = PR.copy(profileOnDisk(game))
  local n = PR.surfaceSummary(seen)
  T.ok(n >= 1 and seen.stats.events.own >= 1, "learned on the 3 km straight")
  T.ok(H.screenHas(game, string.format("learning events own AI %d / game AI 0 / profile 0; %d surface", seen.stats.events.own, n),
    s0), "events and grip: " .. tostring(game.screen[#game.screen]))
  menuItem(game, "Forget this car's learning").onSelect()
  T.ok(H.screenHas(game, "stop the AI first", s0), "refused while driving")
  T.eq(profileOnDisk(game).stats.runs, 1, "still there")
  M.toggle()
  steps(game, 5)
  local vh = H.vown(game).debugVeh()
  T.ok(vh.powerKey ~= nil, "the run loaded the car's envelope under its key (L1)")
  vh.powerEnvOf()
  local s1 = #game.screen
  menuItem(game, "Forget this car's learning").onSelect()
  T.ok(H.screenHas(game, "Fearless Driver: etk800 - learning forgotten", s1), "forgotten notice")
  steps(game, 2)
  -- (L1, Codex review D) the car forgets its envelope too: the next run loads the fresh profile's
  T.eq(vh.powerKey, nil, "the envelope's key forgotten")
  T.eq(vh.powerEnv, nil, "the envelope forgotten")
  local reset = profileOnDisk(game)
  T.eq(reset.stats.runs, 0, "defaults on disk")
  T.eq(next(reset.surfaces), nil, "forget clears the learned surfaces")
  T.eq(reset.stats.events.own, 0, "and the learning events")
  local s2 = #game.screen
  menuItem(game, "Profile:").onSelect()
  T.ok(H.screenHas(game, "learning events own AI 0 / game AI 0 / profile 0; no grip learned yet", s2), "no grip after forget")
  T.ok(profileEvents(game, "reset")[1], "reset logged")
  T.eq(menuItem(game, "Profile:").title, "Profile: 0 runs, 0.0 km", "title reset")
end)

-- Learned grip (task 3a) ------------------------------------------------------------------

local BENDY = {{len = 200}, {r = 70, deg = 90, right = true}, {len = 250}, {r = 60, deg = 100}, {len = 300},
  {r = 90, deg = 80, right = true}, {len = 400}, {r = 80, deg = 90}, {len = 2000}}

-- The opts of the n-th start command (its Lua call evaluated on a stub).
local function startOpts(game, n)
  local cmd = H.sentCmds(game, "start")[n]
  if not cmd then return nil end
  local got
  local f = assert(loadstring(cmd.code))
  setfenv(f, {fearless_vdrive = {start = function(_, _, opts) got = opts end}})
  f()
  return got
end

T.test("profile run: the learned surfaces are saved and the next run starts with the same values", E.withLockSweep(function()
  local game = runGame({segments = BENDY})
  local M = H.main(game)
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving")
  steps(game, math.floor(45 / SIM_DT))
  M.toggle()
  steps(game, 5)
  local disk = profileOnDisk(game)
  T.ok(disk.surfaces.ASPHALT, "ASPHALT learned and saved")
  T.ok(disk.stats.events.own > 0, "learning events saved")
  local learnMsgs = carMsgs(game, "learn")
  T.ok(#learnMsgs > 0, "learn events from the car")
  T.ok(#H.events(game, "learn") >= #learnMsgs, "logged as learn events")
  steps(game, 30)
  M.toggle()
  T.ok(profileEvents(game, "loaded")[1], "loaded at the second start")
  local opts = startOpts(game, 2)
  T.ok(opts and opts.profile, "the second start carries the profile")
  T.deepEq(opts.profile.surfaces, disk.surfaces, "the same learned values")
  T.deepEq(opts.profile.stats.events, disk.stats.events, "the same event counts")
  -- the steering (task 5): K on the bends and the sweep's G0 saved, loaded, logged
  local e = disk.steer and disk.steer.k and disk.steer.k.ASPHALT
  T.ok(e and e.k > 0 and e.s > 0, "K learned on ASPHALT and saved")
  T.ok(disk.steer.g0 and disk.steer.g0 > 0, "the sweep's G0 saved")
  local carried = opts.profile.steer
  T.near(carried.g0, disk.steer.g0, 1e-9, "the second start carries G0 (the literal's digits)")
  T.ok(disk.steer.lock, "full lock saved")
  T.near(carried.lock, disk.steer.lock, 1e-9, "the second start carries the full lock")
  T.near(carried.k.ASPHALT.k, e.k, 1e-12, "and K")
  T.near(carried.k.ASPHALT.s, e.s, 1e-6, "and its seconds")
  local ld = profileEvents(game, "loaded")[1].rec
  T.ok(ld.k == e.k and ld.g0 == disk.steer.g0 and ld.ksurf == "ASPHALT", "the loaded event's k, g0, ksurf")
  local fin
  for _, f in ipairs(profileEvents(game, "saved")) do if f.rec.final then fin = f.rec end end
  T.ok(fin and fin.k == e.k and fin.g0 == disk.steer.g0 and fin.ksurf == "ASPHALT", "the run's end: its K and G0")
  M.toggle()
  steps(game, 5)
end))

T.test("profile run: damage mid-run stops the positive learning (only losses after the freeze)", function()
  local game = runGame({segments = BENDY})
  local M = H.main(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 0
  M.toggle()
  T.ok(H.stepUntil(game, function(g) return H.geState(g) == "driving" end, 60), "driving")
  steps(game, math.floor(25 / SIM_DT))
  local before = 0
  for _, m in ipairs(carMsgs(game, "learn")) do if m.new > m.old then before = before + 1 end end
  T.ok(before > 0, "raised before the damage: " .. before)
  bs.damage = 1200
  steps(game, 3)
  T.eq(#carMsgs(game, "profile_frozen"), 1, "frozen")
  local from = #game.msgs
  steps(game, math.floor(30 / SIM_DT))
  local obs, raised = 0, 0
  for _, m in ipairs(carMsgs(game, "learn_obs", from)) do if m.what == "steady" then obs = obs + 1 end end
  for _, m in ipairs(carMsgs(game, "learn", from)) do
    if m.new > m.old then raised = raised + 1 end
    T.eq(m.why, "loss", "only losses after the freeze")
  end
  T.ok(obs > 0, "steadies still observed: " .. obs)
  T.eq(raised, 0, "nothing raised after the freeze")
  M.toggle()
  steps(game, 5)
end)

T.test("profiles: a file with broken surfaces -> defaults, invalid", function()
  local game, P = geGame()
  local _, info = P.forVehicle(game.gveh)
  local d = PR.defaults(info.key, info.meta)
  local bins = {}
  for i = 1, 5 do bins[i] = {0, 0, 0, 0, 0, 0} end
  bins[3] = {0.9, 0.8, 0.5, 1, 0, 0} -- ok over est
  d.surfaces.ASPHALT = {lat = bins}
  game.files[info.path] = json.encode(d)
  local p, i = P.forVehicle(game.gveh)
  T.eq(i.what, "invalid", "broken surfaces")
  T.eq(i.why, "type:surfaces.ASPHALT.lat.3", "why")
  T.eq(next(p.surfaces), nil, "the defaults")
end)

-- Steering (docs/v0.3.5-grip-plan.md 3.7, 8 task 5) -----------------------------------

T.test("profile: steer validated field by field (bad ones dropped, unknown kept)", function()
  local d = PR.defaults("m|p|h")
  d.steer = {g0 = 0.21, k = {ASPHALT = {k = 0.0015, s = 42}, GRAVEL = {k = 0.002}}, future = {x = 1}}
  local v = assert(PR.validate(PR.copy(d), "m|p|h"))
  T.deepEq(v.steer, d.steer, "a good steer stays as it is")
  local bad = PR.copy(d)
  bad.steer.g0, bad.steer.lock = 1.5, 1
  bad.steer.k.ASPHALT.s = -1
  bad.steer.k.GRAVEL.k = PR.STEER_K_MAX * 2
  bad.steer.k.DIRT = {k = -0.001, s = 5}
  bad.steer.k.SAND = "x"
  bad.steer.k.SNOW = {k = 0.001, s = 99999, note = "kept"}
  bad.steer.k[3] = {k = 0.001}
  bad.surfaces = {ASPHALT = {}}
  v = assert(PR.validate(bad, "m|p|h"))
  T.eq(v.steer.g0, nil, "g0 out of (0, 1) dropped")
  T.eq(v.steer.lock, nil, "lock out of (0, 1) dropped")
  T.deepEq(v.steer.k.ASPHALT, {k = 0.0015}, "a negative s dropped, its k kept")
  T.eq(v.steer.k.GRAVEL, nil, "k over K_MAX: the entry dropped")
  T.eq(v.steer.k.DIRT, nil, "negative k: the entry dropped")
  T.eq(v.steer.k.SAND, nil, "not a table")
  T.eq(v.steer.k[3], nil, "not a material name")
  T.deepEq(v.steer.k.SNOW, {k = 0.001, s = PR.STEER_S_MAX, note = "kept"}, "s capped, unknown kept")
  T.deepEq(v.steer.future, {x = 1}, "unknown steer field kept")
  T.deepEq(v.surfaces, {ASPHALT = {}}, "the rest of the profile stays")
  local g0Zero = PR.copy(d)
  g0Zero.steer.g0, g0Zero.steer.k = 0, 7
  v = assert(PR.validate(g0Zero, "m|p|h"))
  T.deepEq(v.steer, {future = {x = 1}}, "g0 0 and a k that is not a table dropped")
  local noSteer = PR.copy(d)
  noSteer.steer = nil
  T.deepEq(assert(PR.validate(noSteer)).steer, {}, "a missing steer filled")
  T.eq(select(2, PR.validate((function() local x = PR.copy(d) x.steer = 5 return x end)())), "type:steer",
    "a steer that is not a table is a broken profile (as before)")
end)

T.test("profile: steerStart picks the surface's K, else the most steady seconds; record grows s", function()
  T.deepEq({PR.steerStart(nil, "ASPHALT")}, {}, "no profile")
  local p = PR.defaults("m|p|h")
  T.deepEq({PR.steerStart(p, "ASPHALT")}, {}, "empty steer: nothing")
  p.steer = {g0 = 0.2, k = {ASPHALT = {k = 0.001, s = 10}, GRAVEL = {k = 0.003, s = 50}, DIRT = {k = 0.002, s = 50}}}
  T.deepEq({PR.steerStart(p, "ASPHALT")}, {0.001, 0.2, "ASPHALT"}, "the surface's entry")
  T.deepEq({PR.steerStart(p, nil)}, {0.002, 0.2, "DIRT"}, "most seconds; a tie by name")
  T.deepEq({PR.steerStart(p, "ICE")}, {0.002, 0.2, "DIRT"}, "an unknown surface: the most seconds")
  local q = PR.defaults("m|p|h")
  PR.steerRecordK(q, "ASPHALT", 0.0012, 0.5)
  PR.steerRecordK(q, "ASPHALT", 0.0014, 0.25)
  PR.steerRecordK(q, nil, 0.0014, 1)
  PR.steerRecordK(q, "GRAVEL", 0.5, 1)
  PR.steerRecordG0(q, 0.21, 0.26)
  PR.steerRecordG0(q, 0.21, 0.35)
  PR.steerRecordG0(q, 2)
  T.deepEq(q.steer, {g0 = 0.21, lock = 0.26, k = {ASPHALT = {k = 0.0014, s = 0.75}}}, "recorded; invalid values ignored")
  q.steer.k.ASPHALT.s = PR.STEER_S_MAX - 0.1
  PR.steerRecordK(q, "ASPHALT", 0.0014, 1)
  T.eq(q.steer.k.ASPHALT.s, PR.STEER_S_MAX, "s capped")
end)
