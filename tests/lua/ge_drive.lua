-- Shared harness for the GE-side drive tests (test_ge_own.lua,
-- test_ge_obstacle.lua): fearless_main with the real vehicle side
-- (fearless_vdrive + its back-ends) on the fake car, a GPS route through map
-- nodes, the car's messages, log events and samples captured, and
-- core_groundMarkers' route tracking before every frame.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")

local H = {}

local HW = 3.5
local rad = math.rad

-- Map nodes every 5 m from (0, 0) heading north (segments: {len = m} or
-- {r = m, deg = angle, right = bool}) and the GPS route through them. ground
-- (x, y) -> z and navOffset (m) give the nodes' height (default 0). links:
-- consecutive nodes linked as a two-way road (the road graph's queries; the
-- fake map's own unlinked nodes a, b, c lie on the track's first 50 m and
-- are removed, or the graph's path search would start on them).
local function track(game, segments, ground, navOffset, links)
  local names, x, y, th = {}, 0, 0, math.pi / 2
  if links then game.mapNodes.a, game.mapNodes.b, game.mapNodes.c = nil, nil, nil end
  local function node(px, py)
    local name = "t" .. (#names + 1)
    local z = (ground and ground(px, py) or 0) + (navOffset or 0)
    game.mapNodes[name] = {pos = W.vec3(px, py, z), radius = HW, links = {}}
    local prev = names[#names]
    if links and prev then
      local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
      game.mapNodes[prev].links[name], game.mapNodes[name].links[prev] = e, e
    end
    names[#names + 1] = name
  end
  node(0, 0)
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / 5))
    -- seg.steps: the node spacings (m, cycled; the last one shortened to
    -- end on len) and seg.jitter: the nodes' sideways offsets (m, cycled)
    -- off the exact line, like the game's irregular navgraph polygons
    local steps, jit = seg.steps, seg.jitter
    if steps then n = 0 end
    local done, j = 0, 0
    while steps and done < len - 1e-6 do
      j = j + 1
      local ds = math.min(steps[(j - 1) % #steps + 1], len - done)
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      done = done + ds
      local o = jit and jit[(j - 1) % #jit + 1] or 0
      node(x - math.sin(th) * o, y + math.cos(th) * o)
    end
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      node(x, y)
    end
  end
  W.setGpsRoute(game, names)
  return names, game.mapNodes[names[#names]].pos
end

local function main(game) return rawget(game.genv, "fearless_main") end
local function vown(game) return rawget(game.venv, "fearless_vown") end
local function geState(game) return main(game).getState().state end

local function copy(t)
  local out = {}
  for k, v in pairs(t or {}) do out[k] = v end
  return out
end

-- Wraps fearless_main's car messages and fearless_log's events and samples.
local function capture(game)
  local M = main(game)
  local onMsg = M.onVehicleMessage
  M.onVehicleMessage = function(m)
    if type(m) == "table" and m.kind ~= "sample" then game.msgs[#game.msgs + 1] = copy(m) end
    return onMsg(m)
  end
  local L = rawget(game.genv, "fearless_log")
  local ev, sm = L.event, L.sample
  L.event = function(name, rec)
    game.events[#game.events + 1] = {name = name, rec = copy(rec), frame = game.frame}
    return ev(name, rec)
  end
  L.sample = function(rec)
    game.samples[#game.samples + 1] = copy(rec)
    return sm(rec)
  end
end

-- opts: segments (default a 600 m straight), car (fake car options; its
-- world's ground also gives the nodes' height), navOffset, links (track),
-- setup(game).
-- A following case's premise without the overtake (0.4.3 5f: a road without
-- lane counts no longer blocks the pass, the "fit" gate plans it): the
-- passing side never fits, as the old "lanes" gate did on these roads.
function H.noPass(game)
  game.venv.require("fearless/style").fearless.passSideGap = 1e3
end

local function newGame(opts)
  opts = opts or {}
  local game = W.gameLikeGE({car = opts.car or {}})
  game.sent, game.msgs, game.events, game.samples = {}, {}, {}, {}
  local orig = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {frame = game.frame, t = game.t, code = code}
    return orig(self, code)
  end
  local world = opts.car and opts.car.world
  game.names, game.goal = track(game, opts.segments or {{len = 600}}, world and world.ground, opts.navOffset,
    opts.links)
  if opts.setup then opts.setup(game) end
  if opts.noPass then H.noPass(game) end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  capture(game)
  for _ = 1, 3 do
    W.trackGpsRoute(game)
    S.step(game)
  end
  T.eq(main(game).getDriver(), "own", "the own AI is the default driver")
  return game
end

local function step(game)
  W.trackGpsRoute(game)
  S.step(game)
end

local function stepUntil(game, cond, maxFrames)
  for i = 1, maxFrames do
    step(game)
    if cond(game) then return i end
  end
  return nil
end

local function sentCmds(game, name, from)
  local out, pat = {}, "fearless_vdrive." .. name .. "("
  for i = from or 1, #game.sent do
    if game.sent[i].code:find(pat, 1, true) then out[#out + 1] = game.sent[i] end
  end
  return out
end

local function seqOf(code) return tonumber(code:match('setPath%(%s*"[^"]*"%s*,%s*(%d+)')) end

-- The points of a setPath / start command (fearless/main ptsLiteral: one flat
-- array {x1, y1, z1, hw1, ...}, 1 cm, hw 0.1 m, 0 = none) as {x, y, z, hw}.
local function parsePts(code)
  local lit = code:match('setPath%(%s*"[^"]*"%s*,%s*%d+%s*,%s*(%b{})') or code:match("pts = (%b{})")
  local nums = {}
  for n in (lit or ""):gmatch("[^,{}%s]+") do nums[#nums + 1] = tonumber(n) end
  local out = {}
  for i = 1, #nums - 3, 4 do
    local hw = nums[i + 3]
    out[#out + 1] = {x = nums[i], y = nums[i + 1], z = nums[i + 2], hw = hw and hw > 0 and hw or nil}
  end
  return out
end

local function events(game, name, from)
  local out = {}
  for i = from or 1, #game.events do
    if game.events[i].name == name then out[#out + 1] = game.events[i] end
  end
  return out
end

local function screenHas(game, key, from)
  for i = from or 1, #game.screen do
    if tostring(game.screen[i]):find(key, 1, true) then return true end
  end
  return false
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.msgs) do out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason) .. ")" end
  return "car: " .. table.concat(out, " ") .. " | screen: " .. table.concat(game.screen, " / ")
end

-- toggle() until GE mirrors DRIVING.
local function startOwn(game)
  main(game).toggle()
  local n = stepUntil(game, function(g) return geState(g) == "driving" end, 60)
  T.ok(n, "own run reached driving; " .. trail(game))
  return main(game).getState().run_id
end

-- BeamNG.Earth's OSRM polyline along the map nodes `names` (docs/api-notes.md
-- 11b, the 0.4.2 play test): a point every `step` m (default 15), off(s) m to
-- the left of the road (default: 1.0 and 2.5 m alternating every 90 m, one
-- segment between them = kinks), +-noise m of jitter (default 0.3,
-- deterministic). Returns a function giving fresh path entries ({pos}, no wp).
local function lineRoute(game, names, opts)
  opts = opts or {}
  local step, noise = opts.step or 15, opts.noise or 0.3
  local off = opts.off or function(s) return math.floor(s / 90) % 2 == 0 and 1.0 or 2.5 end
  local pts, seed = {}, 12345
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648 * 2 - 1
  end
  local s, nextS = 0, 0
  for i = 1, #names - 1 do
    local a, b = game.mapNodes[names[i]].pos, game.mapNodes[names[i + 1]].pos
    local l = (b - a):length()
    local tx, ty = (b.x - a.x) / l, (b.y - a.y) / l
    while nextS <= s + l + 1e-9 do
      local t = (nextS - s) / l
      local d = off(nextS) + noise * rnd()
      pts[#pts + 1] = {a.x + (b.x - a.x) * t - ty * d, a.y + (b.y - a.y) * t + tx * d, a.z + (b.z - a.z) * t}
      nextS = nextS + step
    end
    s = s + l
  end
  local e = game.mapNodes[names[#names]].pos
  local pa = game.mapNodes[names[#names - 1]].pos
  local l = (e - pa):length()
  local d = off(s)
  pts[#pts + 1] = {e.x - (e.y - pa.y) / l * d, e.y + (e.x - pa.x) / l * d, e.z}
  return function()
    local out = {}
    for i, p in ipairs(pts) do out[i] = {pos = W.vec3(p[1], p[2], p[3])} end
    return out
  end
end

-- Earth's source switch by speed (hysteresis): the line above up (default
-- 25 m/s), the map nodes below down (23). Call before each step; returns the
-- number of switches so far.
local function speedSwitch(game, line, up, down)
  local FC = require("fake_car")
  local mode, n = "nodes", 0
  return function()
    local v = FC.speed(game.car)
    local want = mode
    if mode == "nodes" and v > (up or 25) then want = "line" end
    if mode == "line" and v < (down or 23) then want = "nodes" end
    if want ~= mode then
      mode, n = want, n + 1
      W.setGpsRoute(game, mode == "line" and line() or game.names)
    end
    return n, mode
  end
end

H.lineRoute = lineRoute
H.speedSwitch = speedSwitch
H.track = track
H.main = main
H.vown = vown
H.geState = geState
H.copy = copy
H.capture = capture
H.newGame = newGame
H.step = step
H.stepUntil = stepUntil
H.sentCmds = sentCmds
H.seqOf = seqOf
H.parsePts = parsePts
H.events = events
H.screenHas = screenHas
H.trail = trail
H.startOwn = startOwn
H.HW = HW

return H
