-- Shared helpers for the GE -> vehicle window chain tests (test_window_chain,
-- test_highspeed_steer): a route of nodes, GE's window cut from the car's
-- place and its flat point array, the vehicle-side game, and a feeder that
-- sends a window every 0.5 s (optionally late) like fearless/main does.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local E = require("env")
local W = require("fake_world")
local P = require("fearless/path")

local WIN = E.newEnv({}).require("fearless/window")

local L = {}

local sqrt, rad, sin, cos = math.sqrt, math.rad, math.sin, math.cos

L.HW = 3.5
L.WIN = WIN

-- Deterministic pseudo-random numbers in [-1, 1].
function L.rng(seed)
  return function()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648 * 2 - 1
  end
end

-- Route nodes every `step` m from (0, 0) heading north (segments as in
-- test_vown: {len} or {r, deg, right}), shifted sideways by up to `jitter` m;
-- z(s) gives the height. Returns the nodes and the clean centre line.
function L.route(segments, step, jitter, z, seed)
  local rnd = L.rng(seed or 7)
  local nodes, line = {}, {}
  local x, y, th, s = 0, 0, math.pi / 2, 0
  local function add()
    local j = jitter > 0 and rnd() * jitter or 0
    local h = z and z(s) or 0
    line[#line + 1] = {x = x, y = y, z = h, hw = L.HW}
    nodes[#nodes + 1] = {x = x + sin(th) * j, y = y - cos(th) * j, z = h, hw = L.HW}
  end
  add()
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / step))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th, s = x + cos(mid) * ds, y + sin(mid) * ds, th + turn, s + ds
      add()
    end
  end
  return nodes, line
end

-- GE's window from the car's place (px, py) on the route: route[1] = that
-- place, then the nodes after it (fearless/main windowRoute + window.cut).
function L.cutAt(nodes, raw, px, py, v)
  local pr = P.project(raw, px, py)
  local at = P.pointAt(raw, pr.s)
  local r = {{x = at.x, y = at.y, z = at.z, hw = L.HW}}
  local acc = 0
  for i = 2, #nodes do
    acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2
      + (nodes[i].z - nodes[i - 1].z) ^ 2)
    if acc > pr.s + 0.5 then r[#r + 1] = nodes[i] end
  end
  return WIN.cut(r, WIN.length(v))
end

-- GE's flat point array (fearless/main ptsLiteral).
function L.literal(pts)
  local parts = {}
  for i, p in ipairs(pts) do
    parts[i] = string.format("%.2f,%.2f,%.2f,%s", p.x, p.y, p.z, p.hw and string.format("%.1f", p.hwGiven == false and -p.hw or p.hw) or "0")
  end
  return "{" .. table.concat(parts, ",") .. "}"
end

-- The vehicle VM with fearless_vdrive loaded; game.vmsgs collects its
-- messages to GE (samples left out).
function L.newGame(car)
  local game = W.gameLikeGE({car = car})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then game.vmsgs[#game.vmsgs + 1] = m end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

function L.cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
function L.vown(game) return rawget(game.venv, "fearless_vown") end

function L.trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason) .. ")" end
  return table.concat(out, " ")
end

-- Starts an own-driver run "r1" on the window cut at the route's start;
-- profile (optional): the start's opts.profile (a fearless/profile table);
-- extra (optional): more start opts as a Lua literal (e.g. 'line = "centre"').
function L.start(game, nodes, raw, v, profile, extra)
  local w0 = L.cutAt(nodes, raw, game.car.x, game.car.y, v)
  L.cmd(game, string.format('fearless_vdrive.start("r1", {}, {driver = "own", obstacles = false, path = {seq = 1,'
    .. " pts = %s}%s%s})", L.literal(w0.pts),
    profile and ", profile = " .. require("fearless/profile").literal(profile) or "",
    extra and ", " .. extra or ""))
end

-- GE's side of the chain: call tick() once before every S.step. A window is
-- cut from the car's place every 0.5 s; `late(n)` returns a delay (s) for the
-- n-th window: it is cut on time but delivered late, and nothing else
-- arrives meanwhile. f.sent[seq] = the points sent, f.late = late windows.
function L.feeder(game, nodes, raw, speedOf, late)
  local f = {seq = 1, n = 0, late = 0, sent = {}}
  local nextCut, held = 0.5, nil
  function f.tick()
    L.cmd(game, string.format('fearless_vdrive.heartbeat("r1", %d)', game.frame))
    if game.t >= nextCut then
      f.n, f.seq, nextCut = f.n + 1, f.seq + 1, nextCut + 0.5
      local w = L.cutAt(nodes, raw, game.car.x, game.car.y, speedOf(game.car))
      f.sent[f.seq] = w.pts
      local delay = late and late(f.n) or 0
      if not held then
        if delay > 0 then
          held, f.late = {at = game.t + delay, seq = f.seq, pts = w.pts}, f.late + 1
        else
          L.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil)', f.seq, L.literal(w.pts)))
        end
      end
    end
    if held and game.t >= held.at then
      L.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil)', held.seq, L.literal(held.pts)))
      held = nil
    end
  end
  return f
end

return L
