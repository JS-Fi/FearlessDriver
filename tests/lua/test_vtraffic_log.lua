-- fearless_vtraffic's "tr_car" log (the 0.4.2 play test, squeeze pass):
-- every tracked car's lateral offset on the window's centre line and its
-- size, about once a second, through the real vehicle -> GE transport.
local T = require("testlib")
local FT = require("fake_traffic")
local H = require("ge_drive")
local newGame, step, events, startOwn = H.newGame, H.step, H.events, H.startOwn

local abs = math.abs

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

T.test("vtraffic log: a same-direction and an oncoming car at known offsets -> tr_car about once a second with "
  .. "their ids, offsets, directions and sizes", function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 10}})
  local line, back = routeLine(game), routeLine(game, true)
  local Lb = back[1][2] - back[#back][2]
  local y0 = game.car.y - line[1][2]
  local F = FT.install(game, {
    {id = 701, path = line, s0 = y0 + 60, speed = 12, offset = 2.6, len = 4.6, wid = 1.85},
    {id = 702, path = back, s0 = Lb - (y0 + 250), speed = 10, offset = 2.9, len = 5.1, wid = 2.0},
  })
  local ev0 = #game.events + 1
  startOwn(game)
  local t1 = game.t + 6
  while game.t < t1 do step(game) end
  local recs = {}
  for _, e in ipairs(events(game, "tr_car", ev0)) do recs[#recs + 1] = e.rec end
  T.ok(#recs >= 5 and #recs <= 7, "about one a second for 6 s: " .. #recs)
  for i = 2, #recs do
    local dt = recs[i].t - recs[i - 1].t
    T.ok(abs(dt - 1) <= 0.15, string.format("period %.2f s (message %d)", dt, i))
  end
  local want = {[701] = {d = 2.6, dir = "same", wid = 1.85, len = 4.6},
    [702] = {d = -2.9, dir = "oncoming", wid = 2.0, len = 5.1}}
  for i, r in ipairs(recs) do
    T.ok(type(r.cars) == "table" and #r.cars == 2, "two cars in message " .. i)
    T.ok(type(r.own) == "table" and type(r.own.d) == "number" and type(r.own.hw) == "number" and r.own.hw > 0,
      "own d, hw in message " .. i)
    local seen = {}
    for _, c in ipairs(r.cars or {}) do
      local w = want[c.id]
      T.ok(w ~= nil, "a known id: " .. tostring(c.id))
      if w then
        seen[c.id] = true
        T.ok(type(c.d) == "number" and abs(c.d - w.d) <= 0.05,
          string.format("car %s d %s ~ %.2f", tostring(c.id), tostring(c.d), w.d))
        T.eq(c.dir, w.dir, "car " .. c.id .. " dir")
        T.ok(abs(c.wid - w.wid) < 1e-6 and c.widKnown == true, "car " .. c.id .. " wid known")
        T.ok(type(c.len) == "number" and abs(c.len - w.len) < 1e-6, "car " .. c.id .. " len " .. tostring(c.len))
        T.ok(type(c.hw) == "number" and c.hw > 0 and type(c.s) == "number" and type(c.v) == "number",
          "car " .. c.id .. " hw, s, v")
      end
    end
    T.ok(seen[701] and seen[702], "both cars in message " .. i)
    -- nearest first: the lead (60 m) before the oncoming car (250 m, closing)
    T.ok(r.cars[1] and r.cars[1].id == 701, "nearest first in message " .. i)
  end
  T.ok(F ~= nil, "fake traffic")
end)
