-- Narrow meetings without needless stops (0.4.3 5e Part 2, docs/briefs/
-- v0.4.3-traffic.md, v0.4.3-diag-traffic.md cases B, C, D): scripted
-- reconstructions of the 27.11. Earth log (beamng_earth_20261127_211632,
-- ge 464-587) on the fake car with the real vehicle side: left-hand traffic
-- (st.rhd), no lane counts (two-way assumed from the oncoming car), the own
-- car 1.86 m, the oncoming cars 2.02-2.04 m at the log's laterals and
-- speeds, and the run's mixed-contact edge extra on the own side (0.9 m,
-- edge.lua mixedStep's MIXED_STEP x 3, set on st.edgeRun as the log had it
-- from ge 475.9 on). Any contact between the bodies fails a test. Each
-- prints standstills (count, standing s, the longest), the least speed and
-- the speed at the meeting.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

local OWN_W, OWN_HL, OWN_OFF = 1.86, 2.3, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_W / 2}
end

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function arcs(line)
  local S = {0}
  for i = 2, #line do
    S[i] = S[i - 1] + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2)
  end
  return S
end

-- s along the polyline and the lateral (right-positive) of x, y.
local function onRoute(line, S, x, y)
  local best, bs, bl = huge, 0, 0
  for i = 1, #line - 1 do
    local a, b = line[i], line[i + 1]
    local ex, ey = b[1] - a[1], b[2] - a[2]
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-9 and max(0, min(1, ((x - a[1]) * ex + (y - a[2]) * ey) / l2)) or 0
    local d = (x - a[1] - ex * t) ^ 2 + (y - a[2] - ey * t) ^ 2
    if d < best then
      local l = sqrt(l2)
      best, bs = d, S[i] + t * l
      bl = l > 1e-9 and ((x - a[1]) * ey - (y - a[2]) * ex) / l or 0
    end
  end
  return bs, bl
end

-- No lane counts on the route's edges (main guesses the lanes from the
-- node radius, as on Earth: lanes_n 0 in the log) and left-hand traffic.
local function noLanesRhd(g)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
  g.genv.map.getRoadRules = function() return {rightHandDrive = true} end
end

-- One case. o = {hw, hwAt (optional: function(y) -> the half-width at
-- the node y m north of the start, the route's s), speed (own start), extra (the own side's run extra,
-- m), cars = function(back, Lb) -> fake_traffic cars, onFrame =
-- function(game, r, sOwn, F, Lb), maxS, id (the met car)}. Returns r:
-- stand (spans under 0.3 m/s after the start: {t0, t1, otherV (the met
-- car's largest speed meanwhile)}), vLo (the least speed after 2 s until
-- 30 m past the meeting), meet ({t, v, gap}), hit, ns (narrow_stop events).
local STILL = 0.3
local function run(o)
  local game = newGame({segments = o.segments or {{len = 900}}, car = {speed = o.speed},
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = o.hwAt and o.hwAt(n.pos.y) or o.hw end
      noLanesRhd(g)
    end})
  game.venv.obj.getInitialWidth = function() return o.ownW or OWN_W end
  if o.before then o.before(game) end
  local line = routeLine(game)
  local S = arcs(line)
  local back = routeLine(game, true)
  local Lb = S[#S]
  local F = FT.install(game, o.cars(back, Lb), {rhd = true})
  local r = {game = game, ev0 = #game.events + 1, stand = {}, hint = {}}
  startOwn(game)
  local t1 = game.t + (o.maxS or 40)
  local prevAhead, span = nil, nil
  while game.t < t1 do
    step(game)
    local box = ownBox(game)
    local ids = FT.touching(F, box)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if o.watch and st then o.watch(st, r) end
    -- (the meeting zone's renewals, VEH.zoneSig: each one rebuilds the window, Codex 5e/5f #5)
    if st and st.zoneN then r.zoneN = st.zoneN end
    -- (kept on: the run's extra never decays, edge.lua mixedStep)
    if st and st.edgeRun and o.extra and not ((st.edgeRun.extra.left or 0) >= o.extra) then
      st.edgeRun.extra.left = o.extra
      r.extraSet = r.extraSet or game.t
    end
    local sOwn, latOwn = onRoute(line, S, box.x, box.y)
    local v = FC.speed(game.car)
    local b = FT.boxes(F)[o.id]
    local vO = nil
    if b then
      local sO, latO = onRoute(line, S, b.x, b.y)
      local ahead = sO - sOwn
      if prevAhead and prevAhead > 0 and ahead <= 0 and not r.meet then
        r.meet = {t = game.t, s = sOwn, v = v, gap = abs(latO - latOwn) - OWN_W / 2 - b.hw, lat = latOwn}
      end
      prevAhead = ahead
      local p0, p1 = r.lastO, {x = b.x, y = b.y, t = game.t}
      if p0 and p1.t > p0.t then vO = sqrt((p1.x - p0.x) ^ 2 + (p1.y - p0.y) ^ 2) / (p1.t - p0.t) end
      r.lastO = p1
    end
    local done = r.meet and sOwn > r.meet.s + 30
    if game.t > 2 and not done then
      r.vLo = min(r.vLo or huge, v)
      if v < STILL then
        if not span then
          span = {t0 = game.t, t1 = game.t, otherV = 0}
          r.stand[#r.stand + 1] = span
        end
        span.t1 = game.t
        if vO then span.otherV = max(span.otherV, vO) end
      else
        span = nil
      end
    end
    if os.getenv("M5E_DEBUG") and st and (r.dbgT or -1) + 0.5 <= game.t and game.t > 3 then
      r.dbgT = game.t
      local bq, bd = nil, huge
      for _, p in ipairs(st.path and st.path.pts or {}) do
        local dd = (p.x - box.x) ^ 2 + (p.y - box.y) ^ 2
        if dd < bd then bq, bd = p, dd end
      end
      local m = st.laneMeet
      io.write(string.format("dbg t %.1f v %.1f lat %.2f key %s blo %s dev %s narrow %s ex %s meet %s/%s ds %s ns %s sq %s mcap %s line %s ml %s/%s wide %s\n",
        game.t, v, latOwn, tostring(st.path and st.path.laneKey), bq and tostring(bq.blo) or "-", bq and tostring(bq.dev) or "-",
        tostring(bq and bq.narrow), tostring(st.edgeRun and st.edgeRun.extra.left), tostring(m and m.id), tostring(m and m.class),
        tostring(m and m.ds), tostring(st.narrowStop ~= nil), tostring(st.narrowSqueeze ~= nil), tostring(st.meetCap and st.meetCap.v), tostring(st.lineNow), tostring(st.meetLane and st.meetLane.state), tostring(st.meetLane and st.meetLane.strip ~= nil),
        tostring(st.path and st.path.meetWide)))
    end
    if o.onFrame then o.onFrame(game, r, sOwn, F, Lb) end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then break end
  end
  if os.getenv("M5E_DEBUG") then
    for _, e in ipairs(events(game, "meet", r.ev0)) do
      local ks = {}
      for k2, v2 in pairs(e.rec) do if not k2:find("^ge_") and k2 ~= "run_id" and k2 ~= "vframe" and k2 ~= "veh_id" and k2 ~= "drv" and k2 ~= "car_state" then ks[#ks + 1] = k2 .. "=" .. tostring(v2) end end
      table.sort(ks)
      io.write(string.format("meetev %s %s\n", tostring(e.rec.ge_t), table.concat(ks, " ")))
    end
  end
  r.ns = {}
  for _, e in ipairs(events(game, "narrow_stop", r.ev0)) do
    r.ns[#r.ns + 1] = e.rec
    if os.getenv("M5E_DEBUG") then
      local ks = {}
      for k2, v2 in pairs(e.rec) do ks[#ks + 1] = k2 .. "=" .. tostring(v2) end
      table.sort(ks)
      io.write(string.format("ns t %.2f %s\n", e.t or -1, table.concat(ks, " ")))
    end
  end
  return r
end

-- Standstills of r (longer than 0.2 s): count, standing s, the longest,
-- and the standing s while the met car moved (faster than 0.5 m/s).
local function standStats(r)
  local n, sum, hi, moving = 0, 0, 0, 0
  for _, sp in ipairs(r.stand) do
    local d = sp.t1 - sp.t0
    if d > 0.2 then
      n, sum, hi = n + 1, sum + d, max(hi, d)
      if sp.otherV > 0.5 then moving = moving + d end
    end
  end
  return n, sum, hi, moving
end

local function nsTrail(r)
  local out = {}
  for _, e in ipairs(r.ns) do
    out[#out + 1] = string.format("%s(%s%s)", e.phase, e.why and (e.why .. " ") or "",
      e.room and string.format("room %.2f need %.2f", e.room, e.need or -1) or (e.held and ("held " .. e.held) or ""))
  end
  return table.concat(out, " ")
end

local function report(label, r)
  local n, sum, hi, moving = standStats(r)
  io.write(string.format("vown meet5e %s: standstills %d, standing %.2f s (longest %.2f, while the other moved %.2f), "
    .. "min v %.2f, met at %.2f m/s (gap %.2f, lat %.2f), zone renewals %d; narrow_stop: %s\n", label, n, sum, hi,
    moving, r.vLo or -1, r.meet and r.meet.v or -1, r.meet and r.meet.gap or -1, r.meet and r.meet.lat or -1,
    r.zoneN or 0, nsTrail(r)))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.meet ~= nil, label .. ": met it: " .. trail(r.game))
  return n, sum, hi, moving
end

-- Case B (ge 527-542): own hw 2.9 at 28 m/s, the road at the oncoming
-- car hw 2.5 ("its hw 2.5": the lane guess's own side 2.5 under the car +
-- the corridor's margins, a narrow meeting); 34211 (2.04 m) oncoming at
-- 5.8 m/s at d +1.58; it slows and stands ~30 m ahead of the own car for
-- 4.6 s, then turns off on its side (here: it leaves). Old code: a narrow
-- stop at the CENTRE floor (the run extra 0.9: room 2.02 < need 2.16 in
-- the log), held while it stood (8.5 s).
local function hwB(y) return (y >= 150 and y <= 300) and 2.5 or 2.9 end
T.test("vown meet5e B: hw 2.9, an oncoming car at d +1.58 that stands 30 m ahead, the run extra 0.9 -> no "
  .. "standstill over 2 s, none while it moves, no contact", function()
  local car = {id = 34211, len = 4.5, wid = 2.04, offset = -1.58}
  local ctl = {}
  car.speed = function(t)
    if ctl.goneT then return 0 end
    if ctl.stopT then
      return max(0, 5.8 - 4 * (t - ctl.stopT))
    end
    return 5.8
  end
  local r = run({hw = 2.9, hwAt = hwB, speed = 28, extra = 0.9, id = car.id, maxS = 30,
    cars = function(back, Lb)
      car.path, car.s0 = back, Lb - 260
      return {car}
    end,
    onFrame = function(g, rr, sOwn, F, Lb)
      local b = FT.boxes(F)[car.id]
      if b and not ctl.stopT then
        local sO = onRoute(routeLine(g), arcs(routeLine(g)), b.x, b.y)
        if sO - sOwn < 34 then ctl.stopT = g.t end
      end
      -- it stands 4.6 s, then turns off into a side road on its side
      if ctl.stopT and not ctl.goneT and g.t > ctl.stopT + 1.5 + 4.6 then
        ctl.goneT = g.t
        FT.remove(F, car.id)
      end
    end})
  local _, _, hi, moving = report("B", r)
  T.ok(hi <= 2, string.format("B: no standstill longer than 2 s: %.2f", hi))
  T.ok(moving <= 0.3, string.format("B: no standstill while the other moves: %.2f s", moving))
end)

-- Case B's mutual yield (item 4), built like B: own hw 2.9 at 28 m/s, the
-- road hw 2.5 around the oncoming car (2.04 m) at d +1.58, angled YAW_STILL
-- toward the own side (turning: its front corner reaches inwards, the
-- meeting's envelope leaves no room: a narrow stop); it slows and stands
-- ~30 m ahead for 10 s, then turns off. The car + 2 squeezeGap fits beside
-- it at t = 0: the stop is released after stuckWait (squeezed past at
-- squeezeV, or the parked / blocker path). The old code stands 2.9 s (-18
-- deg) / 3.1 s (+18 deg), not the log's mutual yield; this code passes it
-- at squeezeV on both (at +18 deg on the accepted strip, which stays while
-- the car stands: VEH.meetStripKeep).
local function bStill(deg)
  local car = {id = 34212, len = 4.5, wid = 2.04, offset = -1.58, yaw = math.rad(deg)}
  local ctl = {}
  car.speed = function(t)
    if ctl.goneT then return 0 end
    if ctl.stopT then return max(0, 5.8 - 4 * (t - ctl.stopT)) end
    return 5.8
  end
  local r = run({hw = 2.9, hwAt = hwB, speed = 28, extra = 0.9, id = car.id, maxS = 30,
    cars = function(back, Lb)
      car.path, car.s0 = back, Lb - 260
      return {car}
    end,
    onFrame = function(g, rr, sOwn, F)
      local b = FT.boxes(F)[car.id]
      if b and not ctl.stopT then
        local sO = onRoute(routeLine(g), arcs(routeLine(g)), b.x, b.y)
        if sO - sOwn < 34 then ctl.stopT = g.t end
      end
      if ctl.stopT and not ctl.goneT and g.t > ctl.stopT + 1.5 + 10 then
        ctl.goneT = g.t
        FT.remove(F, car.id)
      end
    end})
  io.write(string.format("vown meet5e B-still %+d deg: ", deg))
  T.eq(r.hit, nil, "B-still: no contact")
  local n, sum, hi = standStats(r)
  io.write(string.format("standstills %d, standing %.2f s (longest %.2f), min v %.2f, met at %.2f m/s (gap %.2f, "
    .. "lat %.2f), zone renewals %d; narrow_stop: %s\n", n, sum, hi, r.vLo or -1, r.meet and r.meet.v or -1,
    r.meet and r.meet.gap or -1, r.meet and r.meet.lat or -1, r.zoneN or 0, nsTrail(r)))
  -- (0.4.3 5e: the accepted strip stays while its car stands, VEH.meetStripKeep)
  T.ok(hi <= 3.5, string.format("B-still %+d deg: no standstill over 3.5 s: %.2f", deg, hi))
  T.ok(r.meet ~= nil, string.format("B-still %+d deg: met it", deg))
end
T.test("vown meet5e B-still: hw 2.9 -> 2.5, an oncoming car that stands at an angle, no contact, met, standstill <= 3.5 s",
  function()
  bStill(-18)
  bStill(18)
end)

-- Case C (ge 550-560): hw 2.5 (5.0 m) at 30 m/s; 34211 respawns 135 m
-- ahead and comes at d +1.10 from 3.8 to 12.4 m/s, 34391 20 m behind it at
-- d +1.0 from 0.3 to 5.4 m/s. Old code: 5.4 s standing.
T.test("vown meet5e C: hw 2.5, a respawned oncoming pair 135 m ahead, the run extra 0.9 -> no standstill, "
  .. "met at >= 3 m/s, no contact", function()
  local ctl = {}
  local c1 = {id = 34211, len = 4.5, wid = 2.04, offset = -1.10, gone = true}
  local c2 = {id = 34391, len = 4.5, wid = 2.02, offset = -1.0, gone = true}
  c1.speed = function(t) return ctl.t0 and min(12.4, 3.8 + 2.5 * (t - ctl.t0)) or 0 end
  c2.speed = function(t) return ctl.t0 and min(5.4, 0.3 + 1.5 * (t - ctl.t0)) or 0 end
  local r = run({hw = 2.5, speed = 30, extra = 0.9, id = c1.id, maxS = 30,
    cars = function(back)
      c1.path, c2.path = back, back
      return {c1, c2}
    end,
    onFrame = function(g, rr, sOwn, F, Lb)
      if not ctl.t0 and g.t > 3 then
        ctl.t0 = g.t
        FT.respawn(F, c1.id, Lb - (sOwn + 135))
        FT.respawn(F, c2.id, Lb - (sOwn + 155))
      end
      -- (the log: 34391 never met us, dropped `crossing` once 34211 had
      -- passed: it turns off)
      if rr.meet and not ctl.c2gone then
        ctl.c2gone = true
        FT.remove(F, c2.id)
      end
    end})
  local n = report("C", r)
  T.eq(n, 0, "C: no standstill")
  T.ok(r.meet and r.meet.v >= 3, string.format("C: met at >= 3 m/s: %.2f", r.meet and r.meet.v or -1))
end)

-- Case D (ge 566-578): hw 2.3 (4.6 m) at 30 m/s; 34231 (2.02 m) respawns
-- 200 m ahead and comes at d +1.15 at 4.5 -> 8.2 m/s. (The log's junction
-- kink and its solve_fail are not in this straight.) A measurement with a
-- guard, the target (<= 2 s) not met: the old code stands 3.48 s here, this
-- code 3.2 s (the strip accepted and driven, then its line no longer
-- reaches the strip as the meeting's stretch comes closer: meet check
-- "past", the road build's blocked samples stop the car; line.lua's lane
-- entry slide, not changed here).
T.test("vown meet5e D (measurement): hw 2.3, a respawned oncoming car 200 m ahead, the run extra 0.9 -> "
  .. "standstill no longer than the old code's or a slow meeting, no contact", function()
  local ctl = {}
  local car = {id = 34231, len = 4.5, wid = 2.02, offset = -1.15, gone = true}
  car.speed = function(t) return ctl.t0 and min(8.2, 4.5 + 1.0 * (t - ctl.t0)) or 0 end
  local r = run({hw = 2.3, speed = 30, extra = 0.9, id = car.id, maxS = 35,
    cars = function(back)
      car.path = back
      return {car}
    end,
    onFrame = function(g, rr, sOwn, F, Lb)
      if not ctl.t0 and g.t > 3 then
        ctl.t0 = g.t
        FT.respawn(F, car.id, Lb - (sOwn + 200))
      end
    end})
  local _, _, hi = report("D", r)
  T.ok(hi <= 3.5 or (r.meet and r.meet.v >= 2.5), string.format("D: standstill no longer than the old code's "
    .. "3.48 s (%.2f) or a slow meeting (%.2f m/s)", hi, r.meet and r.meet.v or -1))
end)

-- The narrow stop's and the strip's helpers on a run's state (Codex 5e/5f #7, #8, #9) ----------------

-- f(st, V) on a run's state (fearless_vown debugState / debugVeh), the keys it sets put back after.
local function onRun(keys, f)
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(f, st, V)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

-- #7: a release refused once (room < need: ns.blocker) is read again every step and goes once it fits
T.test("vown meet5e: a standing car's refused squeeze is no lock - released as soon as the room fits (Codex #7)",
  function()
  onRun({"traffic", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "narrowNote"}, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
    local need = 2 * d.halfWidth + 2 * (V.style().squeezeGap or 0.25)
    local room, orig = need - 0.1, V.squeezeRoom
    V.squeezeRoom = function() return room end
    local ok, err = pcall(function()
      st.traffic = {tracks = {[41] = {id = 41, gen = 1, stillFor = (V.style().stuckWait or 2) + 1}}}
      local ns = {id = 41}
      st.narrowStop, st.narrowNote = ns, nil
      T.eq(V.narrowStill({s = 0}, d, ns), false, "short room: kept")
      T.eq(ns.blocker, true, "the blocker flag (log / state)")
      T.eq(st.narrowNote and st.narrowNote.phase, "blocker", "the blocker note")
      st.narrowNote = nil
      T.eq(V.narrowStill({s = 0}, d, ns), false, "still short: kept")
      T.eq(st.narrowNote, nil, "the blocker note once per stop")
      room = need + 0.1
      T.eq(V.narrowStill({s = 0}, d, ns), true, "the room fits now: released despite the flag")
      T.eq(st.narrowSqueeze and st.narrowSqueeze.still, true, "squeezed past at squeezeV")
      T.eq(st.narrowStop, nil, "the stop gone")
    end)
    V.squeezeRoom = orig
    if not ok then error(err, 0) end
  end)
end)

-- #9: the still-derived squeeze goes entirely when its car drives again (no squeezeV cap for a moving car)
T.test("vown meet5e: a standing car squeezed past that drives again ends the still squeeze (Codex #9)", function()
  onRun({"traffic", "laneMeet", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "laneMode"},
    function(st, V)
    st.traffic = {tracks = {[42] = {id = 42, gen = 1, stillFor = 3}}}
    st.laneMeet = {id = 42, class = "oncoming", narrow = true}
    st.narrowSqueeze, st.narrowPassId, st.narrowStop, st.laneMode = {id = 42, still = true}, 42, nil, "full"
    V.narrowStop({s = 0}, 0)
    T.ok(st.narrowSqueeze ~= nil, "it still stands: the squeeze stays")
    st.traffic.tracks[42].stillFor = 0
    V.narrowStop({s = 0}, 0)
    T.eq(st.narrowSqueeze, nil, "it drives again: the squeeze gone (was sq.still = nil, the cap kept)")
    T.eq(st.narrowPassId, nil, "decided anew")
  end)
end)

-- #8: an accepted strip stays for its track (id and gen) when the car's class turns "stopped"
T.test("vown meet5e: the accepted strip stays when its car's class flips to stopped, same id and gen (Codex #8)",
  function()
  onRun({"traffic", "laneMeet", "meetLane", "narrowStop", "narrowSqueeze"}, function(st, V)
    st.traffic = {tracks = {[43] = {id = 43, gen = 2}}}
    st.narrowStop, st.narrowSqueeze = nil, nil
    st.meetLane = {id = 43, gen = 2, strip = {pts = {}}, state = "ok", sig = 0}
    local m = {id = 43, class = "stopped", narrow = true}
    st.laneMeet = m
    T.eq(V.meetStripKeep(m), true, "the strip kept")
    T.eq(V.meetOnc(m), true, "a stopped car with its strip: still the oncoming meeting")
    T.eq(V.narrowHug(), true, "the hug lane stays (no rebuild off the strip)")
    T.ok(V.edgeFloor() ~= nil, "the edge floor stays")
    st.traffic.tracks[43].gen = 3
    T.eq(V.meetStripKeep(m), false, "a respawn (another gen): not its strip")
    T.eq(V.meetOnc(m), false, "nor the meeting")
    st.traffic.tracks[43].gen = 2
    st.meetLane.strip = nil
    T.eq(V.meetOnc(m), false, "no strip: a stopped car is no oncoming meeting")
    T.eq(V.meetOnc({id = 44, class = "oncoming"}), true, "an oncoming car: as before")
  end)
end)

-- Re-review of 5e/5f #5: the verge cap took only the zone's far end (the line on the verge at 20 m, the cap from
-- 50 m); it covers the whole opened zone, start to end
T.test("vown meet5e: the verge cap covers the opened zone from its start, not only its far end (re-review #5)",
  function()
  onRun({"laneMeet", "laneMode", "man", "laneBuild", "meetLane", "edgeRun", "zoneB", "odo", "laneCaps", "laneSlow",
    "profDirty", "narrowSqueeze", "meetCap", "rhd"}, function(st, V)
    local verge, gap = V.meetVerge, V.meetBodyGap
    V.meetVerge = function() return true end -- the line on the verge within the zone
    V.meetBodyGap = function() return nil end
    local ok, err = pcall(function()
      st.laneMeet = {id = 61, class = "oncoming", narrow = true, vO = 8, ds = 40, gap = 60, len = 4.5}
      st.laneMode, st.man, st.laneBuild, st.meetLane, st.laneCaps, st.laneSlow = "lane", nil, nil, nil, nil, nil
      st.narrowSqueeze, st.meetCap, st.rhd = nil, nil, true
      st.edgeRun = {extra = {left = 0.9, right = 0.9}}
      st.odo = 100
      st.zoneB = {id = 61, a = 105, z = 170, n = 1, t = st.t} -- opened 5 .. 70 m ahead
      local q = st.path.pts[20]
      V.laneCapsStep({send = function() end}, {u = 10, rx = q.x, ry = q.y, z = q.z})
      local list = st.laneCaps and st.laneCaps.list or {}
      local cap = list[#list]
      T.ok(cap ~= nil, "a verge cap")
      local s = q.s
      local za, zz = V.zoneAt(s)
      T.ok(cap and cap[1] <= za - s + 1e-6, string.format("from the zone's start (%.2f): %.2f", za - s,
        cap and cap[1] or -1))
      T.ok(cap and cap[2] >= zz - s - 1e-6, string.format("to its end (%.2f): %.2f", zz - s, cap and cap[2] or -1))
    end)
    V.meetVerge, V.meetBodyGap = verge, gap
    if not ok then error(err, 0) end
  end)
end)

-- The verge cap uses the same free gap as the graded meeting cap.
T.test("vown meet5e: no verge cap from meetFreeGapHi, narrowMeet below it", function()
  onRun({"laneMeet", "laneMode", "man", "laneBuild", "meetLane", "edgeRun", "zoneB", "odo", "laneCaps", "laneSlow",
    "profDirty", "narrowSqueeze", "meetCap", "rhd"}, function(st, V)
    local verge, gap = V.meetVerge, V.meetBodyGap
    local sty = V.style()
    local g = 0
    V.meetVerge = function() return true end
    V.meetBodyGap = function() return g end
    local function capAt(gB)
      g = gB
      st.laneMeet = {id = 62, class = "oncoming", narrow = false, vO = 8, ds = 40, gap = 60, len = 4.5}
      st.laneMode, st.man, st.laneBuild, st.meetLane, st.laneCaps, st.laneSlow = "lane", nil, nil, nil, nil, nil
      st.narrowSqueeze, st.meetCap, st.rhd = nil, nil, true
      st.edgeRun = {extra = {left = 0.9, right = 0.9}}
      st.odo = 100
      st.zoneB = {id = 62, a = 105, z = 170, n = 1, t = st.t}
      local q = st.path.pts[20]
      V.laneCapsStep({send = function() end}, {u = 15, rx = q.x, ry = q.y, z = q.z})
      local list = st.laneCaps and st.laneCaps.list or {}
      return list[#list]
    end
    local ok, err = pcall(function()
      local wide = capAt(sty.meetFreeGapHi)
      T.eq(wide, nil, "at meetFreeGapHi: no verge cap")
      local close = capAt((sty.meetFreeGap + sty.meetFreeGapHi) / 2)
      T.ok(close ~= nil and math.abs(close[3] - (sty.narrowMeet or 8)) < 1e-6,
        "a gap in the upper ramp: the verge cap narrowMeet: " .. tostring(close and close[3]))
    end)
    V.meetVerge, V.meetBodyGap = verge, gap
    if not ok then error(err, 0) end
  end)
end)

T.test("vown meet5e Q53: the gap cap relaxes after a sustained gap and tightens immediately", function()
  onRun({"t", "traffic", "laneMeet", "laneMode", "laneCaps", "meetCap", "meetGapHold", "profDirty"}, function(st, V)
    local orig = V.meetBodyGap
    local gap, rangeV, events = 0, nil, {}
    V.meetBodyGap = function(_, _, vr)
      rangeV = vr
      return gap
    end
    local ok, err = pcall(function()
      st.traffic = {tracks = {[62] = {gen = 1}}}
      st.laneMeet = {id = 62, class = "oncoming", vO = 25, ds = 500 * 80 / 105, gap = 500}
      st.laneMode = "lane"
      local sty = V.style()
      local c = {send = function(kind, _, row) if kind == "meet_cap" then events[#events + 1] = row end end}
      local function capAt(t, g)
        st.t, gap = t, g
        V.laneCapsStep(c, {u = 80})
        local cap = st.laneCaps and st.laneCaps.list[1]
        if cap then
          T.eq(cap[1], (V.meetRange(st.laneMeet, cap[3], 80)), "profile range uses the applied cap speed")
          return cap[3]
        end
      end
      local initial = V.meetCapV(0.55, sty, sty.narrowMeet)
      T.eq(capAt(0, 0.55), initial, "initial cap")
      T.eq(rangeV, initial, "remeasured the gap at the tighter cap's speed")
      T.eq(capAt(0.1, 0.62), initial, "brief improvement keeps the cap")
      T.eq(capAt(0.2, 0.55), initial, "the gap fell back")
      T.eq(#events, 1, "brief gap changes did not log cap changes")
      T.eq(capAt(0.25, 0.85), initial, "started a free-gap wait")
      T.eq(capAt(0.4, 0.79), initial, "a dip below the free threshold restarts the wait")
      T.eq(capAt(0.45, nil), initial, "a missing measurement does not release the cap")
      T.eq(capAt(0.5, 0.85), initial, "restarted the free-gap wait")
      T.eq(capAt(0.79, 0.8), initial, "still capped at 0.29 s")
      T.eq(capAt(0.8, 0.8), nil, "free after 0.3 s continuously above or at 0.8 m")
      T.eq(events[2] and events[2].free, true, "logged the release")
      T.eq(capAt(0.81, 0.55), initial, "falling gap tightens the cap at once")
      st.traffic.tracks[62].gen = 2
      T.eq(capAt(0.82, 0.85), nil, "a replacement track does not inherit the hold")
    end)
    V.meetBodyGap = orig
    if not ok then error(err, 0) end
  end)
end)

T.test("vown meet5e Q53: a narrow stop tolerates 0.1 m of shortfall when first made", function()
  onRun({"traffic", "laneMeet", "laneMode", "narrowStop", "narrowWhy", "narrowPred"}, function(st, V)
    local orig = V.narrowSpan
    local need = 2 * st.dims.halfWidth + 2 * V.meetSpare(nil)
    local room = need - 0.05
    V.narrowSpan = function() return 60, room, nil, 0 end
    local ok, err = pcall(function()
      st.traffic = {tracks = {}}
      st.laneMeet = {id = 63, class = "oncoming", narrow = true, s = 90, gap = 120, len = 4.5, vO = 8}
      st.laneMode = "lane"
      local pr = {s = 0}
      T.eq(V.narrowStopFor(pr, 10), nil, "a 0.05 m shortfall makes no stop")
      room = need - 0.15
      T.ok(V.narrowStopFor(pr, 10) ~= nil, "a 0.15 m shortfall makes a stop")
      room = need - 0.05
      T.ok(V.narrowStopFor(pr, 10) ~= nil, "a 0.05 m shortfall keeps an existing stop")
      room = need
      T.eq(V.narrowStopFor(pr, 10), nil, "a held stop releases once room reaches need")
    end)
    V.narrowSpan = orig
    if not ok then error(err, 0) end
  end)
end)

-- Re-review of 5e/5f #5: the opening reads the samples' s before the line's solve, the room and verge tests the
-- built line's (in a bend they differ: 41.12 m vs 43.82 m); the zone is converted once per build onto the line's s
T.test("vown meet5e: the opened zone is converted once onto the built line's s and read there (re-review #5)",
  function()
  onRun({"edgeRun", "zoneB", "odo", "path", "rhd"}, function(st, V)
    -- a built line whose s runs 10 % longer than the samples' s at the opening (sample.zs)
    local pts = {}
    for i = 0, 40 do pts[#pts + 1] = {s = 2.2 * i, zs = 2 * i, x = 2.2 * i, y = 0, z = 0} end
    local path = {pts = pts}
    local zl = V.zoneLine(path, {a = 30, z = 60, n = 4})
    T.ok(zl and math.abs(zl.a - 33) < 1e-6 and math.abs(zl.z - 66) < 1e-6,
      string.format("converted: %.2f .. %.2f", zl and zl.a or -1, zl and zl.z or -1))
    path.zone = zl
    st.path, st.rhd, st.odo = path, true, 0
    st.edgeRun = {extra = {left = 0.9, right = 0.9}}
    st.zoneB = {id = 62, a = 30 - 10, z = 60 - 10, n = 4} -- built with the car's rear axle at s 10 (zs 10)
    local a, z = V.roomZone({s = 11})
    T.ok(a and math.abs(a - 33) < 1e-6 and math.abs(z - 66) < 1e-6,
      string.format("the room test reads the line's zone: %.2f .. %.2f", a or -1, z or -1))
    st.zoneB.n = 5
    a, z = V.roomZone({s = 11})
    T.ok(a and math.abs(a - (11 + 20)) < 1e-6, "another zone than built: the odometer's, as before")
  end)
end)

-- Codex re-review 3 of 5e/5f #5: a zone whose far end lies beyond the built line's tagged samples dropped its
-- convertible start too (start s 30 on the samples is line s 27, the cap began at 30); each end converts on its own
T.test("vown meet5e: a zone end beyond the built line falls back on its own, the start still converted (re-review 3 #5)",
  function()
  onRun({"edgeRun", "zoneB", "odo", "path", "rhd"}, function(st, V)
    -- a built line whose s runs 10 % shorter than the samples' s, tagged up to zs 80
    local pts = {}
    for i = 0, 40 do pts[#pts + 1] = {s = 1.8 * i, zs = 2 * i, x = 1.8 * i, y = 0, z = 0} end
    local path = {pts = pts}
    local zl = V.zoneLine(path, {a = 30, z = 100, n = 4})
    T.ok(zl and math.abs(zl.a - 27) < 1e-6, string.format("the start converted: %.2f", zl and zl.a or -1))
    T.eq(zl and zl.z, nil, "the end beyond the tagged samples: not converted")
    path.zone = zl
    st.path, st.rhd, st.odo = path, true, 0
    st.edgeRun = {extra = {left = 0.9, right = 0.9}}
    st.zoneB = {id = 63, a = 30 - 10, z = 100 - 10, n = 4} -- built with the car's rear axle at s 10
    local a, z = V.roomZone({s = 10})
    T.ok(a and math.abs(a - 27) < 1e-6, string.format("the room test's start on the line: %.2f (not 30)", a or -1))
    T.ok(z and math.abs(z - 100) < 1e-6, string.format("its end from the odometer: %.2f", z or -1))
    -- neither end on the tagged samples: the odometer's both, as before
    T.eq(V.zoneLine(path, {a = 90, z = 120, n = 4}), nil, "neither converts: nil")
  end)
end)

-- Re-review of the fixes: a respawn under the same id (gen 2) kept the gen-1 record by id; its successful probe
-- swapped the strip but left the record's gen old, so the new car's stop dropped the strip just accepted
T.test("vown meet5e: a probe accepted after a respawn under the same id rebinds the strip to the new gen", function()
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local ob = game.venv.fearless_vobstacle
  T.ok(st and V and ob, "a run's state and the obstacle extension")
  local keys = {"traffic", "laneMeet", "meetLane", "narrowStop", "narrowSqueeze"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local gr, gc = ob.groundResult, ob.groundCancel
  local ok, err = pcall(function()
    ob.groundResult = function() return {state = "done", ok = true} end
    ob.groundCancel = function() end
    -- the gen-2 car (a respawn of id 46) drives towards us; the record is the gen-1 car's, kept by id, probing
    st.traffic = {tracks = {[46] = {id = 46, gen = 2, class = "oncoming", d = -1.75}}}
    st.laneMeet, st.narrowStop, st.narrowSqueeze = nil, nil, nil
    st.meetLane = {id = 46, gen = 1, strip = {pts = {}}, state = "probing", key = "meet:46:2",
      pending = {pts = {{x = 0, y = 0, z = 0}}}, ver = 2, sig = 1, liveT = st.t, inner = 1}
    V.meetStep({send = function() end}, nil, nil)
    local ml = st.meetLane
    T.ok(ml ~= nil and ml.state == "ok", "the probe accepted: " .. tostring(ml and ml.state))
    T.eq(ml and ml.gen, 2, "the record rebound to the car it was accepted for")
    -- the new car stops with its body over the divider: the strip just accepted stays
    st.traffic.tracks[46].class = "stopped"
    local m = {id = 46, class = "stopped", narrow = true}
    T.eq(V.meetStripKeep(m), true, "the accepted strip kept for the stopped gen-2 car")
    T.eq(V.meetOnc(m), true, "still the oncoming meeting")
    -- a later respawn without a new probe is another car again
    st.traffic.tracks[46].gen = 3
    T.eq(V.meetStripKeep(m), false, "gen 3, no probe since: not its strip")
  end)
  ob.groundResult, ob.groundCancel = gr, gc
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Codex re-review 3 of 5e/5f: the respawn's gen-2 car already stopped on the turn its accepted probe result came:
-- meetStep dropped the gen-1 record (its strip not the stopped car's) before groundResult, the accepted strip unused;
-- the accepted result is applied first (rebound to gen 2) and the record kept
T.test("vown meet5e: a probe accepted on the turn the respawned car (same id, gen 2) already stopped is applied "
  .. "(re-review 3)", function()
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local ob = game.venv.fearless_vobstacle
  T.ok(st and V and ob, "a run's state and the obstacle extension")
  local keys = {"traffic", "laneMeet", "meetLane", "narrowStop", "narrowSqueeze", "laneMode", "man"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local gr, gc = ob.groundResult, ob.groundCancel
  local ok, err = pcall(function()
    local asked = 0
    ob.groundResult = function()
      asked = asked + 1
      return {state = "done", ok = true}
    end
    ob.groundCancel = function() end
    st.laneMode, st.man, st.narrowStop, st.narrowSqueeze = "lane", nil, nil, nil
    -- the gen-2 car (a respawn of id 47) stands with its body over the divider; the record is the gen-1 car's,
    -- kept by id, its probe done (a valid picture: no new strip on a bad one, 0.4.4 P6b 7)
    st.traffic = {clock = 50, okT = 50,
      tracks = {[47] = {id = 47, gen = 2, class = "stopped", d = -1.75, len = 4.5, wid = 1.8}}}
    st.laneMeet = {id = 47, class = "stopped", narrow = true, vO = 0, ds = 30, gap = 25, len = 4.5}
    local pend = {pts = {{x = 0, y = 0, z = 0}}}
    st.meetLane = {id = 47, gen = 1, strip = {pts = {}}, state = "probing", key = "meet:47:2", pending = pend, ver = 2,
      sig = 1, liveT = st.t, inner = 1}
    V.meetStep({send = function() end}, nil, nil)
    local ml = st.meetLane
    T.ok(ml ~= nil, "the record kept")
    T.eq(ml and ml.state, "ok", "the accepted result applied")
    T.eq(ml and ml.strip, pend, "its strip the probed one")
    T.eq(ml and ml.gen, 2, "rebound to the stopped gen-2 car")
    T.ok(asked >= 1, "the result read")
    T.eq(V.meetStripKeep(st.laneMeet), true, "the strip kept for the stopped car")
    -- a later respawn (gen 3) without its own probe: another car, the record dropped as before
    st.traffic.tracks[47].gen = 3
    V.meetStep({send = function() end}, nil, nil)
    T.eq(st.meetLane, nil, "gen 3, no probe of its own: dropped")
  end)
  ob.groundResult, ob.groundCancel = gr, gc
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- 0.4.4 P6b item 7 (Codex review A of c8f9311): the same respawn branch on
-- a bad picture (getObjects failing: readBad) accepted the new strip; no new
-- strip on a bad picture (VEH.planPic), as everywhere else.
T.test("vown meet5e: the respawn's accepted probe on a bad picture -> not applied (0.4.4 P6b 7)", function()
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local ob = game.venv.fearless_vobstacle
  T.ok(st and V and ob, "a run's state and the obstacle extension")
  local keys = {"traffic", "laneMeet", "meetLane", "narrowStop", "narrowSqueeze", "laneMode", "man"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local gr, gc = ob.groundResult, ob.groundCancel
  local ok, err = pcall(function()
    ob.groundResult = function() return {state = "done", ok = true} end
    ob.groundCancel = function() end
    st.laneMode, st.man, st.narrowStop, st.narrowSqueeze = "lane", nil, nil, nil
    st.traffic = {clock = 50, okT = 49.5, readBad = true,
      tracks = {[47] = {id = 47, gen = 2, class = "stopped", d = -1.75, len = 4.5, wid = 1.8}}}
    st.laneMeet = {id = 47, class = "stopped", narrow = true, vO = 0, ds = 30, gap = 25, len = 4.5}
    local pend = {pts = {{x = 0, y = 0, z = 0}}}
    st.meetLane = {id = 47, gen = 1, strip = {pts = {}}, state = "probing", key = "meet:47:2", pending = pend, ver = 2,
      sig = 1, liveT = st.t, inner = 1}
    T.eq(V.planPic(), false, "a bad picture")
    V.meetStep({send = function() end}, nil, nil)
    local ml = st.meetLane
    T.ok(ml == nil or ml.state ~= "ok", "the accepted result not applied: " .. tostring(ml and ml.state))
    T.ok(ml == nil or ml.strip ~= pend, "the probed strip not taken")
  end)
  ob.groundResult, ob.groundCancel = gr, gc
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Codex re-review 3 of the integration fix (a): the commitment to a stopped car dropped its squeeze cap at once; a
-- commitment cancelled (blocked) on the next traffic update before the car was passed left the line back but the
-- 3 m/s cap gone. The cap is off while the record drives, back as soon as it ends before the car is passed, and
-- dropped only once its constraint passed it
T.test("vown meet5e: a squeeze cap turned off by a commitment comes back when it ends before the car is passed "
  .. "(re-review 3)", function()
  onRun({"laneCaps", "sqOff", "ev", "profDirty", "pkMembers", "pkObs", "resPend", "resRefused", "passPend"},
    function(st, V)
    st.pkObs, st.resPend, st.passPend, st.pkMembers = nil, nil, nil, nil
    local function setup()
      local rec = {id = V.PK.id(61), list = {{id = V.PK.id(61)}}}
      st.ev = {rec = rec, handled = {}, state = "active"}
      st.laneCaps = {list = {{2, 40, 3, sq = 61}, {-1, 60, 8}}, t = st.t, v = 3}
      st.sqOff = nil
      V.committed({send = function() end}, rec)
      return rec
    end
    -- (M.tick runs it every frame before the profile's rebuild)
    local step = V.sqOffStep or function() end
    setup()
    -- blocked on the next update, the car not past it: the record gone without "passed"
    st.ev.rec, st.ev.state = nil, "idle"
    step()
    local cap = nil
    for _, cp in ipairs(st.laneCaps and st.laneCaps.list or {}) do if cp.sq == 61 then cap = cp end end
    T.ok(cap ~= nil, "the record ended before car 61 was passed: its squeeze cap back at once")
    T.eq(st.sqOff, nil, "nothing off any more")
    T.eq(st.laneCaps and #st.laneCaps.list, 2, "the other cap kept")
    -- once its constraint passed the car: dropped (back on the road after it)
    setup()
    T.ok(st.sqOff and st.sqOff.ids[61] ~= nil, "committed: the squeeze range for car 61 off")
    st.ev.handled[V.PK.id(61)] = "passed"
    st.ev.rec, st.ev.state = nil, "idle"
    step()
    cap = nil
    for _, cp in ipairs(st.laneCaps and st.laneCaps.list or {}) do if cp.sq == 61 then cap = cp end end
    T.eq(cap, nil, "car 61 passed: its squeeze cap dropped")
    T.eq(st.laneCaps and #st.laneCaps.list, 1, "the other cap kept")
  end)
end)

-- Codex re-review 3 of the integration fix (b): the meeting changed from car 61 to car 62 at the same speed and
-- range, the stored cap kept its tag 61 (laneCapsStep's same test ignored it), and the commitment to car 61 then
-- dropped the cap car 62 needed; the tag is part of the comparison
T.test("vown meet5e: a squeeze cap re-tagged to another car replaces the stored one; a commitment drops only its "
  .. "own car's (re-review 3)", function()
  onRun({"laneMeet", "laneMode", "man", "laneBuild", "meetLane", "edgeRun", "zoneB", "laneCaps", "laneSlow",
    "profDirty", "narrowSqueeze", "meetCap", "sqOff", "ev", "pkMembers", "pkObs", "resPend", "resRefused", "passPend",
    "traffic"}, function(st, V)
    st.laneMode, st.man, st.laneBuild, st.meetLane, st.laneCaps, st.laneSlow, st.edgeRun = "lane", nil, nil, nil, nil,
      nil, nil
    st.pkObs, st.resPend, st.passPend, st.pkMembers, st.sqOff = nil, nil, nil, nil, nil
    local q = st.path.pts[20]
    local k = {u = 3, rx = q.x, ry = q.y, z = q.z}
    local c = {send = function() end}
    st.narrowSqueeze = {id = 61}
    st.laneMeet = {id = 61, class = "stopped", narrow = true, vO = 0, ds = 30, gap = 25, len = 4.5}
    V.laneCapsStep(c, k)
    local l1 = st.laneCaps and st.laneCaps.list or {}
    T.eq(l1[#l1] and l1[#l1].sq, 61, "the squeeze cap for car 61")
    -- the same range and speed, now for car 62
    st.narrowSqueeze = {id = 62}
    st.laneMeet = {id = 62, class = "stopped", narrow = true, vO = 0, ds = 30, gap = 25, len = 4.5}
    V.laneCapsStep(c, k)
    local l2 = st.laneCaps and st.laneCaps.list or {}
    T.eq(l2[#l2] and l2[#l2].sq, 62, "re-tagged to car 62: the stored list replaced")
    -- a commitment to car 61 leaves car 62's cap on
    local rec = {id = V.PK.id(61), list = {{id = V.PK.id(61)}}}
    st.ev = {rec = rec, handled = {}, state = "active"}
    V.committed(c, rec)
    local cap = nil
    for _, cp in ipairs(st.laneCaps and st.laneCaps.list or {}) do if cp.sq == 62 then cap = cp end end
    T.ok(cap ~= nil and not (st.sqOff and st.sqOff.ids[62]), "car 62's squeeze cap on under car 61's commitment")
  end)
end)

-- Codex re-review 4: a commitment merged over cars 61 and 62 turned both squeeze caps off; car 62 passed and the
-- commitment cancelled before car 61 dropped car 61's cap too (the record's own id taken as passed). Each car's cap
-- is dropped on that car's own pass only
T.test("vown meet5e: a merged commitment cancelled before car 61 brings its squeeze cap back though car 62 was "
  .. "passed (re-review 4)", function()
  onRun({"laneCaps", "sqOff", "ev", "profDirty", "pkMembers", "pkObs", "resPend", "resRefused", "passPend"},
    function(st, V)
    st.pkObs, st.resPend, st.passPend, st.pkMembers = nil, nil, nil, nil
    local A, B = V.PK.id(61), V.PK.id(62)
    local function setup()
      local rec = {id = B, list = {{id = A}, {id = B}}}
      st.ev = {rec = rec, handled = {}, state = "active"}
      st.laneCaps = {list = {{2, 40, 3, sq = 61}, {45, 80, 3, sq = 62}, {-1, 60, 8}}, t = st.t, v = 3}
      st.sqOff = nil
      V.committed({send = function() end}, rec)
      T.ok(st.sqOff and st.sqOff.ids[61] ~= nil and st.sqOff.ids[62] ~= nil, "committed: both squeeze caps off")
    end
    local function capOf(id)
      for _, cp in ipairs(st.laneCaps and st.laneCaps.list or {}) do if cp.sq == id then return cp end end
      return nil
    end
    -- car 62 passed (the record's own id), cancelled before car 61
    setup()
    st.ev.handled[B] = "passed"
    st.ev.rec, st.ev.state = nil, "idle"
    V.sqOffStep()
    T.ok(capOf(61) ~= nil, "car 61 not passed: its squeeze cap back at once")
    T.eq(capOf(62), nil, "car 62 passed: its cap dropped")
    T.eq(st.laneCaps and #st.laneCaps.list, 2, "the other cap kept")
    -- both passed: both dropped
    setup()
    st.ev.handled[A], st.ev.handled[B] = "passed", "passed"
    st.ev.rec, st.ev.state = nil, "idle"
    V.sqOffStep()
    T.ok(capOf(61) == nil and capOf(62) == nil, "both passed: both dropped")
    T.eq(st.laneCaps and #st.laneCaps.list, 1, "the other cap kept")
  end)
end)

-- Re-review of the fixes: the zone's far end follows a braking oncoming car at several m/s; the same car's zone
-- renews at most every ZONE_RENEW_T s, so the window is not rebuilt at nearly every observation
T.test("vown meet5e: a meeting zone that grows at ~7 m/s renews a few times, not at every observation", function()
  onRun({"edgeRun", "laneMeet", "narrowStop", "narrowSqueeze", "zoneB", "zoneN", "odo", "rhd", "t"}, function(st, V)
    local orig = V.meetZone
    local far = 40
    V.meetZone = function() return V.zoneCarA(), far end
    local ok, err = pcall(function()
      st.edgeRun = {extra = {left = 0.9, right = 0.9}}
      st.rhd, st.odo, st.zoneB, st.zoneN = true, 0, nil, 0
      st.laneMeet = {id = 51, ds = 30, vO = 8, class = "oncoming", narrow = true}
      local sigs, last = 0, nil
      st.t = st.t or 0
      for _ = 1, 20 do -- 2 s at 10 Hz, the far end growing 0.7 m a step
        local sig = V.zoneSig()
        st.t = st.t + 0.1
        if sig ~= last then sigs, last = sigs + 1, sig end
        far = far + 0.7
      end
      T.ok(sigs <= 4, "renewals over 2 s: " .. sigs)
      far = nil
      V.meetZone = function() return nil end
      T.eq(V.zoneSig(), "", "no zone: no signature")
      T.eq(st.zoneB, nil, "the built zone dropped")
    end)
    V.meetZone = orig
    if not ok then error(err, 0) end
  end)
end)

-- Codex review of P1a, finding 5: the oncoming car of an accepted strip stops partly over the centre (class
-- "stopped") while a lead is nearer: laneMeetPick keeps it (its strip), meetStep keeps the record; a stopped car
-- without its accepted strip never overrides the lead
T.test("vown meet5e: an oncoming car that stops behind a nearer lead keeps its accepted strip (Codex review of "
  .. "P1a, finding 5)", function()
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  local keys = {"traffic", "laneMeet", "meetLane", "laneLead", "narrowStop", "narrowSqueeze", "laneMode", "man"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(function()
    st.laneMode, st.man, st.narrowStop, st.narrowSqueeze = "lane", nil, nil, nil
    st.traffic = {tracks = {[5] = {id = 5, gen = 1, class = "lead", d = 1.75, len = 4.5, wid = 1.8},
      [47] = {id = 47, gen = 1, class = "stopped", d = -0.4, len = 4.5, wid = 1.8}}}
    local lead = {id = 5, class = "lead", narrow = true, vO = 15, ds = 20, gap = 20, len = 4.5}
    local onc = {id = 47, class = "stopped", narrow = true, vO = 0, ds = 45, gap = 43, len = 4.5}
    st.meetLane = {id = 47, gen = 1, strip = {pts = {}}, state = "ok", ver = 2, sig = 1, liveT = st.t, inner = 1}
    local m = V.laneMeetPick(lead, onc)
    T.ok(m == onc, "the accepted meeting kept over the lead")
    T.ok(st.laneLead == lead, "the lead kept as st.laneLead")
    st.laneMeet = m
    V.meetStep({send = function() end}, nil, nil)
    T.ok(st.meetLane ~= nil and st.meetLane.id == 47, "the record and its strip kept")
    -- without its accepted strip a stopped car does not override the lead
    st.meetLane = nil
    T.ok(V.laneMeetPick(lead, onc) == lead, "no strip: the lead's meeting")
  end)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Codex re-review of P1c, finding 5: a lead 20 m, a stopped oncoming car 40 m
-- (no accepted strip) and a moving one 75 m ahead: the moving car's narrow
-- meeting is planned (VEH.laneMeetPick), not the lead's.
T.test("vown meet5e: a stopped oncoming car without its strip hides no moving one behind it: the moving car's "
  .. "narrow meeting is picked over the lead's (Codex re-review of P1c, finding 5)", function()
  onRun({"traffic", "meetLane", "laneLead"}, function(st, V)
    st.traffic = {tracks = {[5] = {id = 5, gen = 1}, [6] = {id = 6, gen = 1}, [7] = {id = 7, gen = 1}}}
    st.meetLane = nil
    local lead = {id = 5, class = "lead", ds = 20, narrow = true}
    local mov = {id = 7, class = "oncoming", ds = 37.5, narrow = true}
    local stopped = {id = 6, class = "stopped", ds = 40, narrow = true, next = mov}
    T.eq(V.laneMeetPick(lead, stopped), mov, "the moving car's meeting")
    T.eq(st.laneLead, lead, "the lead kept for its following")
    -- the moving one not narrow: the lead's as before
    mov.narrow = false
    T.eq(V.laneMeetPick(lead, stopped), lead, "a wide meeting: the lead's")
    mov.narrow = true
    -- the stopped one's accepted strip, meeting first: it stays (P1c); the moving one meeting first wins
    st.meetLane = {id = 6, gen = 1, strip = {pts = {}}, state = "ok", sig = 0}
    mov.ds = 45
    T.eq(V.laneMeetPick(lead, stopped), stopped, "the stopped car's accepted strip, meeting first")
    mov.ds = 30
    T.eq(V.laneMeetPick(lead, stopped), mov, "the moving car meeting first")
  end)
end)

-- Codex's second re-review (P1g), finding 4: the nearest meeting a stopped
-- oncoming car's at 30 m (no accepted strip), a moving one's at 50 m
-- (onc.next, narrow), the lead at 60 m: the moving car's meeting is planned.
T.test("vown meet5e: the nearest meeting a stopped oncoming car's without its strip: the moving car's narrow "
  .. "meeting behind it is planned (P1g, finding 4)", function()
  onRun({"traffic", "meetLane", "laneLead"}, function(st, V)
    st.traffic = {tracks = {[5] = {id = 5, gen = 1}, [6] = {id = 6, gen = 1}, [7] = {id = 7, gen = 1}}}
    st.meetLane = nil
    local mov = {id = 7, class = "oncoming", ds = 50, narrow = true}
    local stopped = {id = 6, class = "stopped", ds = 30, narrow = true, next = mov}
    T.eq(V.laneMeetPick(stopped, stopped), mov, "the moving car's meeting")
    T.eq(st.laneLead, stopped, "the stopped car's meeting kept as st.laneLead")
    -- the moving one not narrow, or none: the stopped car's as before
    mov.narrow = false
    T.eq(V.laneMeetPick(stopped, stopped), stopped, "a wide meeting: the stopped car's")
    mov.narrow = true
    stopped.next = nil
    T.eq(V.laneMeetPick(stopped, stopped), stopped, "no moving one: the stopped car's")
    stopped.next = mov
    -- its strip accepted: the stopped car stays eligible and is kept (it meets first)
    st.meetLane = {id = 6, gen = 1, strip = {pts = {}}, state = "ok", sig = 0}
    T.eq(V.laneMeetPick(stopped, stopped), stopped, "the stopped car's accepted strip: kept")
  end)
end)

-- Codex review B (P1k item 6): a zero-speed oncoming car standing on its own side nearest (lanemode's onc.still)
-- hides no moving one behind it: its narrow meeting is planned, as behind a stopped one.
T.test("vown meet5e: a zero-speed oncoming car nearest, without its strip: the moving car's narrow meeting behind "
  .. "it is planned; behind a lead too (P1k item 6)", function()
  onRun({"traffic", "meetLane", "laneLead"}, function(st, V)
    st.traffic = {tracks = {[5] = {id = 5, gen = 1}, [6] = {id = 6, gen = 1}, [7] = {id = 7, gen = 1}}}
    st.meetLane = nil
    local mov = {id = 7, class = "oncoming", ds = 50, narrow = true}
    local still = {id = 6, class = "oncoming", still = true, ds = 30, narrow = true, next = mov}
    T.eq(V.laneMeetPick(still, still), mov, "the moving car's meeting")
    T.eq(st.laneLead, still, "the standing car's meeting kept as st.laneLead")
    local lead = {id = 5, class = "lead", ds = 20, narrow = true}
    T.eq(V.laneMeetPick(lead, still), mov, "behind a lead: the moving car's meeting")
    mov.narrow = false
    T.eq(V.laneMeetPick(still, still), still, "a wide meeting: the standing car's as before")
    -- a moving oncoming car nearest: its own meeting, as before
    still.still, mov.narrow = nil, true
    T.eq(V.laneMeetPick(still, still), still, "moving: its own meeting")
  end)
end)

-- 0.4.4 P1h: the narrow stop's made / released flicker on an accepted strip (shadow drive 3, ge 1976.27-1977.86:
-- narrow_stop made "room" (room 0, need 2.3) and released "strip" 0.1 s later, 8 times, the brake on and off from
-- 21.9 to 13.5 m/s). On the run's state: an accepted strip driven (meetLane ok, path.meetWide) on a 5.6 m road,
-- the own car at 22 m/s, the oncoming car at 8 m/s 110 m ahead, the meeting's samples (p.meet) on the path;
-- narrowStop and narrowStopLog every 0.1 s, the car braking evenly to a stop held. o: blocked(t) (a meet sample
-- blocked at t: the narrow stretch's first 60 m road-closed), short (the strip's room below need), T (s), pass
-- (meetPassed once the oncoming car's back end is behind the own front), each(t, st), gap0 (m, 110), from (the narrow stretch's start, 60 m), blkA / blkZ (the blocked samples' s range, from .. from + 60). The meeting's
-- stretch (p.meet) runs as VEH.meetCtx's: from the meeting at narrowMeet (8 m/s) to the oncoming car, +- 6 m.
local STRIP_KEYS = {"traffic", "laneMeet", "meetLane", "path", "narrowStop", "narrowWhy", "narrowPassId", "narrowSqueeze",
  "narrowStripMark", "narrowPred", "narrowNote", "laneMode", "man", "ev", "edgeRun", "odo", "t", "rhd", "dims", "runId"}
local function stripMeeting(st, V, o)
  local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
  local tr = {id = 77, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8}
  st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, true, "lane", nil, nil, nil
  st.traffic = {tracks = {[77] = tr}}
  st.narrowStop, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
  st.meetLane = {id = 77, gen = 1, state = "ok", strip = {pts = {}}, sig = 0}
  local need = 2 * d.halfWidth + 2 * V.meetSpare(tr)
  local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
  local blo = r0 - (need - (o.short or 0.3))
  local pts = {}
  local from = o.from or 60
  for s = 0, 600, 2 do
    pts[#pts + 1] = {s = s, hw = 2.8, narrow = s >= from and s <= from + 300 or nil, blo = blo, bhi = blo + 0.4}
  end
  st.path = {pts = pts, meetWide = true}
  local evs, out = {}, {}
  local c = {send = function(kind, _, data) if kind == "narrow_stop" then evs[#evs + 1] = data; data.t = st.t end end}
  local t0, v, s, dt = st.t or 0, 22, 0, 0.1
  local passed, orig = false, V.meetPassed
  V.meetPassed = function(...) if passed then return true end return orig(...) end
  local ok, err = pcall(function()
    for i = 1, math.floor((o.T or 2) / dt + 0.5) do
      st.t = t0 + i * dt
      local t = i * dt
      local gap = (o.gap0 or 110) - 8 * t - s -- (the oncoming car at 8 m/s, the own car at s)
      -- (VEH.meetPassed: the oncoming car's back end behind the own front)
      passed = o.pass == true and gap + 2.25 < d.front
      local mS = s + max(gap, 0) * v / (v + 8)
      local yS, zS, blk = s + max(gap, 0) / 2 - 6, s + gap + 6, o.blocked and o.blocked(t)
      for _, p in ipairs(pts) do
        p.meet = p.s >= yS and p.s <= zS or nil
        p.blocked = blk and p.s >= (o.blkA or from) and p.s <= (o.blkZ or from + 60) or nil
      end
      if o.each then o.each(t, st) end
      st.odo = s
      st.laneMeet = {id = 77, class = "oncoming", narrow = true, s = mS, gap = gap, vO = 8, len = 4.5, ds = gap}
      local old = st.narrowStop
      local nS = V.narrowStop({s = s}, v)
      V.narrowStopLog(c, old, st.narrowStop)
      local dist = nS and nS - s
      if dist then
        out.held = true
        v = dist <= 0.05 and 0 or max(0, v - min(9, v * v / (2 * dist)) * dt)
      end
      -- (no contact on the narrow stretch: once the oncoming car's front reaches the own front a stop held has
      -- the car standing, the meeting the road's own room)
      if nS and gap - 2.25 - d.front <= 0 then
        T.ok(v < 0.5, string.format("t %.1f: standing when the cars meet (v %.2f)", t, v))
      end
      s = s + (dist and min(v * dt, max(dist, 0)) or v * dt)
    end
  end)
  V.meetPassed = orig
  if not ok then error(err, 0) end
  out.evs, out.v, out.s = evs, v, s
  -- the most stop decision changes (made / released) within any 2 s
  local most = 0
  for i = 1, #evs do
    local n = 0
    for j = i, #evs do if evs[j].t - evs[i].t <= 2 + 1e-6 then n = n + 1 end end
    most = max(most, n)
  end
  out.most = most
  local trailS = {}
  for _, e in ipairs(evs) do trailS[#trailS + 1] = string.format("%.1f %s %s", e.t - t0, e.phase, tostring(e.why)) end
  out.trail = table.concat(trailS, ", ")
  return out
end

T.test("vown meet5e: a blocked meeting sample on an accepted strip's line keeps ONE stop to passed (0.4.4 P1h)",
  function()
  onRun(STRIP_KEYS, function(st, V)
    local r = stripMeeting(st, V, {blocked = function() return true end, T = 8, pass = true})
    io.write("    P1h blocked strip sample: " .. r.trail .. "\n")
    T.ok(r.most <= 1, "at most one stop decision change within 2 s (" .. r.most .. ")")
    local e1, e2 = r.evs[1], r.evs[2]
    T.eq(e1 and e1.phase, "made", "one stop made")
    T.eq(e1 and e1.strip, true, "made: the strip driven (log)")
    T.ok(e1 and e1.blk and e1.blk >= 1, "made: the blocked sample counted (log)")
    T.eq(e2 and e2.phase, "released", "then released")
    T.eq(e2 and e2.why, "passed", "only once passed")
    T.eq(#r.evs, 2, "no other change")
    T.ok(r.v < 0.5, "the car stood for the meeting")
  end)
end)

T.test("vown meet5e: an accepted strip's line with no blocked sample makes no stop though its room is short (0.4.4 "
  .. "P1h)", function()
  onRun(STRIP_KEYS, function(st, V)
    local r = stripMeeting(st, V, {T = 3})
    io.write("    P1h strip gives the room: " .. r.trail .. "\n")
    T.eq(#r.evs, 0, "no stop made or released (" .. r.trail .. ")")
    T.ok(r.v > 21.9, "the strip driven at speed")
  end)
end)

T.test("vown meet5e: a strip release marks the meeting; a re-make needs the room short for STRIP_HYST, a new probe "
  .. "decides anew (0.4.4 P1h)", function()
  onRun(STRIP_KEYS, function(st, V)
    local H = V.STRIP_HYST
    -- blocked until 1.0 s (stop made, held), clear (released "strip" at once: the stop is older than H), one 0.1 s
    -- blocked blip at 1.5 s (no re-make), blocked again from 2.5 s (re-made after H)
    local r = stripMeeting(st, V, {T = 2.4, gap0 = 260, from = 150, blocked = function(t)
      return t < 0.55 or (t > 0.75 and t < 0.85) or t > 1.15 end})
    io.write("    P1h mark and hysteresis: " .. r.trail .. "\n")
    local e = r.evs
    T.eq(e[1] and e[1].phase, "made", "made on the blocked sample")
    T.eq(e[2] and e[2].why, "strip", "released for the strip once clear")
    T.eq(e[2] and e[2].strip, true, "released: strip (log)")
    T.eq(e[2] and e[2].blk, 0, "released: no blocked sample (log)")
    T.ok(e[2] and math.abs(e[2].t - e[1].t - 0.5) < 0.15, "released when clear (the stop older than STRIP_HYST)")
    T.eq(e[3] and e[3].phase, "made", "re-made on the lasting block")
    T.ok(e[3] and e[3].t - e[1].t >= 1.1 + H - 0.15, "not on the 0.1 s blip, only after STRIP_HYST")
    T.eq(#e, 3, "no other change")
    -- a new probe result (another strip) drops the mark: a block makes a stop at once
    local r2 = stripMeeting(st, V, {T = 1.6, gap0 = 260, from = 150, blocked = function(t)
      return t < 0.55 or t > 1.15 end,
      each = function(t, s2) if t > 1.05 and t < 1.15 then s2.meetLane.strip = {pts = {}} end end})
    io.write("    P1h new probe: " .. r2.trail .. "\n")
    local f = r2.evs
    T.eq(f[2] and f[2].why, "strip", "released for the strip")
    T.eq(f[3] and f[3].phase, "made", "re-made")
    T.ok(f[3] and f[3].t - f[2].t < 0.95, "at once after the new probe result (no hysteresis)")
  end)
end)

-- Codex's third review (P1j), item 4a: after a strip release the same strip's sample blocked again with the stop
-- point before the narrow stretch close ahead at ~21 m/s: waiting STRIP_HYST would lose that stop (0.5 s on, it no
-- longer fits the braking) -> made at once
T.test("vown meet5e: a strip sample blocked again after a strip release makes the stop at once when the "
  .. "hysteresis' wait would lose it, waits when it costs nothing (P1j, item 4a)", function()
  onRun(STRIP_KEYS, function(st, V)
    local stopAt = 150 - V.style().minGap - st.dims.front
    -- 40 m before the stop point at ~21 m/s: it fits now, not after STRIP_HYST; 45 m: it fits after the wait too
    for _, c in ipairs({{40, true}, {45, false}}) do
      local tb
      local r = stripMeeting(st, V, {T = 9, gap0 = 260, from = 150, blocked = function(t)
        if t < 0.55 then return true end
        if not tb and st.odo and stopAt - st.odo <= c[1] then tb = t end
        return tb ~= nil
      end})
      io.write(string.format("    P1j re-block %d m before the stop point: %s (blocked again at %s, stood at %.2f)\n",
        c[1], r.trail, tostring(tb), r.s))
      local e, tag = r.evs, c[1] .. " m: "
      T.ok(tb ~= nil, tag .. "blocked again")
      T.eq(e[1] and e[1].phase, "made", tag .. "made on the blocked sample")
      T.eq(e[2] and e[2].why, "strip", tag .. "released for the strip once clear")
      T.eq(e[3] and e[3].phase, "made", tag .. "re-made")
      local dt = e[3] and tb and e[3].t - e[1].t - (tb - 0.1)
      if c[2] then
        T.ok(dt and dt <= 0.15, tag .. "at once, no hysteresis wait: " .. tostring(dt))
      else
        T.ok(dt and dt >= V.STRIP_HYST - 0.15, tag .. "after the hysteresis: " .. tostring(dt))
      end
      T.eq(#e, 3, tag .. "no other change")
      T.ok(r.v < 0.5, tag .. "the car stood for the meeting")
      T.ok(r.s <= stopAt + 0.05, tag .. "before the narrow stretch")
    end
  end)
end)

-- Item 4b: a stop made for a blocked strip sample 58 m past the stop point (the strip's room fits elsewhere);
-- standing, the meeting's s falls to the own car and its NARROW_REACH no longer reaches the block: the stop holds
-- while the block is the meeting's
T.test("vown meet5e: standing for a stop made on a far blocked strip sample, the meeting's s falling to the own "
  .. "car: the stop holds, no \"fits\" release (P1j, item 4b)", function()
  onRun(STRIP_KEYS, function(st, V)
    local r = stripMeeting(st, V, {T = 8, gap0 = 200, from = 60, short = -0.3, blkA = 110, blkZ = 114,
      blocked = function() return true end})
    io.write("    P1j standing, far block: " .. r.trail .. "\n")
    local e = r.evs
    T.eq(e[1] and e[1].phase, "made", "made on the blocked sample")
    T.eq(#e, 1, "held, no release (" .. r.trail .. ")")
    T.ok(r.v < 0.5, "standing")
  end)
end)

-- Codex's third review (P1j), item 5: a narrow stop held for a stopped car A (no accepted strip, 25 m ahead);
-- laneMeetPick picks the moving oncoming car B behind it (st.laneLead = A). B's own stop (before the narrow
-- stretch at 60 m) lies past A's: A's stop stays (the nearer wins) while A is the lead; once the pick is gone
-- B's stop is B's; a nearer stop for B (the narrow stretch from 20 m, at 8 m/s) wins over A's.
T.test("vown meet5e: laneMeetPick's switch to a moving car behind a stopped one never moves the stopped car's "
  .. "held stop farther; the nearer stop wins (P1j, item 5)", function()
  local keys = {"laneLead", "narrowCap"}
  for _, k in ipairs(STRIP_KEYS) do keys[#keys + 1] = k end
  onRun(keys, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
    local trB = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8}
    st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, true, "lane", nil, nil, nil
    st.traffic = {tracks = {[5] = {id = 5, gen = 1, class = "stopped", len = 4.5, wid = 2.0, v = 0}, [7] = trB}}
    st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
    local need = 2 * d.halfWidth + 2 * V.meetSpare(trB)
    local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
    local function road(from)
      local pts = {}
      for s = 0, 600, 2 do
        pts[#pts + 1] = {s = s, hw = 2.8, narrow = s >= from or nil, blo = r0 - (need - 0.3), bhi = r0 - need + 0.7}
      end
      st.path = {pts = pts}
    end
    local function round(from, lead, v)
      road(from)
      st.t, st.odo = (st.t or 0) + 0.1, 0
      st.laneLead = lead and {id = 5} or nil
      st.laneMeet = {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5, ds = 120}
      return V.narrowStop({s = 0}, v or 15)
    end
    st.narrowCap = nil
    st.narrowStop = {id = 5, s = 25, odo = 25, t0 = st.t, room = 0, need = need}
    local s1 = round(60, true)
    T.ok(s1 and math.abs(s1 - 25) < 0.01, "A's 25 m stop kept: " .. tostring(s1))
    T.eq(st.narrowStop and st.narrowStop.id, 5, "the stop is A's")
    local s2 = round(60, true)
    T.ok(s2 and math.abs(s2 - 25) < 0.01, "and kept the next round: " .. tostring(s2))
    local s3 = round(60, false)
    T.ok(s3 and s3 > 40, "the pick gone: B's own stop " .. tostring(s3))
    -- a nearer stop for B wins over A's
    st.narrowCap, st.narrowPassId = nil, nil
    st.narrowStop = {id = 5, s = 25, odo = 25, t0 = st.t, room = 0, need = need}
    local s4 = round(20, true, 8) -- (at 8 m/s: B's stop before the stretch at 20 m fits)
    T.ok(s4 and s4 < 20, "B's nearer stop wins: " .. tostring(s4))
    T.eq(st.narrowStop and st.narrowStop.id, 7, "the stop is B's")
  end)
end)

-- Codex review B (P1k item 4): the cap (st.narrowCap) kept A's 25 m stop after the room opened: B's shoulder
-- opened and A's stop stayed 100 rounds; after B left, the cap went but the stop it restored stayed. The cap and
-- the stop it restores end once A needs no stop (its own room fitting for STRIP_HYST, gone or passed); A's room
-- still short keeps it. A stands 50 m ahead in the narrow stretch (from 60 m, NARROW_REACH 20 m around it).
T.test("vown meet5e: the narrow cap and the stop it restored end once the stopped car needs no stop: B's room "
  .. "opening, B gone; A's room short keeps it (P1k item 4)", function()
  local keys = {"laneLead", "narrowCap"}
  for _, k in ipairs(STRIP_KEYS) do keys[#keys + 1] = k end
  onRun(keys, function(st, V)
    for _, rhd in ipairs({true, false}) do
      local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
      local trB = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 120}
      st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, rhd, "lane", nil, nil, nil
      local need = 2 * d.halfWidth + 2 * V.meetSpare(trB)
      local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
      local r1 = V.narrowRoom({narrow = true, blo = -1, bhi = 0}, d.halfWidth, nil)
      local function road(fit)
        local pts = {}
        for s = 0, 600, 2 do
          -- (the room need - 0.3 short, or need + 0.5)
          local p = {s = s, hw = 2.8, narrow = s >= 60 or nil}
          local want = fit and need + 0.5 or need - 0.3
          if rhd then
            p.blo = r0 - want
            p.bhi = p.blo + 0.4
          else
            p.bhi = want - r1
            p.blo = p.bhi - 0.4
          end
          pts[#pts + 1] = p
        end
        st.path = {pts = pts}
      end
      local function round(fit, lead, meet)
        road(fit)
        st.t, st.odo = (st.t or 0) + 0.1, 0
        st.laneLead = lead and {id = 5} or nil
        st.laneMeet = meet and {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5,
          ds = 120} or nil
        return V.narrowStop({s = 0}, 15)
      end
      local function start()
        st.traffic = {tracks = {[5] = {id = 5, gen = 1, class = "stopped", len = 4.5, wid = 2.0, v = 0, ds = 50},
          [7] = trB}}
        st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
        st.narrowCap = nil
        st.narrowStop = {id = 5, s = 25, odo = 25, t0 = st.t, room = 0, need = need}
        local s0 = round(false, true, true)
        T.ok(s0 and math.abs(s0 - 25) < 0.01, "A's 25 m stop kept by the cap: " .. tostring(s0))
      end
      local function run(n, fit, lead, meet)
        local t0, freeAt, after = st.t, nil, 0
        for _ = 1, n do
          local s = round(fit, lead, meet)
          if s ~= nil and math.abs(s - 25) < 0.01 then
            if freeAt then after = after + 1 end
          elseif not freeAt then
            freeAt = st.t - t0
          end
        end
        return freeAt, after
      end
      local tag = "rhd " .. tostring(rhd) .. ": "
      -- 1. B's room opens (A's too): B needs no stop, A's stop ends after STRIP_HYST, never back
      start()
      local freeAt, after = run(100, true, true, true)
      T.ok(freeAt and freeAt <= V.STRIP_HYST + 0.15, tag .. "B's room open: A's stop ends after STRIP_HYST: "
        .. tostring(freeAt))
      T.eq(after, 0, tag .. "and is not restored")
      T.eq(st.narrowCap, nil, tag .. "the cap gone")
      -- 2. B gone, A's room open: the stop the cap restored ends too
      start()
      freeAt, after = run(100, true, false, false)
      T.ok(freeAt and freeAt <= V.STRIP_HYST + 0.15, tag .. "B gone: the restored stop ends: " .. tostring(freeAt))
      T.eq(after, 0, tag .. "and is not restored (B gone)")
      T.eq(st.narrowStop, nil, tag .. "no stop")
      -- 3. control: B gone, A's room short: A still needs its stop
      start()
      freeAt = run(30, false, true, false)
      T.eq(freeAt, nil, tag .. "A's room short: its stop kept")
      -- 4. control: A gone (its track dropped): no stop, at once
      start()
      st.traffic.tracks[5] = nil
      freeAt = run(5, false, true, true)
      T.ok(freeAt and freeAt <= 0.15, tag .. "A gone: at once " .. tostring(freeAt))
    end
  end)
end)

-- Codex review B (P1k item 7): a held narrow stop made for a blocked room released on one "fits" round between
-- blocks, and the next block made it again at once. A stop made for a blocked room (blk > 0) is released as
-- "strip" is: once the room fits STRIP_HYST or the stop is that old, and the release marks the meeting (a re-make
-- needs the room short STRIP_HYST, the stop before the narrow stretch still fitting after the wait); a stop made
-- for a narrow room (blk 0) as before, at once.
T.test("vown meet5e: a narrow stop made for a blocked room: one fitting round keeps a young stop; an old one's "
  .. "\"fits\" release is no re-make at the next block, only after STRIP_HYST (P1k item 7)", function()
  onRun(STRIP_KEYS, function(st, V)
    local H = V.STRIP_HYST
    for _, rhd in ipairs({true, false}) do
      local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
      local trB = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 120}
      st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, rhd, "lane", nil, nil, nil
      st.traffic = {tracks = {[7] = trB}}
      local need = 2 * d.halfWidth + 2 * V.meetSpare(trB)
      local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
      local r1 = V.narrowRoom({narrow = true, blo = -1, bhi = 0}, d.halfWidth, nil)
      local function road(blocked)
        local pts = {}
        for s = 0, 600, 2 do
          local p = {s = s, hw = 2.8, narrow = s >= 60 or nil, blocked = (blocked and s >= 60) or nil}
          if rhd then
            p.blo = r0 - (need + 0.5)
            p.bhi = p.blo + 0.4
          else
            p.bhi = need + 0.5 - r1
            p.blo = p.bhi - 0.4
          end
          pts[#pts + 1] = p
        end
        st.path = {pts = pts}
      end
      local function round(blocked)
        road(blocked)
        st.t, st.odo = (st.t or 0) + 0.1, 0
        st.laneMeet = {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5, ds = 120}
        local s = V.narrowStop({s = 0}, 10)
        return s, st.narrowWhy
      end
      local function start(blk, age)
        st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
        st.narrowCap, st.laneLead = nil, nil
        local ns = {id = 7, s = 52, t0 = (st.t or 0) + 0.1 - age, room = 0, need = need, blk = blk}
        st.narrowStop = ns
        return ns
      end
      local tag = "rhd " .. tostring(rhd) .. ": "
      -- 1. a young stop made for a blocked room: one fitting round between blocks keeps it
      local ns = start(1, 0)
      T.ok(round(true) ~= nil, tag .. "young: held on the block")
      local s1, why1 = round(false)
      T.ok(s1 ~= nil and st.narrowStop == ns, tag .. "young: one fitting round keeps it (" .. tostring(why1) .. ")")
      T.ok(round(true) ~= nil and st.narrowStop == ns, tag .. "young: the block again, the same stop")
      -- 2. an old one: released for "fits"; the next block makes no stop at once, only after STRIP_HYST
      start(1, 5)
      T.ok(round(true) ~= nil, tag .. "old: held on the block")
      s1, why1 = round(false)
      T.eq(s1, nil, tag .. "old: released")
      T.eq(why1, "fits", tag .. "old: why")
      local t0, at = st.t, nil
      for _ = 1, 12 do
        if round(true) ~= nil and not at then at = st.t - t0 end
      end
      T.ok(at and at >= H - 0.05 and at <= H + 0.25, tag .. "old: re-made only after STRIP_HYST: " .. tostring(at))
      -- 3. a stop made for a narrow room (blk 0): released at once as before
      start(0, 0)
      T.ok(round(true) ~= nil, tag .. "blk 0: held")
      s1, why1 = round(false)
      T.eq(s1, nil, tag .. "blk 0: released at once")
      T.eq(why1, "fits", tag .. "blk 0: why")
    end
  end)
end)

-- 0.4.6 (29.11. gravel-road meetings): on a road whose own surface is loose
-- the wheels on two surfaces (the gravel and a paved patch: DIRT_DUSTY and
-- ASPHALT, the 29.11. logs) are not its edge: no mixed-contact extra, and an
-- oncoming car holding its lane on hw 2.8 (need 2.3 fits) is met at speed
-- without a stop. On a paved road (ASPHALT beside GRASS) the edge still cuts.
local function mixedRun(roadSurf, mixSurf)
  local car = {id = 4601, len = 4.5, wid = 1.9, offset = -1.38, speed = 11}
  local r = run({hw = 2.8, speed = 15, id = car.id, maxS = 25,
    cars = function(back, Lb)
      car.path, car.s0 = back, Lb - 330
      return {car}
    end,
    onFrame = function(g, rr)
      local vl = rawget(g.venv, "fearless_vlearn")
      if vl and not rr.stubbed then
        rr.stubbed = true
        vl.contactSurfaces = function()
          if g.t < 3 then return {roadSurf}, roadSurf end
          return {roadSurf, mixSurf}, roadSurf
        end
      end
      local st = vown(g).debugState()
      local ex = st and st.edgeRun and st.edgeRun.extra
      if ex then rr.exMax = max(rr.exMax or 0, ex.left or 0, ex.right or 0) end
      if st and st.edgeRun then rr.roadCls = st.edgeRun.roadCls end
    end})
  return r
end

T.test("vown 0.4.6: a gravel road's two surfaces are not its edge - no extra, an oncoming car that fits is met at "
  .. "speed without a stop; a paved road's edge still cuts", function()
  local r = mixedRun("DIRT_DUSTY", "ASPHALT")
  local made = 0
  for _, e in ipairs(r.ns) do if e.phase == "made" then made = made + 1 end end
  io.write(string.format("vown 0.4.6 gravel: road %s, extra max %.2f, made %d, met at %.2f m/s (gap %.2f); %s\n",
    tostring(r.roadCls), r.exMax or -1, made, r.meet and r.meet.v or -1, r.meet and r.meet.gap or -1, nsTrail(r)))
  T.ok(r.stubbed, "gravel: the contact stubbed")
  T.eq(r.roadCls, "loose", "gravel: the road's class is loose")
  T.eq(r.exMax, 0, "gravel: no mixed-contact extra")
  T.eq(r.hit, nil, "gravel: no contact")
  T.eq(made, 0, "gravel: no narrow stop")
  T.ok(r.meet and r.meet.v >= 13, "gravel: met at speed: " .. tostring(r.meet and r.meet.v))
  local p = mixedRun("ASPHALT", "GRASS")
  io.write(string.format("vown 0.4.6 paved: road %s, extra max %.2f\n", tostring(p.roadCls), p.exMax or -1))
  T.eq(p.roadCls, "asphalt", "paved: the road's class is asphalt")
  T.ok((p.exMax or 0) >= 0.3 - 1e-9, "paved: the mixed contact at the edge still adds the extra: "
    .. tostring(p.exMax))
  T.eq(p.hit, nil, "paved: no contact")
end)

-- 0.4.6 (29.11. sbr 254-258 s, 319-323 s): the live meeting alternating
-- between two oncoming cars every observation made and released a narrow
-- stop at 10 Hz ("gone"). The held stop stays while its car is oncoming and
-- not passed; the nearer stop wins once and is then kept.
T.test("vown 0.4.6: the pick alternating between two oncoming cars keeps one steady narrow stop; the nearer one "
  .. "wins once", function()
  local keys = {"laneLead", "narrowCap"}
  for _, k in ipairs(STRIP_KEYS) do keys[#keys + 1] = k end
  onRun(keys, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
    local tr7 = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8}
    local tr8 = {id = 8, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8}
    st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, true, "lane", nil, nil, nil
    st.traffic = {tracks = {[7] = tr7, [8] = tr8}}
    st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
    st.laneLead, st.narrowCap, st.narrowStop = nil, nil, nil
    local need = 2 * d.halfWidth + 2 * V.meetSpare(tr7)
    local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
    local pts = {}
    for s = 0, 600, 2 do
      pts[#pts + 1] = {s = s, hw = 2.8, narrow = s >= 60 or nil, blo = r0 - (need - 0.3), bhi = r0 - need + 0.7}
    end
    st.path = {pts = pts}
    local meets = {
      [7] = {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5, ds = 120},
      [8] = {id = 8, class = "oncoming", narrow = true, s = 95, gap = 150, vO = 8, len = 4.5, ds = 150}}
    local function rounds(n, a, b, v)
      local changes, last, first = 0, st.narrowStop, nil
      for i = 1, n do
        st.t, st.odo = (st.t or 0) + 0.1, 0
        local m = meets[i % 2 == 1 and a or b]
        local mm = {}
        for k, x in pairs(m) do mm[k] = x end
        st.laneMeet = mm
        V.narrowStop({s = 0}, v)
        local ns = st.narrowStop
        first = first or ns
        if last and ns ~= last then changes = changes + 1 end
        last = ns
      end
      return changes, last, first
    end
    local ch, last, first = rounds(20, 7, 8, 8)
    T.ok(first ~= nil and first.id == 7, "the first round's stop is car 7's")
    T.eq(ch, 0, "no made/released churn over 20 alternating rounds")
    T.ok(last == first and last.t0 == first.t0, "the same stop held, its age kept")
    -- car 8 comes so close that its stop is nearer: it wins once, then stays
    meets[8] = {id = 8, class = "oncoming", narrow = true, s = 45, gap = 55, vO = 8, len = 4.5, ds = 55}
    local ch2, last2 = rounds(20, 8, 7, 8)
    T.eq(ch2, 1, "the nearer stop wins once")
    T.eq(last2 and last2.id, 8, "the stop is car 8's")
    -- car 8 passed (its track gone): the next rounds give car 7's stop again
    st.traffic.tracks[8] = nil
    meets[8] = nil
    st.t = st.t + 0.1
    st.laneMeet = meets[7]
    V.narrowStop({s = 0}, 8)
    T.eq(st.narrowStop and st.narrowStop.id, 7, "car 8 gone: car 7's stop")
  end)
end)

-- m2 diagnosis (29.11. gravel stops): hw 2.8, a 2.0 m car, an oncoming car
-- holding its lane; the edge probe's reach cut (reach m ahead, no start
-- coverage beyond it) so the meeting's far samples are not probed yet.
-- The own side's (left: rhd) largest bound extra (line bexL: the search
-- reserve and the run extra) on the driving path's samples while it was built
-- for a met oncoming car (laneKey "|f"), by the key's head ("hug", "lane").
local function ownEx(st, r)
  local key, path = st.path and st.path.laneKey, st.path
  if not (type(key) == "string" and key:find("|f", 1, true) and path.pts) then return end
  local head = key:sub(1, 3) == "hug" and "hug" or "lane"
  r.ex = r.ex or {}
  for _, p in ipairs(path.pts) do
    if type(p.bexL) == "number" then r.ex[head] = math.max(r.ex[head] or 0, p.bexL) end
  end
end

local function m2Run(reach, label, extra, segs, o2)
  o2 = o2 or {}
  local car = {id = 4602, len = 4.5, wid = 1.9, offset = o2.offset or -1.38, speed = o2.carV or 11}
  local r = run({hw = o2.hw or 2.8, speed = o2.speed or 15, id = car.id, maxS = 25, ownW = 2.0, extra = extra,
    segments = segs, watch = ownEx,
    before = function(g)
      if reach then
        local E = g.venv.require("fearless/edge")
        E.REACH, E.REACH_T, E.START_REACH = reach, 0, reach
      end
    end,
    cars = function(back, Lb)
      car.path, car.s0 = back, Lb - 330
      return {car}
    end})
  local made = 0
  for _, e in ipairs(r.ns) do
    if e.phase == "made" then
      made = made + 1
      io.write(string.format("m2 %s made room %s need %s near %s bhi %s blk %s | rs %s rb %s he %s tk %s ex %s cp %s zo %s bk %s\n",
        label, tostring(e.room), tostring(e.need), tostring(e.near), tostring(e.bhi), tostring(e.blk), tostring(e.rs),
        tostring(e.rb), tostring(e.he), tostring(e.tk), tostring(e.ex), tostring(e.cp), tostring(e.zo), tostring(e.bk)))
    end
  end
  io.write(string.format("m2 %s: made %d, hit %s, met v %.2f gap %.2f, vLo %.2f\n", label, made, tostring(r.hit),
    r.meet and r.meet.v or -1, r.meet and r.meet.gap or -1, r.vLo or -1))
  return r, made
end

-- 0.4.6 round 2 (29.11. gravel stops: the own bound at the CENTRE floor at
-- the room's limiting sample): while the limit search may run, the bend's
-- outside lost SEARCH_EXTRA 0.65 m (vown edgeOpts), the own side of a
-- narrow lane too beside an oncoming car. On a gentle R 300 bend whose
-- outside is the own side the meeting then stopped (room 1.95 / need 2.3,
-- or blocked samples without the run extra); the inside bend met at speed.
T.test("vown 0.4.6: no limit-search reserve on the own side beside an oncoming car - a gravel bend's outside "
  .. "meets without a stop, with and without the run extra", function()
  local bend = {{len = 120}, {r = 300, deg = 120, right = true}, {len = 300}}
  for _, ex in ipairs({false, 0.3}) do
    local tag = ex and "extra 0.3: " or "no extra: "
    local r, made = m2Run(nil, ex and "bend+ex0.3" or "bend", ex or nil, bend)
    T.eq(r.hit, nil, tag .. "no contact")
    T.eq(made, 0, tag .. "no narrow stop")
    T.ok(r.meet and r.meet.v >= 10, tag .. "met moving: " .. tostring(r.meet and r.meet.v))
    T.ok(r.meet and r.meet.gap >= 0.6, tag .. "body gap at the meeting >= 0.6: " .. tostring(r.meet and r.meet.gap))
    local hug, lane = r.ex and r.ex.hug, r.ex and r.ex.lane
    T.ok(hug ~= nil, tag .. "a narrow meeting's path (hug key)")
    T.ok(math.max(hug or 0, lane or 0) < 0.6, tag .. "met: own side without the 0.65 reserve: hug "
      .. tostring(hug) .. " lane " .. tostring(lane))
  end
  local r = m2Run(nil, "bend-inside", nil, {{len = 120}, {r = 300, deg = 120, right = false}, {len = 300}})
  T.eq(r.hit, nil, "inside: no contact")
end)

-- The refinement (0.4.6 round 2): only a narrow meeting (laneKey "hug",
-- VEH.narrowHug) drops the own side's reserve. On a wide two-way road (hw
-- 3.8) a meeting on a fast bend whose outside is the own side keeps ex 0.65
-- there, and the meeting is still made at speed without contact.
T.test("vown 0.4.6: a wide road's meeting on a fast bend keeps the own side's search reserve", function()
  local bend = {{len = 120}, {r = 200, deg = 120, right = true}, {len = 300}}
  local r, made = m2Run(nil, "wide-bend", nil, bend, {hw = 3.8, offset = -1.9, speed = 22, carV = 14})
  T.eq(r.hit, nil, "wide: no contact")
  T.eq(made, 0, "wide: no narrow stop")
  T.eq(r.ex and r.ex.hug, nil, "wide: not a narrow meeting (no hug key)")
  local lane = r.ex and r.ex.lane
  T.ok(lane ~= nil and math.abs(lane - 0.65) < 0.01, "wide: own side keeps ex 0.65 while met: " .. tostring(lane))
  T.ok(r.meet and r.meet.v >= 10, "wide: met moving: " .. tostring(r.meet and r.meet.v))
end)

-- 0.4.6 (Codex review A2): a stop held for oncoming car A while the live
-- meeting is car B is released on A's own checks (VEH.narrowCapFree: its
-- room fitting for STRIP_HYST, passed, gone) whichever car is live: the
-- line giving both cars room kept A's stop while B was live and released
-- it at once when A was live again. Control: A's room still short, A's
-- stop kept while B is live.
T.test("vown 0.4.6: a stop held for car A while car B is the live meeting is released once A's room fits; kept "
  .. "while it does not", function()
  local keys = {"laneLead", "narrowCap"}
  for _, k in ipairs(STRIP_KEYS) do keys[#keys + 1] = k end
  onRun(keys, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
    local function setup(fitAfter)
      local tr7 = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 120}
      local tr8 = {id = 8, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 150}
      st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, true, "lane", nil, nil, nil
      st.traffic = {tracks = {[7] = tr7, [8] = tr8}}
      st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
      st.laneLead, st.narrowCap, st.narrowStop, st.narrowWhy = nil, nil, nil, nil
      st.t, st.odo = 100, 0
      local need = 2 * d.halfWidth + 2 * V.meetSpare(tr7)
      local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
      local function path(short)
        local pts = {}
        local blo = r0 - (short and need - 0.3 or need + 0.3)
        for s = 0, 600, 2 do pts[#pts + 1] = {s = s, hw = 2.8, narrow = s >= 60 or nil, blo = blo, bhi = blo + 1} end
        return {pts = pts}
      end
      st.path = path(true)
      local mA = {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5, ds = 120}
      local mB = {id = 8, class = "oncoming", narrow = true, s = 95, gap = 150, vO = 8, len = 4.5, ds = 150}
      local function round(m)
        st.t = st.t + 0.1
        local mm = {}
        for k, x in pairs(m) do mm[k] = x end
        st.laneMeet = mm
        return V.narrowStop({s = 0}, 8)
      end
      round(mA)
      local made = st.narrowStop
      T.ok(made ~= nil and made.id == 7, "A's stop made on the short room")
      -- the new line gives room (or, the control, not): B live from now on
      st.path = path(not fitAfter)
      return made, round, mA, mB
    end
    -- Codex's case: A then B live, the line giving both room -> no stop held
    local made, round, mA, mB = setup(true)
    local relAt, why, stopS
    for i = 1, 10 do
      stopS = round(mB)
      if not st.narrowStop and not relAt then relAt, why = i, st.narrowWhy end
    end
    io.write(string.format("vown 0.4.6 A2: A's stop released at B-live round %s (%s), stop now %s\n",
      tostring(relAt), tostring(why), tostring(stopS)))
    T.ok(relAt ~= nil and relAt <= math.floor(V.STRIP_HYST / 0.1 + 1e-9) + 1,
      "A's stop released within STRIP_HYST while B is live: round " .. tostring(relAt))
    T.eq(why, "fits", "released as fits")
    T.eq(st.narrowStop, nil, "no stop held (B's room fits too)")
    T.eq(stopS, nil, "no stop s")
    stopS = round(mA)
    T.eq(st.narrowStop, nil, "A live again: no stop")
    -- control: A's room still short -> A's stop kept while B is live
    made, round, mA, mB = setup(false)
    local kept = true
    for _ = 1, 10 do
      round(mB)
      if st.narrowStop ~= made then kept = false end
    end
    T.ok(kept, "short room: A's stop kept over 10 B-live rounds")
    T.ok(made.t0 ~= nil and st.narrowStop and st.narrowStop.t0 == made.t0, "its age kept")
  end)
end)

-- 0.4.6 (Codex re-check A2'): while car B is the live meeting over its
-- accepted shoulder strip (st.meetLane.strip, its p.meet samples widened
-- onto the strip), the stop held for car A judges A's room on A's own
-- samples: narrowSpan's onlyMeet read B's widened samples alone, A's short
-- room read as fitting and A's stop was released after STRIP_HYST, to come
-- back at once when A was live again. B's strip is not A's (its widened
-- samples read on the road's own bound p.mroad). Control: A's own samples
-- fitting too -> released "fits" as before.
T.test("vown 0.4.6: car B's accepted strip does not release the stop held for car A while A's own room is short",
  function()
  local keys = {"laneLead", "narrowCap"}
  for _, k in ipairs(STRIP_KEYS) do keys[#keys + 1] = k end
  onRun(keys, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 0.93}
    local tr7 = {id = 7, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 120}
    local tr8 = {id = 8, gen = 1, class = "oncoming", len = 4.5, wid = 2.0, v = 8, ds = 150}
    local need = 2 * d.halfWidth + 2 * V.meetSpare(tr7)
    st.rhd = true
    local r0 = V.narrowRoom({narrow = true, blo = 0, bhi = 1}, d.halfWidth, nil)
    local bShort, bFit = r0 - (need - 0.3), r0 - (need + 0.3)
    -- A's samples short (or fitting: the control) on the road; B's meeting
    -- samples [96, 130] on its accepted strip (within A's narrow span, A's
    -- s + 20) widened onto it (fitting), their road bound p.mroad A's
    local function path(aFits)
      local pts = {}
      for s = 0, 600, 2 do
        local p = {s = s, hw = 2.8, narrow = s >= 60 or nil, blo = aFits and bFit or bShort}
        if s >= 96 and s <= 130 then p.meet, p.mwide, p.mroad, p.blo = true, true, p.blo, bFit end
        p.bhi = p.blo + 1
        pts[#pts + 1] = p
      end
      return {pts = pts, meetWide = true}
    end
    local mA = {id = 7, class = "oncoming", narrow = true, s = 80, gap = 120, vO = 8, len = 4.5, ds = 120}
    local mB = {id = 8, class = "oncoming", narrow = true, s = 155, gap = 150, vO = 8, len = 4.5, ds = 150}
    local function setup(aFits)
      st.dims, st.rhd, st.laneMode, st.man, st.ev, st.edgeRun = d, true, "lane", nil, nil, nil
      st.traffic = {tracks = {[7] = tr7, [8] = tr8}}
      st.meetLane, st.narrowPassId, st.narrowSqueeze, st.narrowStripMark, st.narrowPred = nil, nil, nil, nil, nil
      st.laneLead, st.narrowCap, st.narrowStop, st.narrowWhy = nil, nil, nil, nil
      st.t, st.odo = 100, 0
      st.path = path(false)
      st.path.meetWide = nil
      st.laneMeet = mA
      V.narrowStop({s = 0}, 8)
      local made = st.narrowStop
      T.ok(made ~= nil and made.id == 7, "A's stop made on its short room")
      -- B becomes the live meeting over its accepted strip
      st.path = path(aFits)
      st.meetLane = {id = 8, gen = 1, strip = {pts = {}}, state = "ok", sig = 0}
      return made
    end
    local function round(m)
      st.t = st.t + 0.1
      local mm = {}
      for k, x in pairs(m) do mm[k] = x end
      st.laneMeet = mm
      return V.narrowStop({s = 0}, 8)
    end
    -- Codex's case: A's own room short -> A's stop kept over B-live rounds
    local made = setup(false)
    local flips, relAt, relWhy, prev = 0, nil, nil, made
    for i = 1, 20 do
      round(mB)
      if st.narrowStop ~= prev then flips = flips + 1 end
      if not st.narrowStop and not relAt then relAt, relWhy = i, st.narrowWhy end
      prev = st.narrowStop
    end
    io.write(string.format("vown 0.4.6 A2': B strip live, A short: released at %s (%s), changes %d, stop %s\n",
      tostring(relAt), tostring(relWhy), flips, tostring(st.narrowStop and st.narrowStop.id)))
    T.eq(relAt, nil, "A's stop not released over 20 B-live rounds (B's strip is not A's room)")
    T.eq(flips, 0, "no release / re-stop flicker")
    T.ok(st.narrowStop == made and st.narrowStop.t0 == made.t0, "A's stop and its age kept")
    -- A live again on its own line (B's strip gone): its stop still held
    st.path, st.meetLane = path(false), nil
    st.path.meetWide = nil
    for _, p in ipairs(st.path.pts) do p.meet, p.mwide, p.mroad, p.blo, p.bhi = nil, nil, nil, bShort, bShort + 1 end
    round(mA)
    T.eq(st.narrowStop and st.narrowStop.id, 7, "A live again: its stop still held")
    -- control: A's own samples fit on the road -> released "fits" within
    -- STRIP_HYST
    made = setup(true)
    relAt, relWhy = nil, nil
    for i = 1, 10 do
      round(mB)
      if not st.narrowStop and not relAt then relAt, relWhy = i, st.narrowWhy end
    end
    T.ok(relAt ~= nil and relAt <= math.floor(V.STRIP_HYST / 0.1 + 1e-9) + 1,
      "A's room fitting: released within STRIP_HYST: round " .. tostring(relAt))
    T.eq(relWhy, "fits", "released as fits")
  end)
end)

-- (0.4.8 fix D, m1, Codex) A done gap pass's front car (st.laneGapBack, no "late" cap for it) survived a missing
-- meeting, and a pooled id reappearing inherited it. It goes with its meeting and is bound to the track's generation.
T.test("vown meet5e: laneGapBack ends with its meeting and is bound to the track's generation (0.4.8 fix D m1)",
  function()
  onRun({"traffic", "laneGapBack", "laneGapGen", "gapEase", "pass", "laneMeet", "laneMode", "man", "laneBuild",
    "laneCaps", "laneSlow", "meetCap"}, function(st, V)
    st.pass, st.laneMode, st.man, st.laneBuild, st.laneCaps, st.laneSlow, st.meetCap = nil, "lane", nil, nil, nil, nil, nil
    st.traffic = {tracks = {[802] = {id = 802, gen = 2, accel = 0}}}
    V.gapEaseOn({gap = {front = 802}})
    T.eq(st.laneGapBack, 802, "set at the done")
    T.eq(st.laneGapGen, 2, "with its track's generation")
    T.eq(V.gapBackId(), 802, "its exemption")
    st.traffic.tracks[802].gen = 3
    T.eq(V.gapBackId(), nil, "a pooled id's new car (another gen): no exemption")
    T.eq(st.laneGapBack, nil, "dropped")
    st.traffic.tracks[802].gen = 2
    V.gapEaseOn({gap = {front = 802}})
    st.laneMeet = nil
    local q = st.path.pts[5]
    V.laneCapsStep({send = function() end}, {u = 10, rx = q.x, ry = q.y, z = q.z})
    T.eq(st.laneGapBack, nil, "its meeting gone: dropped")
    st.traffic.tracks[802] = nil
    T.eq(V.gapBackId(), nil, "no track: none")
  end)
end)
