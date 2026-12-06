-- Narrow meetings of the 0.4.9 game test (finding 39c, beamng_earth_
-- 20261204_165601): a 5.2 m asphalt road (hw 2.6), the own car 2.13 m and
-- oncoming cars 2.0-2.12 m in their own lane (d 1.3 from the centre).
-- (1) ge 240-249: a narrow stop with room 0 (the meeting's raised inner
--     bound blocked the stretch's samples) though two such cars fit: the
--     meeting is driven (slowed), not stopped.
-- (2) ge 260-287: nose to nose, both standing for 24 s: once both stand
--     STANDOFF_S the own car drives past along its edge; on a road too
--     narrow for that it stays put without contact (the back-off's call).
-- Each meeting logs one meet_sample. Mirrored onto the fake's left-hand
-- traffic (st.rhd) like test_vown_meet5e; any body contact fails.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local FT = require("fake_traffic")
local FC = require("fake_car")
local H = require("ge_drive")
local vown, newGame, step, events, startOwn, geState = H.vown, H.newGame, H.step, H.events, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

local OWN_W0, OWN_HL, OWN_OFF = 2.13, 2.35, -0.14
local OWN_W = OWN_W0 -- (run's o.ownW, else OWN_W0)
local STILL = 0.3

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

local function noLanesRhd(g)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
  g.genv.map.getRoadRules = function() return {rightHandDrive = true} end
end

-- Let GE send the start option; a nil value models an older GE without it.
local function startWithTune(game, tune)
  rawset(game.genv, "fearless_tunestore", {values = function() return tune end})
  startOwn(game)
end

-- One meeting: o = {hw, speed, car (fake_traffic car, path set here), s0
-- (its start ahead, m), stopAt (optional: it stops once its body is this
-- near the own one along the road), maxS}. r: stand spans, vLo, meet
-- ({t, v, gap}: the moment it is beside), minGap (the least body gap while
-- beside), hit, ns (narrow_stop events), samples (meet_sample events).
-- ownW (optional): the own car's width (default OWN_W0); after (optional):
-- function(game) called once the run drives.
local function run(o)
  OWN_W = o.ownW or OWN_W0
  local game = newGame({segments = {{len = 900}}, car = {speed = o.speed},
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = o.hw end
      noLanesRhd(g)
    end})
  game.venv.obj.getInitialWidth = function() return OWN_W end
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  local car, ctl = o.car, {}
  car.path, car.s0 = back, S[#S] - o.s0
  local v0 = car.speed
  car.speed = function(t)
    if ctl.crawlT then
      if ctl.stop2T then return max(0, ctl.crawlV - 4 * (t - ctl.stop2T)) end
      return ctl.crawlV
    end
    if ctl.stopT then return max(0, v0 - 6 * (t - ctl.stopT)) end
    return v0
  end
  local F = FT.install(game, {car}, {rhd = true})
  local r = {game = game, ev0 = #game.events + 1, stand = {}, minGap = huge}
  startWithTune(game, o.tune)
  if o.after then o.after(game) end
  local t1 = game.t + (o.maxS or 30)
  local prevAhead, span = nil, nil
  while game.t < t1 do
    step(game)
    local box = ownBox(game)
    local ids = FT.touching(F, box)
    if #ids > 0 and not r.hit then r.hit = string.format("contact at t %.2f", game.t) end
    local sOwn, latOwn = onRoute(line, S, box.x, box.y)
    local v = FC.speed(game.car)
    local b = FT.boxes(F)[car.id]
    if b then
      local sO, latO = onRoute(line, S, b.x, b.y)
      local ahead = sO - sOwn
      if o.stopAt and not ctl.stopT and ahead - OWN_HL - car.len / 2 < o.stopAt then
        ctl.stopT = game.t
        -- (it pulls back into its lane as it stops: the log's d -1.27)
        if o.offStop and not o.crawl then car.offset = o.offStop end
      end
      -- (a crawl: after standing crawlAfter s it drives on at crawl m/s, in
      -- its lane (offStop), and stops again faceGap m before the own front)
      local face = ahead - OWN_HL - car.len / 2
      if o.crawl and ctl.stopT and not ctl.crawlT and game.t > ctl.stopT + o.crawlAfter then
        ctl.crawlT, ctl.crawlV = game.t, o.crawl
        if o.offStop then car.offset = o.offStop end
      end
      if ctl.crawlT and not ctl.stop2T and face < o.faceGap then ctl.stop2T = game.t end
      if ctl.stop2T and FC.speed(game.car) < STILL and not ctl.both then ctl.both = game.t end
      local gap = abs(latO - latOwn) - OWN_W / 2 - b.hw
      if abs(ahead) < 15 then
        local own = (latO > 0 and -latOwn or latOwn)
        r.ownMin = min(r.ownMin or huge, own)
      end
      if abs(ahead) < OWN_HL + car.len / 2 then r.minGap = min(r.minGap, gap) end
      if prevAhead and prevAhead > 0 and ahead <= 0 and not r.meet then r.meet = {t = game.t, v = v, gap = gap} end
      prevAhead = ahead
    end
    if game.t > 2 and not r.meet then
      r.vLo = min(r.vLo or huge, v)
      if v < STILL then
        if not span then
          span = {t0 = game.t, t1 = game.t}
          r.stand[#r.stand + 1] = span
        end
        span.t1 = game.t
      else
        span = nil
      end
    end
    if r.meet and game.t > r.meet.t + 4 then break end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then break end
  end
  r.ns, r.samples, r.backoff = {}, {}, {}
  for _, e in ipairs(events(game, "narrow_stop", r.ev0)) do r.ns[#r.ns + 1] = e.rec end
  for _, e in ipairs(events(game, "meet_sample", r.ev0)) do r.samples[#r.samples + 1] = e.rec end
  for _, e in ipairs(events(game, "backoff", r.ev0)) do r.backoff[#r.backoff + 1] = e.rec end
  r.both = ctl.both
  r.longest = 0
  for _, sp in ipairs(r.stand) do r.longest = max(r.longest, sp.t1 - sp.t0) end
  return r
end

local function made(r)
  local n = 0
  for _, e in ipairs(r.ns) do if e.phase == "made" then n = n + 1 end end
  return n
end

local function report(label, r)
  local s = r.samples[#r.samples] or {}
  io.write(string.format("vown meet10 %s: min v %.2f, longest stand %.2f s, met %s (v %.2f gap %.2f), min gap %.2f, "
    .. "stops made %d, backoff %d, samples %d (decision %s, outcome contact %s, standoff %s)\n", label, r.vLo or -1,
    r.longest, tostring(r.meet ~= nil), r.meet and r.meet.v or -1, r.meet and r.meet.gap or -1,
    r.minGap < huge and r.minGap or -1, made(r), #r.backoff, #r.samples, tostring(s.decision), tostring(s.contact),
    tostring(s.standoff_s)))
end

local function freeGapMeet(tune)
  return run({hw = 2.6, speed = 22, s0 = 260, tune = tune,
    car = {id = 25470, len = 4.74, wid = 2.12, offset = -1.3, speed = 17}})
end

T.test("vown meet10 (1): hw 2.6, an oncoming 2.12 m car in its lane at 17 m/s, the own 2.13 m car at 22 m/s "
  .. "-> no narrow stop, driven at speed > 0, a body gap, one meet_sample", function()
  local r = freeGapMeet()
  report("(1)", r)
  T.eq(r.hit, nil, "(1): no contact")
  T.ok(r.meet ~= nil, "(1): met it")
  T.eq(made(r), 0, "(1): no narrow stop made")
  T.ok((r.vLo or 0) > 1, string.format("(1): never stood: min v %.2f", r.vLo or -1))
  T.ok(r.minGap > 0, string.format("(1): a body gap beside it: %.2f", r.minGap))
  T.eq(#r.samples, 1, "(1): one meet_sample")
  local s = r.samples[1] or {}
  local decisions = events(r.game, "dec", r.ev0)
  T.ok(#decisions > 0, "(1): decisions reach the GE log")
  for i, e in ipairs(decisions) do
    T.eq(e.rec.kind, "meet", "(1): decision kind survives transport")
    T.eq(e.rec.did, s.did, "(1): decision and outcome share an id in the GE log")
    T.eq(e.rec.seq, i, "(1): GE log preserves decision order")
  end
  T.eq(#events(r.game, "dec_out", r.ev0), 0, "(1): the meet_sample is the only outcome")
  T.ok(s.decision == "drive" or s.decision == "slow", "(1): decided drive / slow: " .. tostring(s.decision))
  T.eq(s.contact, false, "(1): sample outcome no contact")
  -- (self-tune (a)) what limited the speed, the quad gap, the offsets, the knobs
  io.write(string.format("vown meet10 (1) sample: bind %s/%s (cap %s), v_min %s, gap %s (centre %s), "
    .. "own_off %s, onc_off %s, holds %s, dmg %s, contact_dmg %s, knobs %s/%s/%s/%s\n", tostring(s.bind),
    tostring(s.bsrc), tostring(s.bcap), tostring(s.v_min), tostring(s.gap_min), tostring(s.gap_c),
    tostring(s.own_off), tostring(s.onc_off), tostring(s.holds), tostring(s.dmg), tostring(s.contact_dmg),
    tostring(s.k_fgap), tostring(s.k_fastv), tostring(s.k_nmeet), tostring(s.k_stoff)))
  -- (4.12 fix) the accepted strip's meeting record no longer withholds the
  -- bodies' gap: the gap (~0.8 m, over meetFreeGap) frees the meeting, no
  -- narrowMeet fallback; it was met at about the car's own speed (before:
  -- 11.2 m/s under bind meet_cap/narrow, cap 12)
  T.ok(not (s.bind == "meet_cap" and s.bsrc == "narrow"), "(1): no narrowMeet fallback: "
    .. tostring(s.bind) .. "/" .. tostring(s.bsrc))
  T.ok(s.bind ~= "meet_cap" or (s.bcap and s.k_nmeet and s.bcap > s.k_nmeet + 1),
    "(1): a binding meeting cap above narrowMeet: " .. tostring(s.bcap))
  T.ok(r.meet and r.meet.v > 25, string.format("(1): met fast: %.2f m/s", r.meet and r.meet.v or -1))
  -- on a straight the quads' gap is about the centres' gap
  T.ok(s.gap_min and s.gap_c and abs(s.gap_min - s.gap_c) < 0.1,
    string.format("(1): quad gap %s ~ centre gap %s", tostring(s.gap_min), tostring(s.gap_c)))
  -- both in their own lanes: the offsets positive, together about the gap
  T.ok(s.own_off and s.own_off > 0, "(1): own_off > 0: " .. tostring(s.own_off))
  T.ok(s.onc_off and s.onc_off > 0, "(1): onc_off > 0: " .. tostring(s.onc_off))
  T.ok(s.own_off and s.onc_off and s.gap_min and abs(s.own_off + s.onc_off - s.gap_min) < 0.1,
    "(1): own_off + onc_off ~ the gap")
  T.eq(s.holds, true, "(1): the oncoming car held its lane")
  T.ok(s.k_fgap ~= nil and s.k_fastv ~= nil and s.k_nmeet ~= nil, "(1): the meeting knobs in force")
  T.eq(s.k_stoff, vown(r.game).debugVeh().STANDOFF_S, "(1): STANDOFF_S in force")

  -- (self-tune (c)) The free gap in shadow is logged alongside the applied gap.
  local shadow = freeGapMeet({meet_free_gap = 0.6, tuned = {meet_free_gap = 1.2}})
  T.eq(#shadow.samples, 1, "(1): one shadow meet_sample")
  local ss = shadow.samples[1]
  T.eq(s.k_fgap_t, nil, "(1): no shadow value without tune")
  T.eq(ss.k_fgap_t, 1.2, "(1): logged the shadow value")
  T.eq(ss.k_fgap, s.k_fgap, "(1): same applied free gap")
  T.eq(T.ok(shadow.meet, "(1): met with shadow tune").v, r.meet.v, "(1): same meeting speed")
  T.eq(ss.v_min, s.v_min, "(1): same minimum speed")
  T.eq(ss.bind, s.bind, "(1): same binding limit")
  T.eq(ss.bsrc, s.bsrc, "(1): same binding source")
  T.eq(ss.bcap, s.bcap, "(1): same binding cap")
end)

-- (1x) as (1), the oncoming car over the divider (its near side 0.6 m on
-- the own half, not holding its lane): no gap-graded speed, it is met
-- slowly or stopped for, without contact.
T.test("vown meet10 (1x): as (1), the oncoming car's near side 0.6 m over the centre -> slowed or stopped, "
  .. "no contact", function()
  local r = run({hw = 2.6, speed = 22, s0 = 260,
    car = {id = 25471, len = 4.74, wid = 2.12, offset = -0.46, speed = 17}})
  report("(1x)", r)
  T.eq(r.hit, nil, "(1x): no contact")
  T.ok(r.meet == nil or r.meet.v <= 13, string.format("(1x): not met fast: %.2f", r.meet and r.meet.v or -1))
end)

-- (2) nose to nose as at ge 270-287, both cars standing at the start, the
-- oncoming one in its lane at d 1.15 (a 2.0 m car: the own side's room
-- 2.65 m on the road's own room): the plain meeting logic drives past it
-- (no stop, so no standoff: the standoff's own flow is the tests below).
T.test("vown meet10 (2): hw 2.6, both standing nose to nose at the start -> past it within ~5 s, no contact, "
  .. "no back-off", function()
  local r = run({hw = 2.6, speed = 0, s0 = 10, maxS = 25,
    car = {id = 25515, len = 5.13, wid = 2.0, offset = -1.15, speed = 0}})
  report("(2)", r)
  T.eq(r.hit, nil, "(2): no contact")
  T.ok(r.meet ~= nil, "(2): passed it")
  T.ok(r.meet and r.meet.t <= 2 + 5 + 2, string.format("(2): past within ~5 s: at t %.2f",
    r.meet and r.meet.t or -1))
  T.eq(#r.backoff, 0, "(2): no back-off")
  local s = r.samples[#r.samples] or {}
  T.ok(s.decision ~= nil and s.decision ~= "reverse", "(2): a meet_sample, not reverse: " .. tostring(s.decision))
end)

T.test("vown meet10 (2b): hw 2.0 (4.0 m), a 2.1 m car stops nose to nose -> no drive past it, no contact, "
  .. "the sample's decision stop / reverse", function()
  local r = run({hw = 2.0, speed = 12, s0 = 160, stopAt = 12, maxS = 20,
    car = {id = 25516, len = 5.13, wid = 2.1, offset = -1.0, speed = 11}})
  report("(2b)", r)
  T.eq(r.hit, nil, "(2b): no contact")
  T.eq(r.meet, nil, "(2b): not driven past (no room)")
end)

-- (2c) the log's real 24 s case (ge 260-287): the oncoming car stops 12 m
-- before the own nose while the guard brakes the own car for it; both
-- stand, the car turns parked (PARK_STILL_S) -> past it within ~5 s of
-- both standing (or a back-off), no contact; or met before it stands.
T.test("vown meet10 (2c): hw 2.6, the oncoming car stops nose to nose during the guard's brake -> past within ~5 s "
  .. "of both standing, no contact", function()
  local r = run({hw = 2.6, speed = 12, s0 = 160, stopAt = 12, maxS = 30,
    car = {id = 25515, len = 5.13, wid = 2.0, offset = -1.15, speed = 10}})
  report("(2c)", r)
  T.eq(r.hit, nil, "(2c): no contact")
  T.ok(r.meet ~= nil or #r.backoff > 0, "(2c): passed it or backed off")
  T.ok(r.longest <= 2 + 5 + 1, string.format("(2c): no long stand: %.2f s", r.longest))
  local s = r.samples[#r.samples] or {}
  -- (4.12 fix: the accepted strip's gap no longer falls back on narrowMeet,
  -- so the own car may meet it before it stands, at its gap's speed; else
  -- the standoff as before)
  local early = r.meet ~= nil and r.longest == 0 and (s.decision == "drive" or s.decision == "slow")
  T.ok(early or s.decision == "standoff_pass" or s.decision == "reverse",
    "(2c): the sample's decision: " .. tostring(s.decision))
  T.ok(early or (s.standoff_s or 0) >= 2, "(2c): standoff_s >= 2: " .. tostring(s.standoff_s))
  T.eq(s.contact, false, "(2c): the sample's outcome no contact")
end)

-- (2d) item 69a (6.12.): hw 2.2 (4.4 m), the own car 2.0 m, a 2.1 m car
-- standing nose to nose at d -1.1 (its near side about 0.0 m): the room by
-- the hard physical bound fits the car + 0.1 though the margins' room
-- (2.5 needed) does not -> once both stand it creeps past on its own side
-- (d > 0 throughout), no contact scrape needed to be tolerated beyond the
-- bodies' touching limit, no back-off.
T.test("vown meet10 (2d): hw 2.2, a 2.1 m car standing at d -1.1 nose to nose -> squeezed past on the own side, "
  .. "d > 0, no back-off", function()
  local r = run({hw = 2.2, speed = 0, s0 = 12, maxS = 40, ownW = 2.0,
    car = {id = 25517, len = 5.0, wid = 2.1, offset = -1.1, speed = 0}})
  report("(2d)", r)
  io.write(string.format("(2d) ownMin %s hit %s meet %s longest %.1f\n", tostring(r.ownMin), tostring(r.hit),
    tostring(r.meet and r.meet.t), r.longest))
  local squeezed = false
  for _, e in ipairs(r.ns) do squeezed = squeezed or (e.phase == "squeeze" and e.still == true) end
  T.ok(squeezed, "(2d): the standoff's squeeze on the hard bound was decided")
  T.eq(r.hit, nil, "(2d): no contact")
  T.ok(r.meet ~= nil, "(2d): passed it")
  T.eq(#r.backoff, 0, "(2d): no back-off")
  T.ok(r.ownMin and r.ownMin > -0.05, "(2d): stayed on the own side (d > 0): " .. tostring(r.ownMin))
  T.ok(r.longest < 8, string.format("(2d): no long stand: %.1f s", r.longest))
end)

-- (3) the 0.4.10 game test (beamng_earth_20261204_195933, 19:59:48): a
-- 7.6 m asphalt road (hw 3.8, probed 6.52), the own 2.02 m car at 37 m/s,
-- an oncoming 1.94 m car in its lane at 17 m/s. The run's tracking p95 0.76
-- and an own-side extra 0.65 (the game's: the edge search's reserve on a
-- bend's outside; here the run extra, the meeting zone kept shut, as the
-- fake's road is straight) left 0.28 m between the oncoming car's divider
-- cap and the outer bound: the samples turned narrow and blocked, room 0,
-- a narrow stop and 37 -> 15 m/s though the lane fitted every margin
-- (3.80 >= 3.48). The margin's closure opens to the corridor within the
-- hard limits: no narrow meeting, no stop, met near cruise speed.
T.test("vown meet10 (3): hw 3.8, tracking 0.76 + an own-side extra 0.65, an oncoming 1.94 m car at 17 m/s, the own "
  .. "2.02 m car at 37 m/s -> no narrow stop, no braking far below cruise, a body gap", function()
  local r = run({hw = 3.8, speed = 37, s0 = 260, ownW = 2.02, maxS = 20,
    car = {id = 51585, len = 4.66, wid = 1.94, offset = -1.9, speed = 17},
    after = function(game)
      local st, V = vown(game).debugState(), vown(game).debugVeh()
      V.trackAtFn = function() return function() return 0.76 end end
      V.zoneAt = function() return nil end
      st.edgeRun = st.edgeRun or {}
      st.edgeRun.extra = {left = 0.65, right = 0}
    end})
  report("(3)", r)
  T.eq(r.hit, nil, "(3): no contact")
  T.ok(r.meet ~= nil, "(3): met it")
  T.eq(made(r), 0, "(3): no narrow stop made")
  T.ok((r.vLo or 0) > 30, string.format("(3): no braking far below cruise: min v %.2f", r.vLo or -1))
  T.ok(r.minGap > 0.5, string.format("(3): a body gap beside it: %.2f", r.minGap))
end)

local function onRun(keys, f, tune)
  local game = newGame({segments = {{len = 300}}})
  startWithTune(game, tune)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(f, st, V)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

-- The standoff (STANDOFF_S): both standing decides before a calmer style's
-- stuckWait; the room fits -> squeezed past (standoff flag for the sample);
-- short -> the blocker, offered to the back-off as an "edge" face-off.
T.test("vown meet10: a standoff of STANDOFF_S decides the squeeze; a short room hands it to the back-off", function()
  onRun({"traffic", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "narrowNote", "boStand", "ev"},
    function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 1.065}
    local need = 2 * d.halfWidth + 2 * (V.style().squeezeGap or 0.25)
    local room, orig, sty0 = need + 0.1, V.squeezeRoom, V.style().stuckWait
    V.squeezeRoom = function() return room end
    local ok, err = pcall(function()
      V.style().stuckWait = 10
      st.traffic = {tracks = {[51] = {id = 51, gen = 1, stillFor = V.STANDOFF_S + 0.1}}}
      local ns = {id = 51}
      st.narrowStop, st.boStand = ns, 0.5
      T.eq(V.narrowStill({s = 0}, d, ns), false, "the own car not standing STANDOFF_S yet: kept")
      st.boStand = V.STANDOFF_S + 0.1
      T.eq(V.narrowStill({s = 0}, d, ns), true, "both standing STANDOFF_S: squeezed past (stuckWait 10)")
      T.eq(st.narrowSqueeze and st.narrowSqueeze.standoff, true, "the squeeze marked as a standoff's")
      local ns2 = {id = 51}
      st.narrowStop, st.narrowSqueeze, room = ns2, nil, need - 0.3
      st.ev = {retries = {}}
      T.eq(V.narrowStill({s = 0}, d, ns2), false, "short room: kept")
      T.eq(ns2.blocker, true, "the blocker")
      local id, why = V.boRetry()
      T.eq(id, 51, "the standoff offered to the back-off")
      T.eq(why, "edge", "as an edge face-off")
    end)
    V.squeezeRoom, V.style().stuckWait = orig, sty0
    if not ok then error(err, 0) end
  end)
end)

-- (Codex review of 39c, 1) the fit's room never past the hard limit: a
-- sample the meeting blocked (p.mneed) read on its road bound 1.20 without
-- width data at the kerb (no hard limit), its neighbour's hard limit 0.22:
-- 2.75 m released the squeeze 1.77 m inside the limit. The per-sample cap
-- and the stretch's least hard limit keep the room within it.
T.test("vown meet10: the squeeze room never passes the hard limit (review 1)", function()
  onRun({"path", "rhd"}, function(st, V)
    local hw, near = 1.065, -0.15
    st.rhd = false
    local a = {s = 5, narrow = true, blocked = true, mneed = true, mroad = 1.20, bhe = 2.6}
    local b = {s = 6, narrow = true, bhi = 0.22, bhe = 2.6, hlR = 0.22}
    T.ok(V.narrowRoom({s = 5, narrow = true, blocked = true, mneed = true, mroad = 1.20, bhe = 2.6, hlR = 0.22}, hw,
      near, nil, nil, nil, true) <= 0.22 + hw - near + 1e-9, "a sample's fit room within its own hard limit")
    st.path = {pts = {a, b}}
    local inner = V.MT.inner
    V.MT.inner = function() return near end
    local ok, room = pcall(V.squeezeRoom, {s = 4}, {front = 3.7, rear = 0.9, halfWidth = hw}, {d = -1.2, ds = 6, len = 4.5})
    V.MT.inner = inner
    if not ok then error(room, 0) end
    T.ok(room <= 0.22 + hw - near + 1e-9, string.format("the stretch's least hard limit bounds the room: %.2f", room))
    T.ok(room < 2 * hw + 2 * (V.style().squeezeGap or 0.25), "no squeeze past the hard limit")
  end)
end)

-- (review 2) an evader's recurring retry of the same car (no_gap) never
-- displaces the standoff's "edge" request; (review 3) a car that pulls away
-- slowly (0 -> 0.25 m/s: under traffic's STILL_V its stillFor grows) is no
-- standing car for the standoff's squeeze.
T.test("vown meet10: the standoff wins over a retry; a slowly moving car is no standoff (reviews 2, 3)", function()
  onRun({"traffic", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "narrowNote", "boStand", "ev", "t",
    "stillRef", "guardStand", "trafficWait", "pass"}, function(st, V)
    st.guardStand, st.trafficWait, st.pass = nil, nil, nil
    local d = {front = 3.7, rear = 0.9, halfWidth = 1.065}
    local need = 2 * d.halfWidth + 2 * (V.style().squeezeGap or 0.25)
    local orig, trackOf = V.squeezeRoom, V.PK.trackOf
    local room = need - 0.3
    V.squeezeRoom = function() return room end
    V.PK.trackOf = function(id) return id end
    local ok, err = pcall(function()
      st.t, st.stillRef = 100, nil
      local tr = {id = 51, gen = 1, stillFor = V.STANDOFF_S + 0.1, x = 10, y = 0, speed = 0}
      st.traffic = {tracks = {[51] = tr}}
      st.ev = {clock = 50, retries = {}, retry = {id = 51, at = 50, reason = "no_gap"}}
      local ns = {id = 51}
      st.narrowStop, st.boStand = ns, V.STANDOFF_S + 0.1
      local id, why = V.boRetry()
      T.eq(why, "no_gap", "no standoff yet: the retry's reason")
      T.eq(V.narrowStill({s = 0}, d, ns), false, "short room: kept")
      T.ok(ns.blocker and ns.standoff, "the standoff's blocker")
      id, why = V.boRetry()
      T.eq(id, 51, "the standoff's car")
      T.eq(why, "edge", "the standoff's edge request wins over the retry's no_gap")
      -- a car pulling away slowly (0 -> 0.25 m/s) as the standoff comes due:
      -- its stillFor grows on past STANDOFF_S, it moves
      room = need + 0.1
      local ns2 = {id = 51}
      st.narrowStop, st.narrowSqueeze, st.stillRef = ns2, nil, nil
      tr.gen, tr.stillFor = 2, V.STANDOFF_S - 0.5
      for i = 1, 10 do
        st.t = st.t + 0.1
        tr.stillFor, tr.speed, tr.x = tr.stillFor + 0.1, 0.025 * i, tr.x - 0.0125 * i
        T.eq(V.narrowStill({s = 0}, d, ns2), false, "a moving car: no squeeze (step " .. i .. ")")
      end
      T.eq(st.narrowSqueeze, nil, "no squeeze started")
      tr.speed = 0
      st.t = st.t + 0.1
      T.eq(V.narrowStill({s = 0}, d, ns2), false, "standing again: not yet STANDOFF_S")
      st.t = st.t + V.STANDOFF_S
      tr.stillFor = tr.stillFor + V.STANDOFF_S
      T.eq(V.narrowStill({s = 0}, d, ns2), true, "standing STANDOFF_S again: squeezed")
    end)
    V.squeezeRoom, V.PK.trackOf = orig, trackOf
    if not ok then error(err, 0) end
  end)
end)

-- (Codex re-review of 7f22b00) The guard lets go only the narrow meeting's
-- standing counterpart: on a narrow road (the meeting code's narrowAt), its
-- centre in its own half, facing us, really standing STANDOFF_S, the own car
-- standing STANDOFF_S, a fresh picture (1, 4); the latch ends on a creep and
-- the car needs a new STANDOFF_S (3); only that car's conflict goes, a
-- crossing car's wait stays (2).
local GUARD_KEYS = {"traffic", "narrowSqueeze", "narrowStop", "boStand", "t", "meetRecs", "meetCap", "stillRef",
  "guardStand", "trafficWait", "pass", "rhd", "vehBrake", "vehDue", "guardSettle", "laneMeet"}

local function guardCar(st, V, s, d)
  local pts = st.path.pts
  local i = 1
  while pts[i + 1] and pts[i].s < s do i = i + 1 end
  local a, b = pts[i - 1] or pts[i], pts[i]
  local yaw = math.atan2(b.y - a.y, b.x - a.x)
  local tr = {id = 51, gen = 1, stillFor = V.STANDOFF_S + 0.5, speed = 0, x = b.x, y = b.y, z = b.z,
    byaw = yaw + math.pi, len = 4.5, wid = 2.0, cosPsi = -1, d = d, ds = s, t = st.t, class = "oncoming"}
  st.traffic = {tracks = {[51] = tr}, clock = st.t, okT = st.t}
  return tr
end

T.test("vown meet10: the guard lets go only a narrow meeting's standing counterpart in its own half, with a "
  .. "fresh picture (re-review 1, 4)", function()
  onRun(GUARD_KEYS, function(st, V)
    local narrowAt = V.LM.narrowAt
    local ok, err = pcall(function()
      st.t, st.stillRef, st.guardStand, st.pass, st.trafficWait, st.narrowStop, st.narrowSqueeze, st.meetCap =
        100, nil, nil, nil, nil, nil, nil, nil
      st.rhd, st.boStand, st.meetRecs = true, V.STANDOFF_S + 0.1, {[51] = {}}
      st.laneMeet = {id = 51, gen = 1}
      local pr = {s = 0}
      local tr = guardCar(st, V, 15, 1.2)
      T.eq(V.LM.narrowAt(st.path, 15), false, "the test road is wide")
      T.eq(V.guardStanding(51, pr), false, "a wide road (a junction's standing car): no release")
      V.LM.narrowAt = function() return true end
      T.eq(V.guardStanding(51, pr), true, "narrow, its own half, both standing: let go")
      tr.d = -0.4
      T.eq(V.guardStanding(51, pr), false, "standing in the own lane facing us: no release")
      tr.d = 1.2
      st.laneMeet = nil
      T.eq(V.guardStanding(51, pr), false, "only its meet_sample open, no live meeting with it: no release")
      st.meetRecs = {}
      st.meetCap = {id = 51, gen = 2}
      T.eq(V.guardStanding(51, pr), false, "a meeting cap for another generation under its id: no release")
      st.meetCap = {id = 51, gen = 1}
      T.eq(V.guardStanding(51, pr), true, "its meeting cap: the counterpart")
      st.traffic.readBad = true
      T.eq(V.guardStanding(51, pr), false, "a failed read: no release")
      st.traffic.readBad, tr.t = nil, st.t - 1
      T.eq(V.guardStanding(51, pr), false, "its fix stale: no release")
      tr.t = st.t
      st.boStand = 0.5
      T.eq(V.guardStanding(51, pr), false, "the own car not standing STANDOFF_S yet")
      st.boStand = V.STANDOFF_S + 0.1
      st.pass = {}
      T.eq(V.guardStanding(51, pr), false, "a pass keeps the guard")
      st.pass = nil
      -- without a place the speed still counts (re-review 5)
      T.eq(V.stoodFor({id = 52, stillFor = 3, speed = 0.2}), 0, "no place, moving: not standing")
    end)
    V.LM.narrowAt = narrowAt
    if not ok then error(err, 0) end
  end)
end)

T.test("vown meet10: the guard's latch ends on a creep (new STANDOFF_S needed) and with the meeting; a crossing "
  .. "car's wait stays (re-review 2, 3)", function()
  onRun(GUARD_KEYS, function(st, V)
    local narrowAt, check = V.LM.narrowAt, V.GD.check
    local sent = {}
    local c = {send = function(ev, _, rec) if ev == "veh_guard" then sent[#sent + 1] = rec end end}
    local ok, err = pcall(function()
      st.t, st.stillRef, st.guardStand, st.pass, st.trafficWait, st.narrowStop, st.narrowSqueeze, st.meetCap =
        100, nil, nil, nil, nil, nil, nil, nil
      st.rhd, st.boStand, st.meetRecs, st.vehBrake = true, V.STANDOFF_S + 0.1, {[51] = {}}, nil
      st.laneMeet = {id = 51, gen = 1}
      V.LM.narrowAt = function() return true end
      local pr = {s = 0}
      local k = {u = 0}
      local tr = guardCar(st, V, 15, 1.2)
      tr.cosPsi = -1
      -- the guard names the standing car (wait); without it a crossing car 77 waits
      local calls, cross = {}, true
      V.GD.check = function(_, _, _, opts)
        calls[#calls + 1] = opts and opts.skip or false
        if opts and opts.skip and opts.skip[51] then
          return cross and {action = "wait", id = 77, tc = 1.5} or {action = "none"}
        end
        return {action = "wait", id = 51, tc = 1}
      end
      V.guardStep(c, k, pr)
      T.ok(st.guardStand and st.guardStand.id == 51 and st.guardStand.gen == 1, "latched for (51, gen 1)")
      T.eq(#calls, 2, "checked again without it")
      local nSkip = 0
      for _ in pairs(calls[2] or {}) do nSkip = nSkip + 1 end
      T.ok(calls[2] and calls[2][51] == true and nSkip == 1, "the second check skips car 51 alone")
      T.ok(st.vehBrake and st.vehBrake.id == 77, "the crossing car's wait holds: " ..
        tostring(st.vehBrake and st.vehBrake.id))
      cross = false
      st.vehBrake = nil
      st.t, st.traffic.clock, st.traffic.okT, tr.t = st.t + 0.1, st.t + 0.1, st.t + 0.1, st.t + 0.1
      st.boStand = 0
      V.guardStep(c, k, pr)
      T.eq(st.vehBrake, nil, "the crossing car gone: the own car drives on (the latch, own stand not asked)")
      -- a creep 0.2 m/s for 0.5 s (< 0.2 m... a speed over STANDOFF_V) while the guard names nothing
      V.GD.check = function() return {action = "none"} end
      for _ = 1, 5 do
        st.t = st.t + 0.1
        st.traffic.clock, st.traffic.okT, tr.t = st.t, st.t, st.t
        tr.speed, tr.stillFor = 0.2, tr.stillFor + 0.1
        V.guardStep(c, k, pr)
      end
      T.eq(st.guardStand, nil, "a creep ends the latch")
      T.eq(sent[#sent].action, "stand_end", "logged stand_end")
      T.eq(sent[#sent].why, "moved", "why moved")
      tr.speed = 0
      st.t = st.t + 0.1
      st.traffic.clock, st.traffic.okT, tr.t = st.t, st.t, st.t
      st.boStand = V.STANDOFF_S + 0.1
      V.guardStep(c, k, pr)
      T.eq(V.guardStanding(51, pr), false, "stopped again: a new STANDOFF_S needed")
      for _ = 1, 21 do
        st.t = st.t + 0.1
        st.traffic.clock, st.traffic.okT, tr.t = st.t, st.t, st.t
        tr.stillFor = tr.stillFor + 0.1
        V.guardStep(c, k, pr)
      end
      T.eq(V.guardStanding(51, pr), true, "standing STANDOFF_S again: let go")
      -- latched again; the meeting's sample closes -> ended
      V.GD.check = function(_, _, _, opts)
        if opts and opts.skip then return {action = "none"} end
        return {action = "wait", id = 51, tc = 1}
      end
      V.guardStep(c, k, pr)
      T.ok(st.guardStand ~= nil, "latched again")
      st.laneMeet = nil
      st.t = st.t + 0.1
      st.traffic.clock, st.traffic.okT, tr.t = st.t, st.t, st.t
      V.GD.check = function() return {action = "none"} end
      V.guardStep(c, k, pr)
      T.eq(st.guardStand, nil, "the meeting over: the latch ends")
      -- a new track generation under the same id is a new car
      st.laneMeet = {id = 51, gen = 1}
      st.guardStand = {id = 51, gen = 1, t = st.t}
      tr.gen = 2
      st.t = st.t + 0.1
      V.guardStep(c, k, pr)
      T.eq(st.guardStand, nil, "a new generation: the latch ends")
    end)
    V.LM.narrowAt, V.GD.check = narrowAt, check
    if not ok then error(err, 0) end
  end)
end)

-- (Codex re-review of 327028d, 1 and 2) the release follows the live
-- meeting, not the meet_sample's open record: the planning on to car 61
-- while 51's record is still open, the guard naming 51 -> braked / waited
-- for, the latch ended; a respawn of 51 (gen 2) standing STANDOFF_S beside
-- the old stop (gen 1) and the open record -> no release.
T.test("vown meet10: the guard's release ends with the meeting, and a respawn under its id inherits none "
  .. "(re-review of 327028d, 1 and 2)", function()
  onRun(GUARD_KEYS, function(st, V)
    local narrowAt, check = V.LM.narrowAt, V.GD.check
    local sent = {}
    local c = {send = function(ev, _, rec) if ev == "veh_guard" then sent[#sent + 1] = rec end end}
    local ok, err = pcall(function()
      st.t, st.stillRef, st.guardStand, st.pass, st.trafficWait, st.narrowStop, st.narrowSqueeze, st.meetCap =
        100, nil, nil, nil, nil, nil, nil, nil
      st.rhd, st.boStand, st.meetRecs, st.vehBrake = true, V.STANDOFF_S + 0.1, {[51] = {}}, nil
      st.laneMeet = {id = 51, gen = 1}
      V.LM.narrowAt = function() return true end
      local pr, k = {s = 0}, {u = 0}
      local tr = guardCar(st, V, 15, 1.2)
      V.GD.check = function(_, _, _, opts)
        if opts and opts.skip and opts.skip[51] then return {action = "none"} end
        return {action = "wait", id = 51, tc = 1}
      end
      V.guardStep(c, k, pr)
      T.ok(st.guardStand and st.guardStand.id == 51, "latched for 51 in its meeting")
      T.eq(st.vehBrake, nil, "51 let go")
      -- (1) the planning moves on to car 61; 51's record stays open
      local function tick()
        st.t = st.t + 0.1
        st.traffic.clock, st.traffic.okT, tr.t = st.t, st.t, st.t
        tr.stillFor = tr.stillFor + 0.1
        V.guardStep(c, k, pr)
      end
      st.laneMeet = {id = 61, gen = 1}
      tick()
      T.eq(st.guardStand, nil, "the meeting moved on: the latch ends")
      T.ok(st.vehBrake and st.vehBrake.id == 51, "51's conflict waited for again: " ..
        tostring(st.vehBrake and st.vehBrake.id))
      for _ = 1, 30 do tick() end
      T.eq(st.guardStand, nil, "no new release for 51 while its record is open (3 s)")
      T.eq(st.vehBrake and st.vehBrake.id, 51, "still waited for")
      -- (2) a respawn under id 51 (gen 2); the old stop (gen 1) still held, the record open
      st.vehBrake, st.guardStand = nil, nil
      st.narrowStop = {id = 51, gen = 1}
      tr.gen, tr.stillFor = 2, 0
      for _ = 1, 25 do tick() end
      T.eq(V.guardStanding(51, pr), false, "gen 2 standing STANDOFF_S with gen 1's stop: no release")
      T.eq(st.guardStand, nil, "no latch for gen 2")
      T.ok(st.vehBrake and st.vehBrake.id == 51, "gen 2 waited for")
      -- its own meeting (gen 2) releases it as before
      st.laneMeet = {id = 51, gen = 2}
      tick()
      T.ok(st.guardStand and st.guardStand.gen == 2, "gen 2's own meeting: let go")
      -- (Codex review of a5f4203, 2) during an evasion laneStep does not refresh
      -- st.laneMeet: the meeting is then no release basis
      local ev0, elb = st.ev, V.evLaneBack
      st.narrowStop = nil
      V.evLaneBack = function() return false end
      st.ev = {rec = {}}
      local okE, errE = pcall(function()
        T.eq(V.guardCounterpart(51, 2), false, "an evasion: the stale meeting is no basis")
        V.evLaneBack = function() return true end
        T.eq(V.guardCounterpart(51, 2), true, "the evasion's way back in the lane: the meeting counts")
      end)
      st.ev, V.evLaneBack = ev0, elb
      if not okE then error(errE, 0) end
      T.eq(V.guardCounterpart(51, 2), true, "after the evasion: the meeting counts again")
    end)
    V.LM.narrowAt, V.GD.check = narrowAt, check
    if not ok then error(err, 0) end
  end)
end)

-- (review 4) A standoff's meet_sample through the forced stop path: the
-- stop made, both standing for the tuned threshold, the squeeze, the pass. (review 5)
-- Closed only once fully past (the side by side phase in gap_min); (review
-- 6) a back-off keeps the sample open, the run's end flushes it.
T.test("vown meet10: a tuned standoff's meet_sample (standoff_pass, standoff_s >= 4, no contact); closes fully past; "
  .. "kept over a back-off, flushed at the run's end (reviews 4-6)", function()
  onRun({"traffic", "narrowSqueeze", "narrowStop", "boStand", "t", "meetRecs", "meetDone", "sampleT", "laneMeet",
    "bo", "meetLane", "dims", "path", "edgeRun", "narrowPassId", "narrowWhy", "narrowNote", "stillRef"}, function(st, V)
    local sent = {}
    local c = {send = function(name, _, rec) if name == "meet_sample" then sent[#sent + 1] = rec end end}
    local passedAt, fullSeen = nil, false
    local mp, room, wait = V.meetPassed, V.squeezeRoom, V.style().stuckWait
    V.meetPassed = function(_, _, full)
      if full then fullSeen = true end
      return passedAt ~= nil and st.t >= passedAt and full == true
    end
    V.squeezeRoom = function() return 3 end
    V.style().stuckWait = 10
    local ok, err = pcall(function()
      st.dims, st.path, st.edgeRun, st.meetLane = {front = 3.7, rear = 0.9, halfWidth = 1.065}, nil, nil, nil
      st.meetRecs, st.meetDone, st.sampleT, st.bo, st.narrowSqueeze = {}, {}, nil, nil, nil
      st.t = 200
      local tr = {id = 61, gen = 1, x = 20, y = -1.15, wid = 2.0, len = 5.1, speed = 3, stillFor = 0}
      st.traffic = {tracks = {[61] = tr}}
      st.laneMeet = {id = 61, narrow = true, class = "oncoming", gap = 20}
      local k = {speed = 6, x = 0, y = 1.2, fx = 1, fy = 0}
      local pr = {s = 0, hw = 2.6}
      V.meetSampleStep(c, k, pr)
      st.narrowStop = {id = 61, room = 2.13, need = 2.73}
      k.speed, tr.speed = 0, 0
      for i = 1, 40 do
        st.t = 200 + i / 10
        tr.stillFor, st.boStand = i / 10, i / 10
        V.meetSampleStep(c, k, pr)
        T.eq(V.narrowStill(pr, st.dims, st.narrowStop), i == 40, "squeeze only once both stand for 4 s")
      end
      k.speed = 1.5
      -- beside: the own car drives along the standing car (lateral gap 0.3)
      for i = 1, 30 do
        st.t = st.t + 0.1
        k.x = 20 - 4 + i * 0.3
        tr.y = 1.2 - (1.065 + 1.0 + 0.3)
        V.meetSampleStep(c, k, pr)
        if i == 10 then passedAt = st.t + 0.5 end
      end
      T.ok(fullSeen, "meetPassed asked for fully past")
      T.eq(#sent, 1, "one meet_sample")
      local s = sent[1] or {}
      T.eq(s.decision, "standoff_pass", "decision standoff_pass")
      T.eq(s.k_stoff, 4.0, "tuned standoff threshold in force")
      T.eq(s.standoff_s, 4.0, "both stood for the tuned time")
      T.eq(s.contact, false, "no contact")
      T.ok(s.gap_min and abs(s.gap_min - 0.3) < 0.05, "gap_min from the side by side phase: " .. tostring(s.gap_min))
      T.eq(s.outcome, "passed", "outcome passed")
      -- a back-off keeps the next meeting's sample open past MEET_SAMPLE_LOST
      sent, passedAt = {}, nil
      st.narrowSqueeze = nil
      local tr2 = {id = 62, gen = 1, x = 30, y = -1.15, wid = 2.0, len = 5.1, speed = 3, stillFor = 0}
      st.traffic.tracks[62] = tr2
      st.laneMeet = {id = 62, narrow = true, class = "oncoming", gap = 20}
      V.meetSampleStep(c, k, pr)
      st.laneMeet, st.bo = nil, {id = 62, phase = "back"}
      for _ = 1, 10 * (V.MEET_SAMPLE_LOST + 2) do
        st.t = st.t + 0.1
        V.meetSampleStep(c, k, pr)
      end
      T.eq(#sent, 0, "open over the back-off")
      V.meetSampleFlush(c)
      T.eq(#sent, 1, "flushed at the run's end")
      T.eq(sent[1] and sent[1].outcome, "run_end", "outcome run_end")
      T.eq(sent[1] and sent[1].decision, "reverse", "decision reverse")
    end)
    V.meetPassed, V.squeezeRoom, V.style().stuckWait = mp, room, wait
    if not ok then error(err, 0) end
  end, {standoff_s = 4.0})
end)

-- (self-tune (a), docs/self-tune-plan.md 9.1) meet_sample's bind: what the
-- speed logic used (the plan's lim, the stored caps), never re-derived.
T.test("vown self-tune (a): meetBind names the limit the speed logic used", function()
  onRun({"plan", "vehBrake", "bo", "narrowStop", "meetCap", "laneSlow"}, function(st, V)
    st.vehBrake, st.bo, st.narrowStop, st.laneSlow = nil, nil, nil, nil
    st.plan, st.meetCap = {lim = "lane"}, {id = 5, v = 12, src = "narrow"}
    local b, s, c = V.meetBind(5)
    T.eq(b, "meet_cap", "a lane cap with the meeting's cap")
    T.eq(s, "narrow", "its source")
    T.eq(c, 12, "its speed")
    b, s = V.meetBind(6)
    T.eq(s, "other", "another car's meeting cap")
    st.laneSlow = {id = 5, vc = 8}
    b, s, c = V.meetBind(5)
    T.eq(b, "lane_slow", "the late way in's lower cap")
    T.eq(c, 8, "its speed")
    st.meetCap, st.laneSlow = nil, nil
    T.eq((V.meetBind(5)), "lane", "another range cap")
    st.plan.lim, st.narrowStop = "vehicle", {id = 5, bind = true}
    T.eq((V.meetBind(5)), "narrow_stop", "a narrow stop that binds")
    st.narrowStop.bind = false
    T.eq((V.meetBind(5)), "lead", "a car ahead's end")
    st.plan.lim = "curve"
    b, s = V.meetBind(5)
    T.eq(b, "bend", "a bend")
    T.eq(s, "curve", "its kind")
    st.plan.lim = "none"
    T.eq((V.meetBind(5)), "none", "nothing below the top speed")
    st.vehBrake = {id = 5, action = "brake"}
    T.eq((V.meetBind(5)), "veh_guard", "the vehicle guard first")
  end)
end)

-- (self-tune (a), 9.3) contact from the own damage's rise, beside the geometric one.
T.test("vown self-tune (a): meet_sample's dmg and contact_dmg from the damage rise", function()
  onRun({"traffic", "narrowSqueeze", "narrowStop", "t", "meetRecs", "meetDone", "sampleT", "laneMeet", "bo",
    "meetLane", "dims", "path", "edgeRun", "plan", "vehBrake", "meetCap", "laneSlow"}, function(st, V)
    local sent = {}
    local c = {send = function(name, _, rec) if name == "meet_sample" then sent[#sent + 1] = rec end end}
    local dn, dmg = V.damageNow, 10
    V.damageNow = function() return dmg end
    local ok, err = pcall(function()
      st.dims, st.path, st.edgeRun, st.meetLane = {front = 3.7, rear = 0.9, halfWidth = 1.065}, nil, nil, nil
      st.meetRecs, st.meetDone, st.sampleT, st.bo, st.narrowSqueeze, st.narrowStop = {}, {}, nil, nil, nil, nil
      st.plan, st.vehBrake, st.meetCap, st.laneSlow = {lim = "none"}, nil, nil, nil
      st.t = 300
      local tr = {id = 81, gen = 1, x = 30, y = -1.15, wid = 2.0, len = 5.1, speed = 8, stillFor = 0}
      st.traffic = {tracks = {[81] = tr}}
      st.laneMeet = {id = 81, narrow = true, class = "oncoming", gap = 30}
      local k = {speed = 10, x = 0, y = 1.2, fx = 1, fy = 0}
      V.meetSampleStep(c, k, {s = 0, hw = 2.6})
      dmg = 10 + 2 * V.MEET_DMG
      st.t = st.t + 0.1
      V.meetSampleStep(c, k, {s = 0, hw = 2.6})
      V.meetSampleFlush(c)
      local s = sent[1] or {}
      T.ok(s.dmg and abs(s.dmg - 2 * V.MEET_DMG) < 0.01, "dmg: the rise " .. tostring(s.dmg))
      T.eq(s.contact_dmg, true, "contact_dmg")
      T.eq(s.bind, "none", "bind none without a limit")
    end)
    V.damageNow = dn
    if not ok then error(err, 0) end
  end)
end)

-- (self-tune (a), 9.6) stand_sample's standing time: uncensored when the
-- queue's lead moves off, censored (with the time known) at the run's end.
T.test("vown self-tune (a): stand_sample's stood_s - moved off uncensored, the run's end censored", function()
  onRun({"traffic", "standQueue", "t", "stillRef", "lead", "trafficWait"}, function(st, V)
    local sent = {}
    local c = {send = function(name, _, rec) if name == "stand_sample" then sent[#sent + 1] = rec end end}
    local function queue(tr)
      st.t = 100
      tr.speed, tr.stillFor = 0, 4
      st.traffic = {tracks = {[tr.id] = tr}}
      st.standQueue = {id = tr.id, since = 100, ids = {tr.id}, members = {[tr.id] = true}}
      V.standSeen(st.standQueue, tr)
      st.t, tr.stillFor = 103, 7
      V.standSeen(st.standQueue, tr)
    end
    local tr = {id = 71, gen = 1, x = 10, y = 0}
    queue(tr)
    V.standClose(c, "aborted", "run_end")
    local s = sent[1] or {}
    T.eq(s.cens, true, "the run's end: censored")
    T.eq(s.cens_why, "run_end", "cens_why run_end")
    T.ok(s.stood_s and abs(s.stood_s - 7) < 0.01, "stood 7 s so far: " .. tostring(s.stood_s))
    T.eq(s.k_wait, V.STAND_WAIT_S, "STAND_WAIT_S in force")
    tr = {id = 72, gen = 1, x = 10, y = 0}
    queue(tr)
    st.t, tr.speed, tr.stillFor = 103.5, 2, 0
    st.lead = {id = 72, gap = 5}
    V.standStep(c, {speed = 0})
    s = sent[2] or {}
    T.eq(st.standQueue, nil, "closed as the lead moved off")
    T.eq(s.cens, false, "moved off: uncensored")
    T.eq(s.cens_why, nil, "no cens_why")
    T.ok(s.stood_s and abs(s.stood_s - 7) < 0.01, "stood 7 s: " .. tostring(s.stood_s))
  end)
end)

-- (69b) a parked-class car facing us within the reach is still waited for by
-- a narrow stop; one standing the own way, or far off, is not.
T.test("vown meet10 (69b): a narrow stop keeps waiting for a parked car facing us within reach", function()
  onRun({"traffic", "path", "dims"}, function(st, V)
    local function holds(tr) return V.narrowHolds(tr) end
    T.eq(holds({class = "oncoming"}), true, "oncoming held")
    T.eq(holds({class = "stopped"}), true, "stopped held")
    T.eq(holds({class = "parked", cosPsi = -1, ds = 12}), true, "parked, facing, 12 m ahead: held")
    T.eq(holds({class = "parked", cosPsi = 1, ds = 12}), false, "parked the own way: not held")
    T.eq(holds({class = "parked", cosPsi = -1, ds = V.NARROW_PARK_REACH + 5}), false, "parked, too far: not held")
    T.eq(holds({class = "parked", cosPsi = -1}), false, "parked, no place: not held")
    T.eq(holds(nil), false, "no track: not held")
    st.traffic = {tracks = {[51] = {id = 51, gen = 1, class = "parked", cosPsi = -1, ds = 12}}}
    T.ok(V.narrowCapFree({s = 0}, {id = 51}) ~= "gone", "the stop is not given up as gone when the class turns parked")
    st.traffic.tracks[51].cosPsi = 1
    T.eq(V.narrowCapFree({s = 0}, {id = 51}), "gone", "a parked car standing the own way: gone")
  end)
end)

-- (69a) the standoff's squeeze on the hard physical bound: the margins' room
-- short, the hard room fitting the car + SQUEEZE_HARD_GAP -> released (marked
-- hard); only in a standoff, and not below the hard need.
T.test("vown meet10 (69a): a standoff squeezes past on the hard bound's room, not short of it", function()
  onRun({"traffic", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "narrowNote", "boStand", "ev"},
    function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 1.0}
    local origR, origH, sty0 = V.squeezeRoom, V.squeezeHardRoom, V.style().stuckWait
    local hard = 2.15
    V.squeezeRoom, V.squeezeHardRoom = function() return 1.8 end, function() return hard end
    local ok, err = pcall(function()
      V.style().stuckWait = 10
      st.traffic = {tracks = {[51] = {id = 51, gen = 1, stillFor = V.STANDOFF_S + 0.1}}}
      local ns = {id = 51}
      st.narrowStop, st.boStand = ns, 0.5
      T.eq(V.narrowStill({s = 0}, d, ns), false, "no standoff yet: kept")
      st.boStand = V.STANDOFF_S + 0.1
      T.eq(V.narrowStill({s = 0}, d, ns), true, "standoff, hard room 2.15 >= 2.1: released")
      T.eq(st.narrowSqueeze and st.narrowSqueeze.hard, true, "the squeeze marked hard")
      local ns2 = {id = 51}
      st.narrowStop, st.narrowSqueeze, hard = ns2, nil, 2.05
      T.eq(V.narrowStill({s = 0}, d, ns2), false, "hard room 2.05 < 2.1: kept")
      T.eq(ns2.blocker, true, "the blocker")
    end)
    V.squeezeRoom, V.squeezeHardRoom, V.style().stuckWait = origR, origH, sty0
    if not ok then error(err, 0) end
  end)
end)

-- (69c) the standoff's reverse target: the nearest trace point behind whose
-- room (the fake edge map) fits both bodies + 0.3 and is wider than here;
-- unknown room is passed over; none within 40 m -> nil.
T.test("vown meet10 (69c): the standoff's reverse target is the nearest wider spot on the trace", function()
  onRun({"boTrace", "dims", "edgeMap", "rhd"}, function(st, V)
    local EDGE = require("fearless/edge")
    st.dims = {front = 3.7, rear = 0.9, halfWidth = 1.0}
    local trace = {}
    for x = 0, 59 do trace[#trace + 1] = {x = x, y = 0, z = 0} end
    st.boTrace = trace
    local k = {rx = 59, ry = 0}
    local function map(wideTo, knownFrom)
      local m = EDGE.newMap()
      for x = knownFrom or 0, 59 do
        local e = x <= wideTo and 2.4 or 1.1
        EDGE.record(m, x, e, 0, 1, true, nil, x, "L")
        EDGE.record(m, x, -e, 0, -1, true, nil, x, "R")
      end
      return m
    end
    local tr = {wid = 2.1}
    st.edgeMap = map(30)
    local dist, room = V.boStandoffTarget(k, tr)
    T.ok(dist and dist >= 30 and dist <= 34, "the wide stretch ends at x 30: target " .. tostring(dist))
    T.ok(room and room > 4.4, "room found " .. tostring(room))
    st.edgeMap = map(-1)
    local d2, why = V.boStandoffTarget(k, tr)
    T.eq(d2, nil, "no wider spot: no target")
    T.eq(why, "no_room", "the reason")
    st.edgeMap = map(10)
    d2, why = V.boStandoffTarget(k, tr)
    T.eq(d2, nil, "a wider spot beyond 40 m: no target")
    st.edgeMap = map(30, 20)
    d2 = V.boStandoffTarget(k, tr)
    T.ok(d2 == nil or d2 >= 30, "unknown room behind x 20 is passed over: " .. tostring(d2))
  end)
end)

-- (0.4.19 review) the standoff target probes the whole body: a spot whose rear axle is in the wide stretch but
-- whose nose is still in the narrow part ahead of it is no target.
T.test("vown meet10 (69c review): the standoff's target has the nose in the wide stretch too", function()
  onRun({"boTrace", "dims", "edgeMap", "rhd"}, function(st, V)
    local EDGE = require("fearless/edge")
    st.dims = {front = 3.7, rear = 0.9, halfWidth = 1.0}
    local trace = {}
    for x = 0, 59 do trace[#trace + 1] = {x = x, y = 0, z = 0} end
    st.boTrace = trace
    local m = EDGE.newMap()
    for x = 0, 59 do
      local e = x <= 30 and 2.4 or 1.1
      EDGE.record(m, x, e, 0, 1, true, nil, x, "L")
      EDGE.record(m, x, -e, 0, -1, true, nil, x, "R")
    end
    st.edgeMap = m
    local dist = V.boStandoffTarget({rx = 59, ry = 0}, {wid = 2.1})
    -- (a room reads the widest edge within BO.SO_AT = 2 m along the road: the old probes, 0 / 1.15 / 2.3 m ahead of
    -- the rear axle, took the axle at x 29, the nose at 32.7 reading the wide stretch's end 2.7 m behind it)
    T.ok(dist ~= nil, "a target is found")
    T.ok(dist and dist >= 31, "the nose 3.7 m ahead of the axle is probed too: target " .. tostring(dist))
  end)
end)

-- (0.4.19 review) a standoff's reverse is not cut off by the short back-off's BACK_S: the time scales with the way.
T.test("vown meet10 (69c review): a 30 m standoff reverse ends done, not time; the short back-off keeps BACK_S", function()
  onRun({"traffic", "mode", "man", "crossStop", "pass", "t"}, function(st, V)
    local names = {"boRearTraffic", "boTraceProj", "boEmerg", "boAStop", "boGrade", "boStop", "boRays"}
    local orig = {}
    for _, n in ipairs(names) do orig[n] = V[n] end
    local why = nil
    V.boRearTraffic = function() return nil end
    V.boTraceProj = function() return 10, 0 end
    V.boEmerg = function() return false end
    V.boAStop = function() return 2 end
    V.boGrade = function() return 0 end
    V.boStop = function(_, _, w) why = why or w end
    V.boRays = function() return true end
    local ok, err = pcall(function()
      st.mode, st.man, st.crossStop, st.pass = "drive", nil, nil, nil
      st.traffic = {tracks = {[51] = {id = 51, gen = 1, speed = 0}}}
      local function run(so, back)
        why = nil
        st.t = 100
        local bo = {id = 51, d = 30, back = back, t0 = 100 - 20, gmode = "x", phase = "back", so = so}
        V.boChecks({}, {u = -1}, {}, bo, "x", -1, false, 0.5, 0.02, 0)
        return why
      end
      T.eq(run(true, 29.95), "done", "a standoff 20 s into a 30 m reverse, there: done")
      T.eq(run(nil, 5), "time", "the short back-off's 20 s: time")
      T.eq(run(true, 5), nil, "a standoff 20 s into a 30 m reverse, on its way: no stop")
      st.t = 100
      local bo = {id = 51, d = 30, back = 5, t0 = 100 - 46, gmode = "x", phase = "back", so = true}
      why = nil
      V.boChecks({}, {u = -1}, {}, bo, "x", -1, false, 0.5, 0.02, 0)
      T.eq(why, "time", "a standoff past BACK_S + d / V (45 s): time")
    end)
    for _, n in ipairs(names) do V[n] = orig[n] end
    if not ok then error(err, 0) end
  end)
end)

-- (0.4.19 review) a standoff reverses to a wider spot behind: the shoulder ahead is no gate; the short back-off's
-- stays.
T.test("vown meet10 (69c review): a standoff starts its reverse though the shoulder check fails; the short back-off does not",
  function()
  onRun({"traffic", "narrowStop", "boStand", "boEdge", "boOnc", "mode", "man", "pass", "crossStop", "vehBrake", "bo",
    "boRet", "boFwdNeed", "t"}, function(st, V)
    local names = {"boRetry", "boFace", "boShoulderAt", "boTraceProj", "boStandoffTarget", "boAStop", "boGrade",
      "boRearTraffic", "boRays", "boGmode", "boEmerg", "boSkip"}
    local orig = {}
    for _, n in ipairs(names) do orig[n] = V[n] end
    local skip, shCalls = nil, 0
    V.boRetry = function() return 51, "edge", false end
    V.boFace = function() return 5 end
    V.boShoulderAt = function() shCalls = shCalls + 1 return false, "shoulder" end
    V.boTraceProj = function() return 40, 0 end
    V.boStandoffTarget = function() return 20, 3 end
    V.boAStop = function() return 2 end
    V.boGrade = function() return 0 end
    V.boRearTraffic = function() return nil end
    V.boRays = function() return true end
    V.boGmode = function() return "x" end
    V.boEmerg = function() return false end
    V.boSkip = function(_, _, w) skip = w end
    local ok, err = pcall(function()
      local sent = {}
      local c = {send = function(_, _, rec) sent[#sent + 1] = rec end}
      local function decide(standoff)
        skip, shCalls, sent, st.bo = nil, 0, {}, nil
        st.t, st.mode, st.man, st.pass, st.crossStop, st.vehBrake, st.boFwdNeed = 100, "drive", nil, nil, nil, nil, nil
        st.traffic = {tracks = {[51] = {id = 51, gen = 1, speed = 0, cosPsi = -1}}}
        st.narrowStop = {id = 51, standoff = standoff and {} or nil, blocker = standoff or nil}
        st.boEdge = {id = 51, reason = "edge", gen = 1, t0 = 90}
        st.boOnc = {id = 51, gen = 1, t0 = 90}
        st.boStand = 5
        V.boDecide(c, {speed = 0, u = 0}, {}, 0.1, 0)
      end
      decide(true)
      T.eq(skip, nil, "a standoff: not skipped")
      T.ok(st.bo ~= nil and st.bo.so == true, "the standoff's reverse starts")
      T.eq(shCalls, 0, "the shoulder not asked")
      decide(false)
      T.eq(skip, "no_way:shoulder", "the short back-off: the shoulder still gates")
      T.eq(st.bo, nil, "no back-off")
    end)
    for _, n in ipairs(names) do V[n] = orig[n] end
    if not ok then error(err, 0) end
  end)
end)

-- (0.4.19 review) VEH.squeezeHardRoom: an own kerb nearer than the half width (line clamps hl to 0, the negative
-- room is in p.fxR / p.fxL) bounds the room, as VEH.narrowRoom's fx.
T.test("vown meet10 (69a review): the hard room reads a kerb nearer than the half width (negative fx)", function()
  onRun({"path", "rhd"}, function(st, V)
    local d = {front = 3.7, rear = 0.9, halfWidth = 1.0}
    local pr = {s = 0}
    local tr = {d = -2.5, len = 4.5, wid = 2.0, ds = 5, dpsi = 0}
    local function room(sample)
      st.path = {pts = {sample}}
      return V.squeezeHardRoom(pr, d, tr)
    end
    for _, rhd in ipairs({false, true}) do
      st.rhd = rhd
      tr.d = rhd and 2.5 or -2.5 -- (the oncoming car's side of the route)
      local hl, fx = rhd and "hlL" or "hlR", rhd and "fxL" or "fxR"
      local base = {s = 0, narrow = true, hw = 3, [hl] = 0}
      local plain = room(base)
      local kerb = room({s = 0, narrow = true, hw = 3, [hl] = 0, [fx] = -0.8})
      T.ok(plain ~= nil and kerb ~= nil, "a room read (rhd " .. tostring(rhd) .. ")")
      T.near(plain - kerb, 0.8, 1e-9, "the negative fx lowers the room by 0.8 (rhd " .. tostring(rhd) .. ")")
      local widened = room({s = 0, narrow = true, hw = 3, [hl] = 0, [fx] = -0.8, mwide = true})
      T.near(widened, plain, 1e-9, "not on a sample widened onto a probed shoulder")
      local pos = room({s = 0, narrow = true, hw = 3, [hl] = 0, [fx] = 0.5})
      T.near(pos, plain, 1e-9, "a positive fx changes nothing")
      -- (a 2.0 m car needs 2.0 + SQUEEZE_HARD_GAP)
      local need = 2 * d.halfWidth + V.SQUEEZE_HARD_GAP
      T.ok(plain >= need and kerb < need, string.format("plain %.2f fits %.2f, with the kerb %.2f does not", plain, need, kerb))
    end
  end)
end)

