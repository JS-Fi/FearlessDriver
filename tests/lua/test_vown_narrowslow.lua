-- Narrow meetings slowed past instead of stopped dead (q78, 0.4.19 game test
-- of 6.12.): a 5.8 m road, the own 2.13 m car and an oncoming 2.04 m car
-- whose near side leaves the own car physical room (the road edge to the
-- oncoming body's near side minus the own width) but not the margins' room:
-- the own car drives past at the narrow-slow speed (style.narrowSlowV),
-- hugging its outer edge, without a narrow stop; a body that does not fit
-- still stops. The fake's traffic is left-hand (st.rhd) as in
-- test_vown_meet10; any body contact fails.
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
    if o.perStep then o.perStep(game) end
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
      if prevAhead and prevAhead > 0 and ahead <= 0 and not r.meet then
        r.meet = {t = game.t, v = v, gap = gap, own = (latO > 0 and -latOwn or latOwn)}
      end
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
  io.write(string.format("vown narrowslow %s: min v %.2f, longest stand %.2f s, met %s (v %.2f gap %.2f), min gap %.2f, "
    .. "stops made %d, ownMin %s\n", label, r.vLo or -1, r.longest, tostring(r.meet ~= nil), r.meet and r.meet.v or -1,
    r.meet and r.meet.gap or -1, r.minGap < huge and r.minGap or -1, made(r), tostring(r.ownMin)))
end

local function slowEvents(r)
  local n = 0
  for _, e in ipairs(r.ns) do if e.phase == "slow" then n = n + 1 end end
  return n
end

-- The own car's centre at its outer edge: the road's half-width less its own.
local function edgeLat(hw) return hw - OWN_W / 2 end

-- (a) A 4.6 m road in this fake (the game's 5.8 m road has the same margins'
-- shortfall at its own speeds): the oncoming
-- car's near side 0.28 m over the centre on its side, the physical room
-- beside it 0.45 m, the margins' room short by 0.15 of the slow need): the
-- own car passes a slow oncoming car at <= narrowSlowV, no narrow stop, no
-- contact, at its outer edge.
local function slowMeet(label, cv, tweak)
  local r = run({hw = 2.3, speed = 22, s0 = 200, maxS = 30,
    car = {id = 78001, len = 4.6, wid = 2.04, offset = -1.3, speed = cv},
    perStep = tweak})
  report(label, r)
  return r
end

T.test("vown narrowslow (a): a slow oncoming car whose body fits beside the own one -> passed at <= narrowSlowV "
  .. "at the own edge, no narrow stop, no contact", function()
  local r = slowMeet("(a)", 3)
  T.eq(r.hit, nil, "(a): no contact")
  T.ok(r.meet ~= nil, "(a): passed it")
  T.eq(made(r), 0, "(a): no narrow stop made")
  T.ok(slowEvents(r) >= 1, "(a): the slow pass was decided")
  T.ok(r.longest < 0.5, string.format("(a): never stood: %.2f s", r.longest))
  T.ok(r.meet and r.meet.v <= 9, string.format("(a): met at <= narrowSlowV (+ 1 m/s): %.2f", r.meet and r.meet.v or -1))
  T.ok(r.meet and r.meet.own >= edgeLat(2.3) - 0.3, string.format("(a): within 0.3 m of the outer edge %.2f: %.2f",
    edgeLat(2.3), r.meet and r.meet.own or -1))
end)

T.test("vown narrowslow (b): the oncoming car cuts in towards the divider (still physically fitting) -> slow pass, "
  .. "no narrow stop, no contact", function()
  local car = {id = 78002, len = 4.6, wid = 2.04, offset = -1.3, speed = 3}
  local cut = false
  -- (hw 2.5: after the cut-in the body gap beside it ~0.45 m, above VEH.NARROW_SLOW_GAP 0.3)
  local r = run({hw = 2.5, speed = 22, s0 = 200, maxS = 30, car = car,
    perStep = function(game)
      if not cut and game.t > 5 then cut, car.offset = true, -1.1 end
    end})
  report("(b)", r)
  T.eq(r.hit, nil, "(b): no contact")
  T.ok(r.meet ~= nil, "(b): passed it")
  T.eq(made(r), 0, "(b): no narrow stop made")
  T.ok(slowEvents(r) >= 1, "(b): the slow pass was decided")
  T.ok(r.meet and r.meet.v <= 9, string.format("(b): met at <= narrowSlowV (+ 1 m/s): %.2f", r.meet and r.meet.v or -1))
end)

-- (c) a body that does not physically fit (the oncoming car's near side 0.5 m
-- into the own half: the road's edge to it 1.8 m against the car's 2.13 m):
-- no slow pass; it stops or waits as before, without contact.
T.test("vown narrowslow (c): the oncoming body does not fit beside the own one -> no slow pass, stopped for, "
  .. "no contact", function()
  local r = run({hw = 2.3, speed = 12, s0 = 160, stopAt = 12, maxS = 20,
    car = {id = 78003, len = 4.6, wid = 2.04, offset = -0.5, speed = 8}})
  report("(c)", r)
  T.eq(r.hit, nil, "(c): no contact")
  T.eq(slowEvents(r), 0, "(c): no slow pass decided")
  T.eq(r.meet, nil, "(c): not driven past (no room)")
  T.ok(r.longest >= 0.5 or made(r) >= 1, string.format("(c): stopped or waited: stand %.2f s, stops made %d",
    r.longest, made(r)))
end)

-- (d) A standoff nose to nose: the own car stands near the centre (its
-- lateral about -0.1 on the route), the oncoming car stands at its side and
-- the road beside it physically has room for the own body (2.13 m of the own
-- car against 2.48 m between the road's edge and the oncoming near side)
-- though not for the margins. It must move out and pass, the narrow stop not
-- made again and again: at most one stop made after the first. Fix 3 itself
-- (narrowRoom reading the way in's block, p.blockEntry, on the road's own
-- room when the car stands or creeps or a slow pass / squeeze is under way,
-- instead of room 0 and a relock; a moving car's block stays 0) is pinned on
-- the sample level below.
T.test("vown narrowslow (d): a standoff with physical room -> the standing own car moves out and passes, no "
  .. "room-0 relock (at most one narrow stop made after the first)", function()
  local r = run({hw = 2.4, speed = 0, s0 = 12, maxS = 40,
    car = {id = 78004, len = 4.6, wid = 2.04, offset = -1.1, speed = 0}})
  report("(d)", r)
  T.eq(r.hit, nil, "(d): no contact")
  T.ok(r.meet ~= nil, "(d): passed it")
  T.ok(made(r) <= 2, string.format("(d): narrow stops made: %d (the first and at most one more)", made(r)))
  T.ok(r.longest < 12, string.format("(d): no long stand: %.1f s", r.longest))
end)

T.test("vown narrowslow (d2): narrowRoom's fit reads the way in's block on the road's own room when the car "
  .. "stands or creeps or passes slowly, not at speed", function()
  local game = newGame({segments = {{len = 300}}})
  startWithTune(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  if not (st and V) then return end
  local keys = {"rhd", "narrowOwnV", "narrowSlow", "narrowSqueeze"}
  local saved = {}
  for _, k in ipairs(keys) do saved[k] = st[k] end
  local ok, err = pcall(function()
    local hw = 1.0
    for _, rhd in ipairs({false, true}) do
      st.rhd = rhd
      local sg = rhd and -1 or 1
      local tag = rhd and " (rhd)" or ""
      local near = -sg * 2.48
      local function sample()
        return {s = 10, narrow = true, blocked = true, blockEntry = true, bhe = 1.9, mroad = sg * 0.8,
          blo = rhd and -0.8 or 0.57, bhi = rhd and -0.57 or 0.8}
      end
      st.narrowSlow, st.narrowSqueeze, st.narrowOwnV = nil, nil, 10
      T.eq(V.narrowRoom(sample(), hw, near, nil, nil, nil, true), 0, "at speed: the way in's block stays 0" .. tag)
      st.narrowOwnV = 0.5
      local standing = V.narrowRoom(sample(), hw, near, nil, nil, nil, true)
      T.ok(math.abs(standing - (0.8 + hw + 2.48)) < 1e-6, string.format("standing: the road's own room: %.3f%s",
        standing, tag))
      T.eq(V.narrowRoom(sample(), hw, near), 0, "standing without fit: 0" .. tag)
      st.narrowOwnV, st.narrowSlow = 10, {id = 1}
      T.ok(V.narrowRoom(sample(), hw, near, nil, nil, nil, true) > 2.3, "a slow pass under way: read on the room" .. tag)
      st.narrowSlow, st.narrowSqueeze = nil, {id = 1}
      T.ok(V.narrowRoom(sample(), hw, near, nil, nil, nil, true) > 2.3, "a squeeze under way: read on the room" .. tag)
    end
  end)
  for _, k in ipairs(keys) do st[k] = saved[k] end
  if not ok then error(err, 0) end
end)

-- (e) The squeeze of a standing oncoming car is kept when a second oncoming
-- car queues behind it and the meeting's pick moves to that car (Fix 4): the
-- squeeze and its pass mark live until the first car is passed or drives on.
-- Unit level: narrowStopFor's squeeze/pass-mark handling on a staged state
-- (the laneMode "owned" exit follows it, so no stop logic runs).
T.test("vown narrowslow (e): a queued second oncoming car does not drop the squeeze of the first", function()
  local game = newGame({segments = {{len = 300}}})
  startWithTune(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  if not (st and V) then return end
  local keys = {"traffic", "laneMeet", "narrowSqueeze", "narrowPassId", "narrowStop", "narrowWhy", "dims", "laneMode",
    "narrowSlow"}
  local saved = {}
  for _, k in ipairs(keys) do saved[k] = st[k] end
  local passed0, gen0 = V.meetPassed, V.trackGen
  local passedIds = {}
  local ok, err = pcall(function()
    V.meetPassed = function(tr) return tr ~= nil and passedIds[tr.id] == true end
    V.trackGen = function() return 1 end
    st.dims = {front = 3.7, rear = 0.9, halfWidth = 1.065}
    st.laneMode = "off"
    st.narrowStop, st.narrowSlow = nil, nil
    local function stage(stillFor)
      st.traffic = {tracks = {[1] = {id = 1, gen = 1, class = "oncoming", stillFor = stillFor},
        [2] = {id = 2, gen = 1, class = "oncoming", stillFor = 0}}}
      st.laneMeet = {id = 2, gen = 1, narrow = true, class = "oncoming"}
      st.narrowSqueeze = {id = 1, gen = 1, t = st.t, still = true}
      st.narrowPassId = 1
    end
    local pr = {s = 0}
    stage(3)
    V.narrowStopFor(pr, 0)
    T.ok(st.narrowSqueeze and st.narrowSqueeze.id == 1, "the pick moved to the queued car: the squeeze of the first kept")
    T.eq(st.narrowPassId, 1, "its pass mark kept")
    stage(0)
    V.narrowStopFor(pr, 0)
    T.eq(st.narrowSqueeze, nil, "the first car drives again (stillFor 0): the squeeze dropped")
    T.eq(st.narrowPassId, nil, "its pass mark dropped")
    stage(3)
    passedIds[1] = true
    V.narrowStopFor(pr, 0)
    T.eq(st.narrowSqueeze, nil, "the first car passed: the squeeze dropped")
  end)
  V.meetPassed, V.trackGen = passed0, gen0
  for _, k in ipairs(keys) do st[k] = saved[k] end
  if not ok then error(err, 0) end
end)

local function queuedMeeting()
  local game = newGame({segments = {{len = 300}}})
  startWithTune(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P = game.venv.require("fearless/path")
  st.path = P.build({{x = 0, y = 0, z = 0, hw = 2.3}, {x = 0, y = 100, z = 0, hw = 2.3}})
  for _, p in ipairs(st.path.pts) do p.narrow, p.blo, p.bhi = true, -1.05, 0 end
  local k = {rx = 0, ry = 20, z = 0, u = 3}
  local pr = P.project(st.path, k.rx, k.ry, nil, k.z)
  local a = {id = 1, gen = 1, x = 1.3, y = 20, d = 1.3, ds = 0, len = 4.6, wid = 2.04,
    byaw = -math.pi / 2, dpsi = math.pi, class = "oncoming", speed = 3}
  local b = {id = 2, gen = 1, x = 0, y = 40, d = 0, ds = 20, len = 4.6, wid = 2.04,
    byaw = a.byaw, dpsi = a.dpsi, class = "oncoming", speed = 3}
  st.rhd, st.laneMode = true, "lane"
  st.dims = {front = 3.7, rear = 0.9, halfWidth = 1.065}
  st.traffic = {tracks = {[a.id] = a, [b.id] = b}}
  st.laneMeet = {id = b.id, gen = b.gen, s = pr.s + b.ds, ds = b.ds, gap = b.ds, len = b.len,
    vO = b.speed, narrow = true, class = b.class}
  return st, V, k, pr, a, b
end

T.test("vown narrowslow q86: the slow pass lasts until the oncoming rear clears the own rear", function()
  local st, V, _, pr, a = queuedMeeting()
  st.narrowSlow = {id = a.id, gen = a.gen}
  T.eq(V.meetPassed(a, pr), true, "the oncoming rear is behind the own front")
  T.eq(V.meetPassed(a, pr, true), false, "the oncoming rear is ahead of the own rear")
  T.ok(V.narrowSlowKeep(pr, st.dims, st.traffic.tracks), "the slow pass is kept")
  T.eq(st.narrowSlow.id, a.id, "the kept state belongs to the car alongside")
  a.y, a.ds = 16, -4
  V.narrowSlowKeep(pr, st.dims, st.traffic.tracks)
  T.eq(st.narrowSlow, nil, "the slow pass ends once the car is fully past")
end)

T.test("vown narrowslow q86: a slow pass alongside A allows a narrow stop for queued B", function()
  local st, V, k, pr, a, b = queuedMeeting()
  local slow = {id = a.id, gen = a.gen}
  st.narrowSlow = slow
  T.ok(V.narrowSlowFits(pr, st.dims, a), "A physically fits")
  T.eq(V.narrowSlowFits(pr, st.dims, b), false, "B does not physically fit")
  T.ok(V.narrowStopFor(pr, k.u), "a stop is decided for the queued meeting")
  local stop = T.ok(st.narrowStop, "the stop is held")
  T.eq(stop.id, b.id, "the stop belongs to B")
  T.eq(st.narrowSlow, slow, "the slow pass still belongs to A")
  a.y, a.ds = 16, -4
  T.ok(V.narrowStopFor(pr, k.u), "B's stop remains active as A clears")
  T.eq(st.narrowSlow, nil, "A's slow pass is updated while B has a held stop")
  T.eq(st.narrowStop, stop, "B's stop survives the end of A's slow pass")
end)

T.test("vown narrowslow q86: a pick switch keeps the squeeze and slow caps alongside the first car", function()
  for _, squeeze in ipairs({true, false}) do
    local st, V, k, pr, a = queuedMeeting()
    local held = {id = a.id, gen = a.gen, still = squeeze}
    if squeeze then
      a.stillFor, a.speed = 3, 0
      st.narrowSqueeze = held
    else
      st.narrowSlow = held
    end
    local c = {send = function() end}
    local queued = st.laneMeet
    st.laneMeet = {id = a.id, gen = a.gen, s = pr.s, ds = a.ds, gap = a.ds, len = a.len,
      vO = a.speed, narrow = true, class = a.class}
    V.laneCapsStep(c, k)
    st.laneMeet = queued
    V.narrowStopFor(pr, k.u)
    V.laneCapsStep(c, k)
    local speed = squeeze and (V.style().squeezeV or 3) or V.narrowSlowV()
    local function capForA()
      local caps = st.laneCaps and st.laneCaps.list or {}
      for _, cap in ipairs(caps) do
        if math.abs(cap[1] + a.len / 2) < 1e-6 then return cap end
      end
    end
    local cap = T.ok(capForA(), "A has a cap after the pick moves to B")
    T.near(cap[2], a.len / 2 + V.CAP_PAST, 1e-6, "cap ends beyond A's far end")
    T.eq(cap[3], speed, "A's cap keeps its passing speed")
    T.eq(cap.sq, squeeze and a.id or nil, "squeeze cap belongs to A")
    a.y, a.ds = 16, -4
    V.laneCapsStep(c, k)
    for _, remaining in ipairs(st.laneCaps and st.laneCaps.list or {}) do
      T.ok(remaining[1] > 0, "A's cap is gone once A is fully past")
    end
  end
end)
