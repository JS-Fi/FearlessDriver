-- The overtake without lane counts and with short sight (0.4.3 5e/5f, docs/briefs/v0.4.3-traffic.md Part 1;
-- Earth log 20261127_211632 case A: 55 s behind a lead at 5-15 m/s on a 5.8 m road without lane counts, the
-- lead 2.02 m wide at d -1.45 in left-hand traffic, no oncoming car, never a pass: the half-width gate
-- passUnknownHw). fearless_main with the real vehicle side on the fake car and a slow lead on an empty
-- straight two-way road: (a) lanes known, 6.6 m; (b) lanes unknown, 5.8 m, case A's lead and own width;
-- (c) (b) with the sight cut short and no traffic (the tracking knows the oncoming lane is empty: "Kyllä,
-- luota", the respawned car's need); (d) (b) with an oncoming car that does not fit: no start before it
-- has gone by. Any contact between the own body and another car's, checked every frame, fails the test.
-- Each prints the pass start time (from the pass being wanted, st.passWantT, to the commit).
local T = require("testlib")
local FT = require("fake_traffic")
local R = require("fake_rays")
local H = require("ge_drive")
local vown, newGame, step, events, startOwn, geState = H.vown, H.newGame, H.step, H.events, H.startOwn, H.geState

local abs, min, max, cos, sin = math.abs, math.min, math.max, math.cos, math.sin

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it): its centre 0.14 m behind the CG.
local OWN_HL, OWN_OFF = 2.3, -0.14
local function ownBox(game, hw)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = hw}
end

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function passes(game, from, phase, why)
  local out = {}
  for _, e in ipairs(events(game, "pass", from)) do
    if (phase == nil or e.rec.phase == phase) and (why == nil or e.rec.why == why) then out[#out + 1] = e.rec end
  end
  return out
end

local function skipLine(game, from)
  local out, seen = {}, {}
  for _, e in ipairs(passes(game, from)) do
    local key = tostring(e.phase) .. ":" .. tostring(e.why)
    if not seen[key] then
      seen[key] = true
      out[#out + 1] = key
    end
  end
  return table.concat(out, " ")
end

local LEAD, ONC = 951, 952

-- o = {hw, lanes ("-+" or nil: none), rhd, offset (the lead's, right-positive), wid (the lead's), ownW, vL, sight
-- (m: every static ray longer than this is blocked), oncoming = {s (m ahead of the own car), v}, maxS}.
-- Returns r: hit, t0, want (st.passWantT - t0), start (the commit - t0), met (the oncoming car beside the
-- own car - t0), gapOnc (0.4.7: the least body gap, m, to the oncoming car while a pass is under way and the two
-- bodies overlap along the road: |own.x - b.x| - own.hw - b.hw while |own.y - b.y| < own.hl + b.hl; nil: never
-- beside it during a pass), the first start record.
local function run(o)
  local game = newGame({segments = {{len = 2500}}, car = {speed = o.vL, world = o.world}, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = o.hw end
    -- (left-hand traffic: GE's road rules, as test_vown_lane)
    if o.rhd then g.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
    if o.lanes then
      local names = g.names
      for i = 1, #names - 1 do
        local a, b = names[i], names[i + 1]
        local edge = {drivability = 1, oneWay = false, lanes = o.lanes, inNode = a, outNode = b}
        g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
      end
    end
  end})
  if o.ownW then game.venv.obj.getInitialWidth = function() return o.ownW end end
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  if o.sight then
    local cast = game.car.cast
    game.car.cast = function(a, d, len)
      local h = cast(a, d, len)
      if len > o.sight then return min(h or len, o.sight) end
      return h
    end
  end
  local line, back = routeLine(game), routeLine(game, true)
  local Lb = (#line - 1) * 5
  local cars = {{id = LEAD, path = line, s0 = 45, speed = o.vL, offset = o.offset, len = 4.6, wid = o.wid or 1.9}}
  if o.oncoming then
    -- (its lane: right of its own heading in right-hand traffic, left in left-hand)
    cars[2] = {id = ONC, path = back, s0 = Lb - o.oncoming.s, speed = o.oncoming.v, offset = o.rhd and -1.4 or 1.4,
      len = 4.5, wid = 1.9}
  end
  local F = FT.install(game, cars, {rhd = o.rhd})
  local r = {game = game, F = F, ev0 = #game.events + 1}
  startOwn(game)
  -- the game's own style table (each game loads its modules afresh): o.style edits it before the drive
  if o.style then o.style(vown(game).debugVeh().STYLE) end
  -- o.watch: the acceptance's start sight tests (VEH.passSightStart from the function holding the acceptance's
  -- local mB0, the second profile's RS.boldNeed; the plan's hold tests the plan's own estimate) with the bold
  -- floor, hard minimum and divider they used: r.seen = {{t, sight, floor, hardMin, div, by}}
  if o.watch then
    local V = vown(game).debugVeh()
    local sightStart = V.passSightStart
    r.seen = {}
    V.passSightStart = function(sight, need, needSpawn, bold)
      local by = sightStart(sight, need, needSpawn, bold)
      local accept, i = false, 1
      while true do
        local name = debug.getlocal(2, i)
        if name == nil then break end
        if name == "mB0" then accept = true end
        i = i + 1
      end
      local fl = V.RS.boldFloor(needSpawn, V.style(), type(bold) == "table" and bold.still)
      if accept and fl and type(bold) == "table" then
        r.seen[#r.seen + 1] = {t = game.t - r.t0, sight = sight, floor = fl, hardMin = bold.min, div = bold.div,
          by = by}
      end
      return by
    end
  end
  r.t0 = game.t
  local hw = (o.ownW or 1.85) / 2
  local t1 = game.t + (o.maxS or 40)
  while game.t < t1 do
    step(game)
    local own = ownBox(game, hw)
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if st then
      if st.passWantT and st.passWant == LEAD and not r.want then r.want = st.passWantT - r.t0 end
      if st.pass and not r.start then r.start = game.t - r.t0 end
    end
    if o.onFrame then o.onFrame(game, F, r, st) end
    -- (0.4.7 S) the own body's least margin to the paved edge (hw) while a pass is under way: < 0 beyond it
    if st and st.pass and not st.pass.done then
      local e = o.hw - (abs(own.x) + abs(sin(own.yaw - math.pi / 2)) * own.hl + hw)
      if not r.edgeMin or e < r.edgeMin then r.edgeMin = e end
    end
    local b = o.oncoming and FT.boxes(F)[ONC]
    if b and not r.met and b.y < own.y then r.met = game.t - r.t0 end
    if b and st and st.pass and not st.pass.done and abs(own.y - b.y) < own.hl + b.hl then
      local g = abs(own.x - b.x) - own.hw - b.hw
      if not r.gapOnc or g < r.gapOnc then r.gapOnc = g end
    end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then break end
    if r.start and game.t - r.t0 > r.start + (o.after or 1) then break end
  end
  r.rec = passes(game, r.ev0, "start")[1]
  return r
end

local function line(label, r)
  local hold = passes(r.game, r.ev0, "skip", "sight")[1]
  local fit = passes(r.game, r.ev0, "skip", "fit")[1]
  if fit then io.write(string.format("  fit skip: hw %s room %s need %s\n", tostring(fit.hw), tostring(fit.room),
    tostring(fit.need))) end
  return string.format("vown pass fit %s: want %.2f s, start %s (after want %s), met %s; start need %s needSpawn %s "
    .. "sight %s by %s; first sight hold need %s needSpawn %s sight %s; %s\n", label, r.want or -1,
    r.start and string.format("%.2f s", r.start) or "never", r.start and r.want and string.format("%.2f s",
    r.start - r.want) or "-", r.met and string.format("%.2f s", r.met) or "-", tostring(r.rec and r.rec.need),
    tostring(r.rec and r.rec.needSpawn), tostring(r.rec and r.rec.sight), tostring(r.rec and r.rec.sight_by),
    tostring(hold and hold.need), tostring(hold and hold.needSpawn), tostring(hold and hold.sight),
    skipLine(r.game, r.ev0))
end

-- Case A's road and cars: hw 2.9 (5.8 m), left-hand traffic, the lead 2.02 m wide at d -1.45, own 1.86 m.
local CASE_A = {hw = 2.9, rhd = true, offset = -1.45, wid = 2.02, ownW = 1.86, vL = 13}
local function caseA(extra)
  local o = {}
  for k, v in pairs(CASE_A) do o[k] = v end
  for k, v in pairs(extra or {}) do o[k] = v end
  return run(o)
end

-- 0.4.7 pass-047 (the customer's margins, "Sinun tasollesi"): a start before an oncoming car is by is intended
-- when the meeting is clear by the style's oncomingGap and there is no contact. True when r has no start before
-- the meeting, or its least body gap to the oncoming car during the pass (r.gapOnc; nil: never beside it) is
-- >= oncomingGap.
local function clearStart(r)
  local gap = vown(r.game).debugVeh().style().oncomingGap
  local early = r.start ~= nil and not (r.met and r.start > r.met)
  return not early or r.gapOnc == nil or r.gapOnc >= gap, string.format("start %s met %s: least body gap during "
    .. "the pass %s vs oncomingGap %s", tostring(r.start), tostring(r.met), tostring(r.gapOnc), tostring(gap))
end

T.test("vown pass fit: (a) lanes known, 6.6 m, a lead at 13 m/s -> passed", function()
  local r = run({hw = 3.3, lanes = "-+", offset = 1.65, vL = 13})
  io.write(line("(a) lanes 6.6 m", r))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.start ~= nil, "a pass committed: " .. skipLine(r.game, r.ev0))
end)

T.test("vown pass fit: (b) lanes unknown, 5.8 m, case A's lead -> planned (oncoming) and committed within a few "
  .. "seconds, no lanes / fit skip", function()
  local r = caseA()
  io.write(line("(b) unknown 5.8 m", r))
  T.eq(r.hit, nil, "no contact")
  T.eq(#passes(r.game, r.ev0, "skip", "lanes"), 0, "no lanes skip")
  T.eq(#passes(r.game, r.ev0, "skip", "fit"), 0, "no fit skip: 3.34 m beside the lead for 2.36")
  local prep = passes(r.game, r.ev0, "prep")[1]
  T.eq(prep and prep.mode, "oncoming", "two-way, the divider at the centre")
  T.ok(r.start ~= nil and r.want ~= nil and r.start - r.want <= 6,
    string.format("committed within 6 s of being wanted: want %s start %s", tostring(r.want), tostring(r.start)))
  T.eq(r.rec and r.rec.sight_by, "seen", "the sight seen in full")
end)

T.test("vown pass fit: (b') lanes unknown, the lead at the centre of a 4.6 m road -> skip fit, no pass", function()
  local r = caseA({hw = 2.3, offset = -0.3, maxS = 12})
  io.write(line("(b') unknown 4.6 m, centred lead", r))
  T.eq(r.hit, nil, "no contact")
  local sk = passes(r.game, r.ev0, "skip", "fit")[1]
  T.ok(sk ~= nil and sk.room and sk.need and sk.room < sk.need, "the fit skip with its numbers: "
    .. tostring(sk and sk.room) .. " < " .. tostring(sk and sk.need))
  T.eq(r.start, nil, "no pass")
end)

-- 0.4.6 E (Earth 10:22:15, 150.43: the evader refused "empty" 0.02 m short a pass the fit had accepted; its
-- line kept EDGE_MARGIN 0.4 at the road's edge, the fit NARROW_EDGE_MARGIN 0.15): case A with the lead moved
-- towards the centre (offset -0.89) so the passing side fits by 0.02 m (room 2.78 for need 1.86 + passSideGap
-- 0.35 + the cut's tracking floor 0.2 + the edge's pass.edge() 0.35 = 2.76; Codex review B3 of 0.4.6 added the
-- edge's tracking floor, was offset -0.69 for need 2.56) -> no fit skip, no "empty", the pass committed.
T.test("vown pass fit: (b'') lanes unknown, the lead near the centre fitting by 0.02 m -> passed, no empty", function()
  local fit = nil
  local r = caseA({offset = -0.89, maxS = 30, onFrame = function(game, _, rr, st)
    if fit or not (st and st.traffic and st.traffic.tracks and st.win) then return end
    local tr = st.traffic.tracks[LEAD]
    if tr and tr.pr and tr.class == "lead" then
      local V = vown(game).debugVeh()
      local P = game.venv.package.loaded["fearless/path"]
      local c = game.car
      local pw = P.project(st.win, c.x, c.y)
      local ok, info = V.passFits(tr, P.pointAt(st.win, pw.s).hw)
      fit = {ok = ok, room = info.room, need = info.need}
    end
  end})
  io.write(line("(b'') unknown 5.8 m, lead -0.89", r))
  io.write(string.format("vown pass fit (b''): fit %s room %s need %s\n", tostring(fit and fit.ok),
    tostring(fit and fit.room), tostring(fit and fit.need)))
  T.eq(r.hit, nil, "no contact")
  T.ok(fit ~= nil and fit.ok and fit.room - fit.need <= 0.05, "fits by about 0.02 m")
  T.eq(#passes(r.game, r.ev0, "skip", "fit"), 0, "no fit skip")
  local empty = 0
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.reason == "empty" and tostring(e.rec.id):find("^pass:") then empty = empty + 1 end
  end
  T.eq(empty, 0, "no evader empty")
  T.ok(r.start ~= nil, "a pass committed: " .. skipLine(r.game, r.ev0))
end)

-- Codex review B of 0.4.6: the pass line's edge side kept NARROW_EDGE_MARGIN 0.15 m from the car's side to the road's
-- edge with no tracking allowance; it now keeps the tracking floor too (fearless/pass edge, 0.35 m), and the fit's need
-- the same term. Case A with the lead placed so the passing side's room is between the old need (2.56) and the new one
-- (2.76) -> the fit skip, no pass, no evader "empty" after the probes.
-- 0.4.7 S: with the shoulder the room fits (the need's edge margin pass.shoulderEdge -0.3 in place of edge 0.35);
-- a ditch 0.6 m deep from 0.1 m beyond the paved edge on the passing side (the outer survey: no flat shoulder) keeps the
-- shoulder closed, so this test's case keeps its ditch (changed setup: was a flat ground beyond the edge).
local function ditchR(hw) return R.newWorld({ground = function(x) return x > hw + 0.1 and -0.6 or 0 end}) end
T.test("vown pass fit: (b''') lanes unknown, the room between the old need and the new (+ the tracking floor), a "
  .. "ditch beyond the passing side's edge -> skip fit, no pass, no empty", function()
  local fit = nil
  local r = caseA({offset = -0.79, maxS = 20, world = ditchR(2.9), onFrame = function(game, _, rr, st)
    if fit or not (st and st.traffic and st.traffic.tracks and st.win) then return end
    local tr = st.traffic.tracks[LEAD]
    if tr and tr.pr and tr.class == "lead" then
      local V = vown(game).debugVeh()
      local P = game.venv.package.loaded["fearless/path"]
      local c = game.car
      local pw = P.project(st.win, c.x, c.y)
      local ok, info = V.passFits(tr, P.pointAt(st.win, pw.s).hw)
      fit = {ok = ok, room = info.room, need = info.need}
    end
  end})
  io.write(line("(b''') unknown 5.8 m, the room between the needs", r))
  io.write(string.format("vown pass fit (b'''): fit %s room %s need %s\n", tostring(fit and fit.ok),
    tostring(fit and fit.room), tostring(fit and fit.need)))
  T.eq(r.hit, nil, "no contact")
  T.ok(fit ~= nil and not fit.ok and fit.room > fit.need - 0.2, "the room between the old need and the new: "
    .. tostring(fit and fit.room) .. " vs " .. tostring(fit and fit.need))
  T.ok(#passes(r.game, r.ev0, "skip", "fit") > 0, "the fit skip")
  local empty = 0
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.reason == "empty" and tostring(e.rec.id):find("^pass:") then empty = empty + 1 end
  end
  T.eq(empty, 0, "no evader empty")
  T.eq(r.start, nil, "no pass")
end)

-- 0.4.7 pass-047 5 S, the shoulder (the customer's clean passes reached the body 0.16 m beyond the paved edge, the
-- decided cap 0.5): a 5.6 m road without lane counts, a 2.2 m wide lead at d -0.55 -> the passing side's room 2.25
-- fits only with the shoulder (need 2.76 on the road, 2.11 with the shoulder). Flat probed ground beyond the edge
-- -> passed with the body at most 0.5 m beyond the edge; a ditch there -> the fit skip, no pass; an oncoming car
-- within the reach -> no shoulder (the fit skip) until it has gone by.
local SHOULDER = {hw = 2.8, offset = -0.55, wid = 2.2}
local function shoulderCase(extra)
  local o = {}
  for k, v in pairs(SHOULDER) do o[k] = v end
  for k, v in pairs(extra or {}) do o[k] = v end
  return caseA(o)
end
local function fitSkips(r)
  local sk = passes(r.game, r.ev0, "skip", "fit")
  return #sk, sk[1]
end

T.test("vown pass fit: S a 5.6 m road, a wide lead, room only with the shoulder, flat ground beyond -> passed, the "
  .. "body at most 0.5 m beyond the edge, no contact", function()
  local r = shoulderCase({maxS = 40, after = 8})
  io.write(line("S shoulder 5.6 m, lead 2.2 m at -0.55", r))
  io.write(string.format("vown pass fit S: least edge during the pass %s\n", tostring(r.edgeMin)))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.start ~= nil, "a pass committed: " .. skipLine(r.game, r.ev0))
  T.ok(r.edgeMin ~= nil and r.edgeMin < 0, "the shoulder used: least edge " .. tostring(r.edgeMin))
  T.ok(r.edgeMin == nil or r.edgeMin >= -0.5, "at most 0.5 m beyond the edge: " .. tostring(r.edgeMin))
end)

T.test("vown pass fit: S the same with a ditch beyond the passing side's edge -> no shoulder: the fit skip, no pass",
  function()
  local r = shoulderCase({maxS = 20, world = ditchR(2.8)})
  io.write(line("S ditch", r))
  T.eq(r.hit, nil, "no contact")
  local n, sk = fitSkips(r)
  -- (the road's need 2.76, not the shoulder's 2.11)
  T.ok(n > 0 and sk.need and sk.need > 2.5, "the fit skip at the road's need: " .. tostring(sk and sk.need) .. "; "
    .. skipLine(r.game, r.ev0))
  T.eq(r.start, nil, "no pass")
end)

T.test("vown pass fit: S the same with an oncoming car within the reach -> no shoulder until it has gone by",
  function()
  local r = shoulderCase({maxS = 40, after = 8, oncoming = {s = 320, v = 15}})
  io.write(line("S oncoming at 320", r))
  io.write(string.format("vown pass fit S oncoming: least edge during the pass %s\n", tostring(r.edgeMin)))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met ~= nil, "the oncoming car went by")
  local n, sk = fitSkips(r)
  T.ok(n > 0 and sk.need and sk.need > 2.5, "the fit skip at the road's need while it came: "
    .. tostring(sk and sk.need) .. "; " .. skipLine(r.game, r.ev0))
  T.ok(r.start == nil or (r.met and r.start > r.met), "no start before it went by: start " .. tostring(r.start)
    .. " met " .. tostring(r.met))
  -- (0.4.7 pass-047 6, Codex M1: the acceptance's wish profile had no shoulder hold and the window's replacement
  -- line went unchecked against traffic: the first start aborted "validate" 0.07 s later)
  local started, endWhy = false, nil
  for _, e in ipairs(passes(r.game, r.ev0)) do
    if e.phase == "start" then
      if started then break end
      started = true
    elseif started and e.phase == "abort" then
      endWhy = tostring(e.why) .. " vt " .. tostring(e.vt) .. " vlat " .. tostring(e.vlat)
      break
    end
  end
  T.eq(endWhy, nil, "the first start ends with no abort")
end)

-- (c) The sight cut at SIGHT m: under the classic need (vAssume for an unseen car). With sightTrust and a
-- respawned car from rest (fearless spawnV0 0.5, spawnA 3: the customer's bold choice 2026-11-28) its need
-- fits and the pass commits ("trust") within a few seconds of being wanted; with the cautious model
-- (spawnV0 13: every respawn of the Earth log enveloped) it saves only ~24 m and the result is printed;
-- without sightTrust never.
local SIGHT = 330
T.test("vown pass fit: (c) case A with the sight cut short, no traffic -> committed on the tracking (trust)",
  function()
  local r = caseA({sight = SIGHT})
  io.write(line("(c) unknown 5.8 m, sight " .. SIGHT .. " m, the default (bold) spawn model", r))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.start ~= nil, "a pass committed: " .. skipLine(r.game, r.ev0))
  -- (q106: the long line's need is over the respawned car's too: the bold sight takes it)
  T.ok(r.rec and (r.rec.sight_by == "trust" or r.rec.sight_by == "bold"), "accepted on less than the classic need")
  T.ok(r.rec and r.rec.need and r.rec.need > SIGHT, "the classic need is short: " .. tostring(r.rec and r.rec.need))
  T.ok(r.start ~= nil and r.want ~= nil and r.start - r.want <= 3,
    string.format("committed within 3 s of being wanted: want %s start %s", tostring(r.want), tostring(r.start)))
  local d = caseA({sight = SIGHT, maxS = 20, style = function(S) S.fearless.spawnV0 = 13 end})
  io.write(line("(c) unknown 5.8 m, sight " .. SIGHT .. " m, the cautious spawn model (spawnV0 13)", d))
  T.eq(d.hit, nil, "no contact (cautious model)")
  local n = caseA({sight = SIGHT, maxS = 20, style = function(S) S.fearless.sightTrust = nil end})
  io.write(line("(c) without sightTrust", n))
  T.eq(n.hit, nil, "no contact (no trust)")
  T.eq(n.start, nil, "without sightTrust: no pass")
  T.ok(#passes(n.game, n.ev0, "skip", "sight") > 0, "without sightTrust: the sight hold")
end)

-- 0.4.5 PC 3 (the customer's "yes, bolder"): the sight cut between the bold floor (needSpawn - boldSightSlack)
-- and needSpawn, no oncoming car tracked, a good picture -> committed on the bold sight, done, no abort.
local BOLD_SIGHT = 275
local UNDER_SIGHT = 120 -- (q117) was 147: close following shortens the pass, the floor + hyst now dips to ~134 within 15 s
local function aborts(r) return passes(r.game, r.ev0, "abort") end
T.test("vown pass fit: (e) case A, the sight below needSpawn above the bold floor, no traffic -> committed (bold)",
  function()
  local r = caseA({sight = BOLD_SIGHT, after = 12})
  local rec = r.rec
  io.write(line("(e) unknown 5.8 m, sight " .. BOLD_SIGHT .. " m (bold)", r))
  io.write(string.format("  bold start: floor %s hardMin %s boldDiv %s, %d aborts, done %s\n",
    tostring(rec and rec.floor), tostring(rec and rec.hardMin), tostring(rec and rec.boldDiv), #aborts(r),
    tostring(#passes(r.game, r.ev0, "done") > 0)))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.start ~= nil, "a pass committed: " .. skipLine(r.game, r.ev0))
  T.eq(rec and rec.sight_by, "bold", "on the bold sight")
  T.eq(rec and rec.bold, true, "logged bold")
  T.ok(rec and rec.sight < rec.needSpawn and rec.sight >= rec.floor and rec.sight >= rec.hardMin
    and rec.sight > rec.boldDiv, "the sight between the floor (over the hard minimum, past the divider) and needSpawn")
  T.eq(#aborts(r), 0, "no abort")
  T.ok(#passes(r.game, r.ev0, "done") > 0, "the pass done")
  -- under the floor: no pass (held "sight"). Every acceptance round's sight sits under its floor + SIGHT_HYST and
  -- over its hard minimum and divider + SIGHT_HYST, so the floor and not a lucky timing or the hard minimum holds it
  -- (0.4.6: after 6e5efa3's fresh probes the old 150 m started bold at 14.1 s, floor 138.44; at 147 m the floor +
  -- hyst runs ~150.5-204.5 m over the 15 s, the hard minimum + hyst at most ~143.8 m, the measured sight ~146-148 m)
  -- (0.4.8 fix I: on 0.4.6's 100 m slack; at fearless 160 the floor here, ~133.6 + hyst, lies under the hard
  -- minimum + hyst ~143.4 and 147 m starts bold, so the floor holding a sight needs the old slack; 0.4.8 N1: and
  -- the share of needSpawn off, boldSightShare 1: fearless's 0.1 x needSpawn lies far under 147 m)
  local u = caseA({sight = UNDER_SIGHT, maxS = 15, watch = true,
    style = function(S) S.fearless.boldSightSlack, S.fearless.boldSightShare = 100, 1 end})
  io.write(line("(e) sight " .. UNDER_SIGHT .. " m (under the floor)", u))
  local Hy = vown(u.game).debugVeh().RS.SIGHT_HYST
  local fLo, fHi, mHi, dHi, sLo, sHi, slack, over = math.huge, -math.huge, -math.huge, -math.huge, math.huge,
    -math.huge, math.huge, math.huge
  for _, x in ipairs(u.seen) do
    fLo, fHi, sLo, sHi = min(fLo, x.floor + Hy), max(fHi, x.floor + Hy), min(sLo, x.sight), max(sHi, x.sight)
    mHi, dHi = max(mHi, x.hardMin + Hy), max(dHi, x.div + Hy)
    slack, over = min(slack, x.floor + Hy - x.sight), min(over, x.sight - x.hardMin - Hy, x.sight - x.div - Hy)
  end
  io.write(string.format("  under the floor: %d acceptance sight tests, floor + hyst %.2f..%.2f, hard minimum + "
    .. "hyst max %.2f, divider + hyst max %.2f; sight %s (measured %.2f..%.2f): least %.2f under its floor + hyst, "
    .. "least %.2f over its hard minimum / divider + hyst\n", #u.seen, fLo, fHi, mHi, dHi, UNDER_SIGHT, sLo, sHi,
    slack, over))
  T.ok(#u.seen > 0, "the acceptance tested the start sight")
  T.ok(slack > 0, "every acceptance round's sight under its floor + hyst: least " .. slack)
  T.ok(over > 0, "every acceptance round's sight over its hard minimum and divider + hyst (the floor holds it): "
    .. "least " .. over)
  T.eq(u.hit, nil, "no contact (under the floor)")
  T.eq(u.start, nil, "under the floor: no pass")
  T.ok(#passes(u.game, u.ev0, "skip", "sight") > 0, "the sight hold")
  -- (0.4.8 fix I) the log of a long sight hold: the record again every PASS_LOG_REPEAT_SIGHT 2 s with its sight,
  -- need and needSpawn, and the bold condition that holds it (boldWhy "floor", with floor, hardMin, boldDiv)
  local dtF = u.game.t / max(u.game.frame, 1)
  local holds, gapMax, why, reps = {}, 0, {}, 0
  for _, e in ipairs(events(u.game, "pass", u.ev0)) do
    if e.rec.phase == "skip" and e.rec.why == "sight" then holds[#holds + 1] = {t = e.frame * dtF, rec = e.rec} end
  end
  for i, h in ipairs(holds) do
    if i > 1 then gapMax = max(gapMax, h.t - holds[i - 1].t) end
    if (h.rec.n or 0) >= 1 then reps = reps + 1 end
    if h.rec.boldWhy then
      why[h.rec.boldWhy] = (why[h.rec.boldWhy] or 0) + 1
      T.ok(h.rec.floor and h.rec.hardMin and h.rec.boldDiv and h.rec.sight and h.rec.need and h.rec.needSpawn,
        "boldWhy with floor, hardMin, boldDiv, sight, need, needSpawn")
    end
  end
  local whys = {}
  for k, n in pairs(why) do whys[#whys + 1] = k .. " " .. n end
  io.write(string.format("  under the floor: %d sight records over %.1f s, largest gap %.2f s, %d repeats; boldWhy %s\n",
    #holds, #holds > 0 and holds[#holds].t - holds[1].t or 0, gapMax, reps, table.concat(whys, ", ")))
  T.ok(#holds >= 4 and reps >= 2, "the unchanged sight hold logged again: " .. #holds .. " records, " .. reps
    .. " repeats")
  T.ok(gapMax <= 3, string.format("at most ~2 s (+ an observation round) between the sight records: %.2f s", gapMax))
  T.ok((why.floor or 0) >= 1, "boldWhy floor on the hold")
  -- without boldSightSlack (as before 0.4.5): no bold start; trusted only once closer in (a shorter needSpawn)
  local n = caseA({sight = BOLD_SIGHT, maxS = 15, style = function(S) S.fearless.boldSightSlack = nil end})
  io.write(line("(e) sight " .. BOLD_SIGHT .. " m without boldSightSlack", n))
  T.eq(n.hit, nil, "no contact (no bold)")
  T.ok(n.rec == nil or n.rec.sight_by ~= "bold", "without boldSightSlack: never bold")
  T.ok(n.start == nil or n.start > r.start + 1, string.format("later than the bold start: %s vs %s",
    tostring(n.start), tostring(r.start)))
  -- every bold start of every run: its sight over its logged floor + SIGHT_HYST and the hard minimum + SIGHT_HYST
  local bolds = 0
  for _, x in ipairs({r, u, n}) do
    for _, b in ipairs(passes(x.game, x.ev0, "start")) do
      if b.bold then
        bolds = bolds + 1
        T.ok(b.sight and b.floor and b.hardMin and b.sight >= b.floor + Hy - 0.01 and b.sight >= b.hardMin + Hy - 0.01,
          string.format("a bold start's sight %s over its floor %s and hard minimum %s + %s", tostring(b.sight),
          tostring(b.floor), tostring(b.hardMin), tostring(Hy)))
      end
    end
  end
  T.ok(bolds > 0, "a bold start checked")
end)

-- An oncoming car tracked within the need (slow, far: no conflict with the reservation itself). 0.4.7 pass-047
-- "Rohkea ohitus kaikkialle" (the customer's decision 29.11.): a tracked oncoming car no longer switches the bold
-- sight off, RS.check and validate judge it -> a bold start before it is by, the pass done before the meeting, no
-- contact. (Before: no bold start while it was ahead, the sight hold; the start by trust on the meeting frame.)
T.test("vown pass fit: (f) case A, the bold sight, an oncoming car tracked within the need that the reservation "
  .. "clears -> a bold start before it is by, done before the meeting, no contact", function()
  -- (0.4.7 int-047: the first frame of the own lane after the start, r.laneT)
  local r = caseA({sight = BOLD_SIGHT, oncoming = {s = 300, v = 3}, maxS = 40, after = 30,
    onFrame = function(game, _, rr, st)
      if rr.start and not rr.laneT and st and st.lineNow == "lane" then rr.laneT = game.t - rr.t0 end
    end})
  local brakes = {}
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    if e.rec.action == "brake" then brakes[#brakes + 1] = string.format("%.2f", e.rec.ge_t - r.t0) end
  end
  io.write(line("(f) unknown 5.8 m, sight " .. BOLD_SIGHT .. " m, oncoming at 300 m, 3 m/s", r))
  io.write(string.format("  (f) least body gap to the oncoming car during the pass %s, the own lane %s, guard brakes "
    .. "%s\n", tostring(r.gapOnc), tostring(r.laneT), table.concat(brakes, " ")))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met ~= nil, "the oncoming car went by")
  T.eq(r.rec and r.rec.sight_by, "bold", "a bold start")
  T.ok(r.start and r.met and r.start < r.met, string.format("started before the meeting: start %s met %s",
    tostring(r.start), tostring(r.met)))
  T.ok(r.rec and r.rec.need and r.rec.need > 300, string.format("the car within the need at the start: need %s",
    tostring(r.rec and r.rec.need)))
  T.ok(#passes(r.game, r.ev0, "done") > 0, "the pass done")
  T.ok(clearStart(r))
  -- (0.4.7 int-047: its return on this road without lane counts went onto the full road's line over the centre,
  -- the guard's full brake at 37.5 m/s; now the way back takes the own lane, vown VEH.laneStep)
  T.eq(#brakes, 0, "no guard brake")
  T.ok(r.laneT and r.met and r.met - r.laneT >= 2.5, string.format("the own lane >= 2.5 s before the meeting: lane "
    .. "%s met %s", tostring(r.laneT), tostring(r.met)))
end)

-- 0.4.5 PC fix 3 (Codex on a83173f): a slow oncoming car 0.25 m beyond the need at the start was 0.05 m inside it
-- 0.1 s later, and the committed round's sight went bold -> nil (an abort before the divider). The start's oncFree
-- counts over need + SIGHT_HYST (passBold's margin, as passSightStart's sight), the committed rounds over the need:
-- such a car refuses the bold start; one the start accepted is free on the committed rounds as well. (0.4.7
-- pass-047: a tracked oncoming car no longer counts in oncFree, a crossing car still voids bold (0.4.6 D1 / B2'):
-- the case now with a crossing car.)
T.test("vown pass fit: (f2) a crossing car 0.25 m beyond the need -> no bold start (oncFree over need + SIGHT_HYST); the "
  .. "committed rounds' test over the need", function()
  local r = caseA({maxS = 0.5})
  local st, V = vown(r.game).debugState(), vown(r.game).debugVeh()
  T.ok(st and V, "a run")
  local H = V.RS.SIGHT_HYST
  local need, needSpawn, hm, div = 300, 280, 120, 60
  -- (0.4.8 N1: fearless's floor 0.1 x needSpawn lies under the hard minimum, the larger of both + margin + 5)
  local sight = math.max(V.RS.boldFloor(needSpawn, V.style()), hm) + H + 5
  local saved = st.traffic
  local function at(ds)
    st.traffic = {clock = 1, okT = 1, tracks = {[9] = {class = "crossing", ds = ds}}}
    local start = V.passSightStart(sight, need, needSpawn, V.passBold(need, {}, hm, div, H))
    local committed = V.passSightOk(sight, need, needSpawn, {bold = V.passBold(need, {}, hm, div)})
    st.traffic = saved
    return start, committed
  end
  local s1, c1 = at(need + 0.25)
  local s2, c2 = at(need + H + 0.25)
  local s3, c3 = at(need - 0.05)
  io.write(string.format("vown pass fit (f2): sight %.1f, need %d: ds need + 0.25 -> start %s committed %s; "
    .. "need + %d.25 -> %s / %s; need - 0.05 -> %s / %s\n", sight, need, tostring(s1), tostring(c1), H, tostring(s2),
    tostring(c2), tostring(s3), tostring(c3)))
  T.eq(s1, nil, "0.25 m beyond the need: no bold start")
  T.eq(c1, "bold", "(the committed rounds: free over the need)")
  T.eq(s2, "bold", "beyond need + SIGHT_HYST: a bold start")
  T.eq(c2, "bold", "and its committed rounds bold")
  T.eq(s3, nil, "within the need: no start")
  T.eq(c3, nil, "nor a committed round (the abort)")
end)

-- A car the game respawns standing just beyond the seen edge right after the bold start (the unseen stretch the
-- customer trusts): the pass's own checks take it, no contact. 0.4.6 T (reserveTail 2 -> 1 s): the oncoming lane
-- is reserved 1 s past the return, the standing car (~280 m ahead) is reached after that, so the pass is done
-- and the car met back in the own lane (before: the 2 s tail took it, the pass given up or back).
T.test("vown pass fit: (g) case A, a bold start, a car respawned standing just beyond the seen edge -> no contact",
  function()
  local spawned = nil
  local r = caseA({sight = BOLD_SIGHT, oncoming = {s = 2300, v = 0}, after = 12,
    onFrame = function(game, F, rr, st)
      if spawned and st and st.pass and st.pass.done and not rr.doneT then rr.doneT = game.t - rr.t0 end
      local b = spawned and FT.boxes(F)[ONC]
      if b and not rr.metX and b.y < game.car.y then
        rr.metX, rr.metCarX = game.car.x, b.x
        rr.metPass = st and st.pass and not st.pass.done and "on" or "off"
      end
      if rr.start and not spawned and st and st.pass then
        local Lb = (#game.names - 1) * 5
        local y = game.car.y + 3.6 + BOLD_SIGHT + 2
        FT.respawn(F, ONC, Lb - y)
        spawned = {t = game.t - rr.t0, y = y, crossed = st.pass.crossed}
      end
    end})
  local ab = aborts(r)[1]
  io.write(line("(g) unknown 5.8 m, sight " .. BOLD_SIGHT .. " m, a respawn standing beyond the edge", r))
  io.write(string.format("  respawned at %s s %s m ahead of the rear axle (crossed %s): abort %s, done %s at %s s, "
    .. "met %s s at x %s (the car's %s)\n", tostring(spawned and spawned.t), tostring(spawned and BOLD_SIGHT + 5.6),
    tostring(spawned and spawned.crossed), tostring(ab and ab.why), tostring(#passes(r.game, r.ev0, "done") > 0),
    tostring(r.doneT), tostring(r.met), tostring(r.metX), tostring(r.metCarX)))
  T.ok(spawned ~= nil, "the car came in after the start")
  T.eq(r.rec and r.rec.sight_by, "bold", "a bold start")
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met ~= nil and r.doneT ~= nil and r.doneT < r.met, string.format("the pass done before the car is met: "
    .. "done %s met %s", tostring(r.doneT), tostring(r.met)))
  T.eq(r.metPass, "off", "met with no pass under way")
  T.ok(r.metX and r.metCarX and r.metX * r.metCarX < 0 and abs(r.metX) > 0.5, string.format("met in the own lane: "
    .. "x %.2f, the standing car's %.2f", r.metX or 0, r.metCarX or 0))
end)

-- (d) An oncoming car 300 m ahead at 15 m/s. 0.4.7 pass-047 (the customer's margins, oncomingGap 0.6, reserveTail
-- 0.5): a start before it is by is intended when the meeting is clear by oncomingGap; no contact.
T.test("vown pass fit: (d) case A with an oncoming car 300 m ahead -> no contact; a start before it only clear of "
  .. "it by oncomingGap", function()
  local r = caseA({oncoming = {s = 300, v = 15}})
  io.write(line("(d) unknown 5.8 m, oncoming at 300 m", r))
  io.write(string.format("  (d) least body gap to the oncoming car during the pass %s\n", tostring(r.gapOnc)))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.met ~= nil, "the oncoming car went by")
  T.ok(clearStart(r))
end)

-- Codex 5e/5f #2: VEH.passSightOk (every acceptance's and the pre-divider check's sight) trusts the tracking
-- only on a valid, recent traffic picture (fearless_vtraffic T.okT / T.readBad); "seen" needs none.
T.test("vown pass fit: sight trust refused on a stale or failed traffic picture, seen unaffected", function()
  local game = newGame({segments = {{len = 300}}})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st and V, "a run's state")
  local saved = st.traffic
  local ok, err = pcall(function()
    local RS = V.RS
    st.traffic = {tracks = {}, clock = 10, okT = 9.9}
    T.eq(V.passSightOk(250, 300, 200), "trust", "a picture 0.1 s old: trust")
    st.traffic.okT = 10 - RS.PIC_AGE - 0.1
    T.eq(V.passSightOk(250, 300, 200), nil, "older than PIC_AGE: no trust")
    st.traffic.okT, st.traffic.readBad = 10, true
    T.eq(V.passSightOk(250, 300, 200), nil, "the last read failed: no trust")
    T.eq(V.passSightOk(300, 300, 200), "seen", "seen: the picture plays no part")
    st.traffic = {tracks = {}, clock = 10}
    T.eq(V.passSightOk(250, 300, 200), nil, "no successful sample yet: no trust")
    st.traffic = nil
    T.eq(V.passSightOk(250, 300, 200), nil, "no tracking: no trust")
  end)
  st.traffic = saved
  if not ok then error(err, 0) end
end)


-- (q113) A one-way carriageway of two lanes, 7.2 m on the map, the lead in its middle: 2.65 m beside it, the
-- pass needs ~2.85. Its asphalt reaches x 6.2 on the right and goes on to the left (the opposite carriageway).
local function wayCase(wide)
  local low, offs = math.huge, {}
  local r = run({hw = 3.6, lanes = "++", offset = 0, vL = 13, maxS = 25, after = 12, onFrame = function(game, _, rr, st)
    local g = game.genv
    if wide and not rr.terrain then
      rr.terrain = true
      local tb = {getMaterialIdxWs = function(_, p) return p.x <= 6.2 and 0 or 1 end,
        getMaterial = function(_, i) return {getGroundmodelName = function() return i == 0 and "ASPHALT" or "GRASS" end} end}
      rawset(g, "scenetree", {findClassObjects = function() return {"tb"} end, findObject = function() return tb end})
      rawset(g, "core_terrain", {getTerrainHeight = function() return 0 end})
      g.be.getSurfaceHeightBelow = function() return 0 end
      local W, gp = require("fake_world"), {}
      g.map.getGraphpath = function() return gp end
      g.map.findClosestRoad = function(p) return W.findBestRoad(game, p, W.vec3(0, 1, 0)) end
    end
    low = min(low, game.car.x)
    if st and not st.pass and game.t - rr.t0 < 2 then offs[#offs + 1] = game.car.x end
    rr.xMax = max(rr.xMax or -99, game.car.x)
  end})
  r.low, r.x0 = low, offs[#offs]
  return r
end

T.test("vown pass fit: (q113) a one-way carriageway's paved shoulder -> passed on it, never on the median side", function()
  local n = wayCase(false)
  T.eq(n.start, nil, "the map's width alone: no pass") T.eq(n.hit, nil, "no contact")
  local r = wayCase(true)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.start ~= nil, "passed: " .. skipLine(r.game, r.ev0))
  T.eq(r.rec.mode, "lanes", "in the own lanes")
  T.ok(#passes(r.game, r.ev0, "done") > 0, "done: " .. skipLine(r.game, r.ev0))
  T.ok(r.xMax + 0.925 > 3.6 and r.xMax + 0.925 < 6.2, string.format("the body on the shoulder: %.2f", r.xMax + 0.925))
  T.ok(r.low - 0.925 > -3.6, string.format("never past the map's width on the median side: %.2f", r.low - 0.925))
  T.near(r.x0, n.x0, 0.05, "the own lane's place before the pass as without the shoulder")
  local e = events(r.game, "path", r.ev0)
  local last = e[#e].rec
  T.ok(last.way_n > 0 and last.way_l == 0 and last.way_r == 2.5, "the path row: " .. tostring(last.way_l) .. " " .. tostring(last.way_r))
end)
