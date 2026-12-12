-- fearless/parked: a parked car ahead as a synthetic cell probe for the
-- evasion decision (docs/v0.4-traffic-plan.md 3.2, 5, 10.4). Pure maths, no
-- game globals: fearless_vown passes fearless/traffic's state (tracked,
-- projected and classified) and the route window, and hands the result to
-- fearless/evader as ctx.obs, so a parked car is passed the 0.3.6 way
-- (fearless/evader + fearless/cons) without a new evasion logic.
--
--   probe(T, win, ego, opts) -> obs | nil
--        the nearest blocker whose body lies ahead of the own front on win
--        (ego.s + ego.front <= its near face, at most opts.reach =
--        cons.LOCAL_REACH beyond it) and on the road (its side projection
--        meets [-hwL, hwR]: the road's edges on win, from win's hw
--        (HW_DEFAULT when missing) and the window's offset from the route,
--        dev), not on opts.skip. A blocker is a track of class "parked", or
--        (0.4.2 9b, docs/v0.4.2-meet-plan.md 8.4; only with opts.corridor)
--        one standing still (stillFor) BLOCK_STILL_S or longer whose padded
--        box meets the own driving corridor and whose body faces the other
--        way (FACING_COS: a stopped oncoming car in the way; its class
--        unchanged), or (0.4.3, only with opts.corridor and opts.stuckWait)
--        one facing the own way (within TR.LEAD_DEG: a lead or a queue car,
--        class "stopped" or "lead" below TR.STILL_V) standing still
--        opts.stuckWait or longer whose padded box meets the corridor (the
--        fearless mode's standing car, gone round like a parked car; without
--        opts.stuckWait such a car is none: fearless_vown's traffic wait and
--        overtake). ego = {s (the rear axle on win), front
--        (m from it), hint (optional: P.project's)}. opts = {step (cell
--        spacing, STEP), pad (PARK_PAD), reach, skip ({[obs id or track id]
--        = true} or function(obsId, trackId, kind) -> bool: the cars already
--        decided, e.g. the evader's listed or passed ones; kind = the
--        blocker's branch: "parked", "other" (9b) or "same" (stuckWait)), now (the
--        observation's clock: obs.t), corridor ({lo, hi}: lat on win, or
--        function(s) -> lo, hi at win's s: the own driving corridor; nil =
--        class "parked" only), shoulder (m beyond each road edge the cells
--        reach, at most probe.P_MAX, MEET_SHOULDER from fearless_vown: nil =
--        none, see cells; used only when the nearest blocker is not class
--        "parked" - a parked car's probe is the road's alone, its members
--        the parked cars, as before 9b - except with opts.stuckWait: the
--        fearless mode may use a flat shoulder beside a parked car too,
--        0.4.3 L2), queueSkip (0.4.3 C: true = a class
--        "parked" car behind a queue car is no blocker - not the nearest,
--        not a member - when a standing track (class "stopped", or "lead"
--        below TR.STILL_V: a moving lead covers nothing for long) stands
--        between the own front and its near face (that car's far face <=
--        its near face + QUEUE_TOL, its near face >= the own front) and that
--        car's lat interval meets its own: reaching it means passing the
--        queue car first, fearless/pass's group; nil = as before; a
--        stuckWait car behind a queue car is covered the same way),
--        standing (track ID set): the held queue to probe as one obstacle,
--        stuckWait (0.4.3: s, style.stuckWait; nil = no same-way blocker),
--        reachSame (m: such a car is the nearest one this far, at least
--        reach; nil = reach)}.
--        obs = {id = id(track id), track = track id, d (own front to its near
--        face along win), lat (its centre's offset on win), x, y, z (its
--        centre), t = opts.now, retry = true (fearless/evader: a rejection is
--        never final), src = "traffic", members = {the blockers' track ids in
--        the probe}, probe = {state = "done", mapped = true, own = true, long
--        = false, cells = {{lat, state}} (every step over [-hwL, hwR], with
--        the shoulder (above) on to the shoulder's end: "occ" within the side
--        projection + pad of every blocker (skipped ones too) whose
--        s-interval meets the nearest one's - with the shoulder of every
--        tracked car there, any class, also wholly beyond the edge (8.2) -
--        else "free"; one "unk" cell beyond: without the shoulder a pass
--        on the shoulder is not offered, with it fearless/evader's shoulder
--        candidate is validated by its swept ground probe), hits = {lat},
--        runs = {{lo, hi, sFront, sBack, long = false}} (each occupying
--        box: lat interval, s faces; the members' and, with the shoulder,
--        the other cars'), sFront (the nearest one's near face), sBack (the
--        farthest far face of the members), len, age = 0}}.
--        Two parked cars one after the other are two obstacles (the second
--        is found once the first is skipped: the evader decides it beside
--        the active list, 0.3.6 decision 4); two side by side are one probe
--        whose cells may hold no gap wide enough (the evader rejects, a retry).
--   cells(hwL, hwR, step, boxes, opts) -> cells | nil
--        the synthetic cells across [-hwL, hwR] (lat on win, right-positive):
--        n = ceil((hwL + hwR) / step) spacings, a cell at each of the n + 1
--        places, "occ" within any box's [lo, hi], else "free", and one "unk"
--        cell beyond each edge; nil when the road has no width (also
--        fearless/pass's probe). opts.shoulder = m (at most probe.P_MAX):
--        the cells go on past each edge at the same spacing as far as m
--        ("occ" in a box, else "free"), then the one "unk"; without it the
--        cells are the road's alone.
--   id(trackId) -> "veh:" .. trackId (never one of fearless_vobstacle's numbers)
--   trackOf(id) -> the track id of such an id (a number when it reads as one), or nil
local M = {}

local P = require("fearless/path")
local CN = require("fearless/cons")
local PR = require("fearless/probe")
local TR = require("fearless/traffic")

M.PARK_PAD = 0.2      -- m around a parked car's box: the measurement's error (style.guardLat0's size)
M.STEP = 0.25         -- m: the synthetic cells' spacing
M.HW_DEFAULT = 3.5    -- m: the road half-width where win carries none
M.DZ = 3              -- m: a car this far above or below win is on another level
M.PREFIX = "veh:"
M.BLOCK_STILL_S = 3   -- s standing still: a car in the own corridor blocks it (0.4.2 9b plan 8.4) ...
-- ... when its body faces the other way: the cos of its heading against the
-- window's below this (fearless/traffic's oncoming threshold, ONCOMING_DEG)
M.FACING_COS = math.cos(math.rad(TR.ONCOMING_DEG))
M.MEET_SHOULDER = 2.5 -- m beyond each road edge: the shoulder a blocker's probe reaches (plan 4.2, 8.10)
M.FIELD_SHOULDER = 3.5 -- m of candidate ground for a close standing meeting on a loose road
M.CRAWL_V = 2         -- m/s
M.QUEUE_TOL = 1       -- m: opts.queueSkip: a queue car's far face this far past a parked car's near face still covers it
-- opts.stuckWait: a standing car facing the own way within TR.LEAD_DEG of the window (the lead cone)
M.SAME_COS = math.cos(math.rad(TR.LEAD_DEG))
-- the classes of a queue car that covers a parked car behind it (opts.queueSkip)
local QUEUE = {lead = true, stopped = true}

local abs, min, max, cos, sin, ceil = math.abs, math.min, math.max, math.cos, math.sin,
  math.ceil

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

function M.id(trackId) return M.PREFIX .. tostring(trackId) end

function M.trackOf(id)
  if type(id) ~= "string" or id:sub(1, #M.PREFIX) ~= M.PREFIX then return nil end
  local rest = id:sub(#M.PREFIX + 1)
  return tonumber(rest) or rest
end

-- The window's offset from the raw route (its samples' dev) at s.
local function devAt(win, s)
  local pts = win.pts
  local i = 1
  while i < #pts - 1 and pts[i + 1].s < s do i = i + 1 end
  local a, b = pts[i], pts[i + 1] or pts[i]
  local da, db = finite(a.dev) and a.dev or 0, finite(b.dev) and b.dev or 0
  local len = b.s - a.s
  local t = len > 1e-9 and min(1, max(0, (s - a.s) / len)) or 0
  return da + (db - da) * t
end

local function skipped(skip, obsId, trackId, kind, squeeze)
  if type(skip) == "table" then return skip[obsId] == true or skip[trackId] == true end
  if type(skip) == "function" then return skip(obsId, trackId, kind, squeeze) == true end
  return false
end

-- A track's box on win: its s faces and lat interval (padded), or nil when
-- it is not beside win (beyond its ends, another level, off the road: beyond
-- the road's edges widened by sh m, 0 = the road's).
local function boxOn(win, tr, ego, pad, sMax, sh)
  local c = P.project(win, tr.x, tr.y, ego.hint, tr.z)
  if not (c.s > 0 and c.s < win.length) or c.s < ego.s or c.s > sMax then return nil end
  local p = P.pointAt(win, c.s)
  if finite(tr.z) and finite(p.z) and abs(tr.z - p.z) > M.DZ then return nil end
  local hl, hw = (finite(tr.len) and tr.len or 4.5) / 2, (finite(tr.wid) and tr.wid or 1.9) / 2
  local yaw = finite(tr.byaw) and tr.byaw or 0
  local fx, fy = cos(yaw), sin(yaw)
  local sF, sB, lo, hi = math.huge, -math.huge, math.huge, -math.huge
  for _, k in ipairs({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}) do
    local x = tr.x + k[1] * hl * fx + k[2] * hw * fy
    local y = tr.y + k[1] * hl * fy - k[2] * hw * fx
    local q = P.project(win, x, y, c.i, tr.z)
    sF, sB, lo, hi = min(sF, q.s), max(sB, q.s), min(lo, q.lat), max(hi, q.lat)
  end
  local road = finite(p.hw) and p.hw > 0 and p.hw or M.HW_DEFAULT
  local dev = devAt(win, c.s)
  local hwL, hwR = max(0, road + dev), max(0, road - dev)
  lo, hi = lo - pad, hi + pad
  sh = sh or 0
  if hi < -hwL - sh or lo > hwR + sh then return nil end
  return {tr = tr, road = hi >= -hwL and lo <= hwR, sF = sF - pad, sB = sB + pad, lo = lo, hi = hi, lat = c.lat, hwL = hwL, hwR = hwR}
end

local function cellState(lat, boxes)
  for _, b in ipairs(boxes) do
    if lat >= b.lo - 1e-9 and lat <= b.hi + 1e-9 then return "occ" end
  end
  return "free"
end

function M.cells(hwL, hwR, step, boxes, opts)
  local n = ceil((hwL + hwR) / step - 1e-9)
  if n < 1 then return nil end
  local dl = (hwL + hwR) / n
  local sh = type(opts) == "table" and finite(opts.shoulder) and min(max(opts.shoulder, 0), PR.P_MAX) or 0
  -- the shoulder's cells at the road's spacing, as far as sh beyond each edge
  local k = sh > 0 and math.floor(sh / dl + 1e-9) or 0
  local cells = {{lat = -hwL - (k + 1) * dl, state = "unk"}}
  for i = k, 1, -1 do
    local lat = -hwL - i * dl
    cells[#cells + 1] = {lat = lat, state = cellState(lat, boxes)}
  end
  for i = 0, n do
    local lat = -hwL + i * dl
    cells[#cells + 1] = {lat = lat, state = cellState(lat, boxes)}
  end
  for i = 1, k do
    local lat = hwR + i * dl
    cells[#cells + 1] = {lat = lat, state = cellState(lat, boxes)}
  end
  cells[#cells + 1] = {lat = hwR + (k + 1) * dl, state = "unk"}
  return cells
end

local function before(a, b)
  if abs(a.sF - b.sF) > 1e-9 then return a.sF < b.sF end
  return tostring(a.tr.id) < tostring(b.tr.id)
end

-- The corridor's lat interval over [sF, sB] on win (opts.corridor: {lo,
-- hi} or function(s) -> lo, hi; a function is taken at both faces and the
-- middle, their union), or nil.
local function corridorOver(cor, sF, sB)
  if type(cor) == "table" then
    if finite(cor.lo) and finite(cor.hi) then return cor.lo, cor.hi end
    if finite(cor[1]) and finite(cor[2]) then return cor[1], cor[2] end
    return nil
  end
  if type(cor) ~= "function" then return nil end
  local lo, hi = math.huge, -math.huge
  for _, s in ipairs({sF, (sF + sB) / 2, sB}) do
    local a, b = cor(s)
    if finite(a) and finite(b) then lo, hi = min(lo, a), max(hi, b) end
  end
  if lo > hi then return nil end
  return lo, hi
end

-- A track standing still the stuckWait branch's way: class "stopped", or
-- "lead" below TR.STILL_V, still stuck s or longer (stuck nil: never).
local function stuckStill(tr, stuck)
  return stuck ~= nil and finite(tr.stillFor) and tr.stillFor >= stuck
    and (tr.class == "stopped" or (tr.class == "lead" and (tr.speed or 0) < TR.STILL_V))
end

-- Whether box b (boxOn's) is a blocker, and which: "parked" (a parked
-- car); "other" (0.4.2 9b plan 8.4, 8.10: one standing still BLOCK_STILL_S
-- in the corridor facing the other way, a stopped oncoming car); "same"
-- (0.4.3, stuck = opts.stuckWait: one facing the own way within the lead
-- cone standing still stuck s in the corridor - without stuck a lead or a
-- queue is fearless_vown's traffic wait and overtake, not this probe's);
-- else nil.
local function blocks(b, cor, win, stuck)
  local tr = b.tr
  if tr.class == "parked" then return "parked" end
  if cor == nil then return nil end
  local other = finite(tr.stillFor) and tr.stillFor >= M.BLOCK_STILL_S
  local same = stuckStill(tr, stuck)
  if not (other or same) then return nil end
  local p = P.pointAt(win, (b.sF + b.sB) / 2)
  if not (finite(p.tx) and finite(p.ty)) then return nil end
  local yaw = finite(tr.byaw) and tr.byaw or 0
  local c = cos(yaw) * p.tx + sin(yaw) * p.ty
  -- (q134) "same" is every standing own-side car not facing the other way: one yawed across the lane
  -- (a crash, between the lead and the oncoming cones) is class "stopped", the pass yields it as
  -- standing (VEH.passYields) and would otherwise find nobody to take it
  local kind = (other and c < M.FACING_COS and "other") or (same and c >= M.FACING_COS and "same") or nil
  if not kind then return nil end
  local lo, hi = corridorOver(cor, b.sF, b.sB)
  if lo ~= nil and b.hi >= lo and b.lo <= hi then return kind end
  return nil
end

-- A standing same-way car mostly over the divider, beside an occupied
-- opposing lane on a two-lane road. Try the remaining asphalt on the right.
local function queueSqueeze(T, win, b, pad)
  local tr, p = b.tr, b.tr.pr
  if not (p and p.d < 0 and (p.lf == nil or p.lf == 1) and (p.lb == nil or p.lb == 1)
    and not (tr.vUnk or tr.velBad or tr.dirBad) and finite(tr.speed) and tr.speed < TR.STILL_V) then return false end
  local edge = b.hi - pad + devAt(win, (b.sF + b.sB) / 2)
  if edge <= 0 or edge > 1 then return false end
  for _, other in pairs(T.tracks) do
    if other.pr and other.pr.d < 0 and (other.cosPsi or 1) < M.FACING_COS
      and (other.class == "oncoming" or other.class == "parked")
      and finite(other.ds) and other.ds >= 0 and other.ds <= (tr.ds or 0) + 30
      and finite(other.speed) and other.speed < TR.STILL_V
      and not (other.vUnk or other.velBad or other.dirBad) then return true end
  end
  return false
end

function M.probe(T, win, ego, opts)
  opts = type(opts) == "table" and opts or {}
  if type(T) ~= "table" or type(T.tracks) ~= "table" or type(win) ~= "table" or type(win.pts) ~= "table"
    or type(ego) ~= "table" or not finite(ego.s) then
    return nil
  end
  local step = finite(opts.step) and opts.step > 0.01 and opts.step or M.STEP
  local pad = finite(opts.pad) and opts.pad >= 0 and opts.pad or M.PARK_PAD
  local reach = finite(opts.reach) and opts.reach or CN.LOCAL_REACH
  local sh = finite(opts.shoulder) and opts.shoulder > 0 and min(opts.shoulder, PR.P_MAX) or nil
  local survey = opts.field and M.FIELD_SHOULDER or sh
  local stuck = finite(opts.stuckWait) and opts.stuckWait >= 0 and opts.stuckWait or nil
  -- (a stuckWait car is decided from farther: opts.reachSame, at least reach)
  local reachS = stuck and finite(opts.reachSame) and max(opts.reachSame, reach) or reach
  local egoFront = ego.s + (finite(ego.front) and ego.front or 3.6)
  local boxes, others, near = {}, {}, nil
  local standing = opts.standing or {}
  -- opts.queueSkip: the queue cars' boxes on the road ahead of the own front
  local queue = {}
  if opts.queueSkip == true then
    for _, tr in pairs(T.tracks) do
      if QUEUE[tr.class] and finite(tr.x) and finite(tr.y) and (tr.class == "stopped" or (tr.speed or 0) < TR.STILL_V) then
        local b = boxOn(win, tr, ego, pad, egoFront + reachS + 10, 0)
        if b and b.sF >= egoFront then queue[#queue + 1] = b end
      end
    end
  end
  local function covered(b, kind)
    if kind ~= "parked" and kind ~= "same" then return false end
    for _, q in ipairs(queue) do
      if q.sB <= b.sF + M.QUEUE_TOL and q.hi >= b.lo and q.lo <= b.hi then return true end
    end
    return false
  end
  for _, tr in pairs(T.tracks) do
    if finite(tr.x) and finite(tr.y) then
      local cand = tr.class == "parked" or (opts.corridor ~= nil and ((finite(tr.stillFor)
        and tr.stillFor >= M.BLOCK_STILL_S) or stuckStill(tr, stuck)))
      local member = standing[tr.id]
      if cand or sh or member then
        -- (the coarse cut: its centre within reach + a car length beyond the own front)
        local b = boxOn(win, tr, ego, pad, egoFront + reachS + 10, survey)
        local kind = b and b.road and (member and "same" or cand and blocks(b, opts.corridor, win, stuck))
        if kind and (member or not covered(b, kind)) then
          b.queueSqueeze = opts.queueSqueeze and kind == "same" and queueSqueeze(T, win, b, pad) or nil
          boxes[#boxes + 1] = b
          if (b.sF >= egoFront or member and b.sF + pad >= egoFront)
            and b.sF - egoFront <= (kind == "same" and reachS or reach)
            and not skipped(opts.skip, M.id(tr.id), tr.id, kind, b.queueSqueeze)
            and (not near or before(b, near)) then
            b.closeMeeting = opts.field and kind == "other" and not (tr.vUnk or tr.velBad or tr.dirBad)
              and finite(tr.speed) and tr.speed < TR.STILL_V
              and b.sF - egoFront <= 8 or nil
            near = b
          end
        elseif b and sh then
          others[#others + 1] = b
        end
      end
    end
  end
  if not near then return nil end
  -- the shoulder only round a car standing in the way (8.4); a parked car's
  -- probe stays the road's alone, its members the parked cars (as before 9b),
  -- except in the fearless mode (opts.stuckWait, 0.4.3 L2: a flat shoulder
  -- beside a parked car may be used; the evader's swept ground probe decides)
  local group = standing[near.tr.id]
  local parkedNear = not group and near.tr.class == "parked"
  if parkedNear and not stuck then sh = nil end
  if near.closeMeeting and opts.field then sh = survey end
  -- every blocker beside the nearest one's stretch blocks its cells (with
  -- the shoulder every other tracked car there as well, 8.2)
  local members, occ = {}, {}
  local endS = near.sB
  if group then
    for _, b in ipairs(boxes) do
      if standing[b.tr.id] then endS = max(endS, b.sB) end
    end
  end
  for _, b in ipairs(boxes) do
    if b.sB >= near.sF and b.sF <= endS and (not parkedNear or b.tr.class == "parked") then
      if not group or standing[b.tr.id] then members[#members + 1] = b end
      occ[#occ + 1] = b
    end
  end
  for _, b in ipairs(sh and others or {}) do
    if b.sB >= near.sF and b.sF <= endS then occ[#occ + 1] = b end
  end
  table.sort(members, function(a, b) return a.lo < b.lo end)
  table.sort(occ, function(a, b) return a.lo < b.lo end)
  local cells = M.cells(near.hwL, near.hwR, step, occ, sh and {shoulder = sh} or nil)
  if not cells then return nil end
  local runs, ids, sB = {}, {}, near.sB
  for _, b in ipairs(occ) do
    runs[#runs + 1] = {lo = b.lo, hi = b.hi, sFront = b.sF, sBack = b.sB, long = false}
  end
  for _, b in ipairs(members) do
    ids[#ids + 1] = b.tr.id
    sB = max(sB, b.sB)
  end
  local tr = near.tr
  return {id = M.id(tr.id), track = tr.id, d = max(0, near.sF - egoFront), lat = near.lat, x = tr.x, y = tr.y,
    z = finite(tr.z) and tr.z or 0, t = opts.now, retry = true, src = "traffic", members = ids, standing = group or nil,
    queueSqueeze = near.queueSqueeze, crawl = near.closeMeeting,
    probe = {state = "done", mapped = true, own = true, long = false, cells = cells, hits = {near.lat},
      runs = runs, sFront = near.sF, sBack = sB, len = sB - near.sF, age = 0}}
end

return M
