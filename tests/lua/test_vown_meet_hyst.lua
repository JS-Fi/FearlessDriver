-- (q161) The meeting record's hysteresis (VEH.meetStep) and the meeting cap's
-- rise limit (VEH.meetCapRise): game log 220832 ge 162.8-165.3 had 8 meet
-- probe(need)/drop(fits) pairs in 1.3 s on a narrow road with an oncoming car
-- (the room hovering at the need) and the cap flipping 12.5 <-> 25 m/s.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local H = require("ge_drive")
local vown, newGame, startOwn = H.vown, H.newGame, H.startOwn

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

local STATE_KEYS = {"t", "traffic", "laneMeet", "meetLane", "meetReprobe", "laneMode", "man", "dims", "path",
  "meetCap", "meetCapRise", "meetGapHold", "laneCaps", "profDirty"}
local HW, SPARE = 0.93, 0.25
local NEED = 2 * HW + 2 * SPARE

-- meetStep on a scripted room: roomAt(t) at 10 Hz for dur seconds. Returns the
-- number of records created, the drop events and the record at the end.
local function runMeetStep(st, V, roomAt, dur, t0)
  local saved = {V.narrowSpan, V.meetSpare, V.planPic, V.zonePending, V.meetEnv}
  local room = 0
  V.narrowSpan = function() return nil, room end
  V.meetSpare = function() return SPARE end
  V.planPic = function() return true end
  V.zonePending = function() return false end
  V.meetEnv = function() return 1 end
  local creates, drops, last = 0, {}, st.meetLane
  local ok, err = pcall(function()
    local c = {send = function(kind, _, row)
      if kind == "meet" and row.phase == "drop" then drops[#drops + 1] = {t = st.t, reason = row.reason} end
    end}
    for i = 0, math.floor(dur * 10 + 0.5) do
      st.t = (t0 or 100) + i / 10
      room = roomAt(st.t - (t0 or 100))
      V.meetStep(c, nil, nil)
      if st.meetLane ~= nil and st.meetLane ~= last then creates = creates + 1 end
      last = st.meetLane
    end
  end)
  V.narrowSpan, V.meetSpare, V.planPic, V.zonePending, V.meetEnv = saved[1], saved[2], saved[3], saved[4], saved[5]
  if not ok then error(err, 0) end
  return creates, drops, st.meetLane
end

local function setupMeeting(st)
  st.traffic = {tracks = {[50509] = {id = 50509, gen = 1, class = "oncoming", d = -1.75}}}
  st.laneMeet = {id = 50509, class = "oncoming", narrow = true, vO = 12, ds = 60, gap = 40, len = 4.5}
  st.laneMode, st.man, st.meetLane, st.meetReprobe = "lane", nil, nil, nil
  st.dims = {front = 3.7, rear = 0.9, halfWidth = HW}
  st.path = st.path or {pts = {}}
end

T.test("vown meet hyst q161: room oscillating +-0.05 m around the need at 10 Hz makes one record, no drop", function()
  onRun(STATE_KEYS, function(st, V)
    setupMeeting(st)
    local creates, drops, ml = runMeetStep(st, V, function(t)
      return NEED + (math.floor(t * 10 + 0.5) % 2 == 0 and -0.05 or 0.05)
    end, 4)
    T.ok(creates <= 2, "at most one probe per 2 s, got " .. creates)
    T.eq(#drops, 0, "no fits drop while the room hovers at the need")
    T.ok(ml ~= nil, "the record is still live")
  end)
end)

T.test("vown meet hyst q161: a room that clearly fits is dropped after the hold, not at once", function()
  onRun(STATE_KEYS, function(st, V)
    setupMeeting(st)
    local creates, drops = runMeetStep(st, V, function(t)
      return t < 0.5 and NEED - 0.2 or NEED + 0.5
    end, 2)
    T.eq(creates, 1, "one record")
    T.eq(#drops, 1, "dropped once")
    T.eq(drops[1] and drops[1].reason, "fits", "reason fits")
    local held = drops[1] and drops[1].t - 100 - 0.5
    T.ok(held and held >= 0.5 - 1e-6 and held <= 0.7, "dropped after MEET_FIT_HOLD_S, not at once: " .. tostring(held))
  end)
end)

T.test("vown meet hyst q161: after a fits drop no new record within the reprobe time unless the room is clearly short",
  function()
  onRun(STATE_KEYS, function(st, V)
    setupMeeting(st)
    local drops = {}
    -- fits (record made then dropped), then hovering just under the need: no re-create within MEET_REPROBE_T
    local creates, d, ml = runMeetStep(st, V, function(t)
      if t < 0.1 then return NEED - 0.2 end
      if t < 0.8 then return NEED + 0.5 end
      return NEED - 0.1
    end, 1.5)
    drops = d
    T.eq(creates, 1, "only the first record")
    T.eq(#drops, 1, "dropped once")
    T.eq(ml, nil, "no record again within the reprobe time at a small shortfall")
    -- the room clearly falls below the need: a record at once
    local creates2, _, ml2 = runMeetStep(st, V, function() return NEED - 0.5 end, 0.3, 101.5)
    T.ok(creates2 >= 1 and ml2 ~= nil, "a clear shortfall makes the record again")
  end)
end)

-- the cap under a body gap flipping 0.32 <-> 0.5 m at 10 Hz (the log's rebuilt-path flip) stays tight; a clear
-- tightening is immediate (laneCapsStep with a scripted gap, as meet5e Q53)
T.test("vown meet hyst q161: a gap flipping at 10 Hz keeps the tight cap, a real tightening caps at once", function()
  onRun(STATE_KEYS, function(st, V)
    local orig = V.meetBodyGap
    local gap = 0
    V.meetBodyGap = function() return gap end
    local ok, err = pcall(function()
      st.traffic = {tracks = {[62] = {gen = 1}}}
      st.laneMeet = {id = 62, class = "oncoming", vO = 25, ds = 500 * 80 / 105, gap = 500}
      st.laneMode, st.meetCap, st.meetGapHold = "lane", nil, nil
      local sty = V.style()
      local c = {send = function() end}
      local function step(t, g)
        st.t, gap = t, g
        V.laneCapsStep(c, {u = 80})
        return st.meetCap and st.meetCap.v
      end
      local tight = V.meetCapV(0.32, sty, sty.narrowMeet)
      local high = V.meetCapV(0.5, sty, sty.narrowMeet)
      T.ok(high - tight > 8, "the two gaps' caps differ clearly")
      T.near(step(0, 0.32), tight, 1e-9, "tight cap first")
      for i = 1, 30 do
        T.near(step(i / 10, i % 2 == 0 and 0.32 or 0.5), tight, 1e-9, "flipping gap: tight cap at step " .. i)
      end
      -- a sustained wider gap relaxes, then a clearly smaller one caps at once
      for i = 31, 36 do step(i / 10, 0.5) end
      T.near(step(3.7, 0.5), high, 1e-9, "relaxed after the sustained gap")
      T.near(step(3.8, 0.32), tight, 1e-9, "tightening at once")
    end)
    V.meetBodyGap = orig
    if not ok then error(err, 0) end
  end)
end)

