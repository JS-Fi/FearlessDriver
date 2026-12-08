-- fearless_vgear: the own AI's gears (docs/v0.3.5-grip-plan.md 3.9, 8 task
-- 6). The car side of fearless/gear: it reads the game (every API under
-- pcall) and sends the pure module's commands to the gearbox. Only
-- fearless_vown calls it (the game AI's path keeps the arcade gearbox).
--   * begin at the run's start: the gearbox device's type, the player's
--     autoClutch setting, the ratios, the engine's maxRPM / idleRPM and its
--     torque curve (getTorqueData) give fearless/gear's mode. "own" (a manual
--     or sequential box with the auto clutch) sets the realistic gearbox mode;
--     "auto" (an automatic, DCT or CVT) sets it too and leaves the shifting to
--     the game's automatic in the selector's D or S (arcade would select R at
--     every stop and wait neutralSelectionDelay on the throttle): a selector
--     in D or S (electrics.values.gear "D", "S" or "S<gear>") is kept (the
--     player picks sport before the run), any other (P, N, R, M<gear>, a
--     number) gets D through mainController.shiftToGearIndex(D's index in the
--     shift logic's hShifterModeLookup: DCT_SELECTOR / CVT_SELECTOR, an
--     automatic's from its jbeam hShifterModePositions else the DCT one) and
--     is remembered for restoreSelector. An electric car (no gearbox device,
--     an electricMotor device) is "auto" too: the electric shift logic's
--     selector (P R N D, CVT_SELECTOR's indices) into D, R for the back-off
--     as an automatic's, no arcade R / D choice, neutralSelectionDelay nor
--     auto brake. Anything else the arcade mode as before. Event gear_mode {mode, type, reason, selector (found),
--     selector_set ("D" or nil)}. fearless_vdrive saved the player's mode
--     before the start and restores it at the end (either mode).
--   * step every own AI frame after the writes: GEAR.step's command goes to
--     mainController.shiftToGearIndex, a sequential box one step at a time
--     towards it; event shift {from, to, rpm, v, reason, sw (the target
--     gear's synchroWear before, nil when the device has none)} per
--     decision. A manual box (manualGearbox) shifts like the player's lever
--     instead: shiftUpOnDown / shiftDownOnDown once per gear to the target,
--     the lever held in neutral until GEAR.syncRelease gives the synchro its
--     time (from the device's outputAV1, inputAV, gearRatios,
--     shiftMaxSynchroRate, synchroWear), then shiftUpOnUp. The direct
--     shiftToGearIndex shifts two frames after neutral (shiftLogic
--     manualGearbox.lua:185-215, 519-557), too little for an upshift at the
--     limiter: the box ground and wore the synchro (powertrain
--     manualGearbox.lua:99-147, 233-242). A fallback or the run's end
--     releases a held lever. Event synchro_wear {gear, wear, delta, shift
--     (the last decision {from, to, reason, n}), hold ({to, t, av, why} of
--     the last lever release)} when a gear's synchroWear grew (after the
--     grinding ended). The lever is used only while the game's shift logic
--     is idle: the box engaged (gearIndex ~= 0), not isShifting, no command
--     of ours pending, and no shift cut off by a gearbox mode change since
--     a shift last engaged. Its presses count from the logic's own
--     newDesiredGearIndex (shiftLogic manualGearbox.lua:122, 155), which only
--     an engaged shift clears (:559, :574); a mode change mid-shift
--     (setGearboxBehavior -> gearboxBehaviorChanged, :94-101: back to inGear)
--     leaves it set, invisible to us, and no waiting clears it. So after a
--     mode change of ours while a shift ran (the run's start, a fallback, the
--     end: leverStale; also any run starting faster than ROLLING_V, where a
--     press just before the start may not show in isShifting yet) and from
--     neutral the command is the direct shiftToGearIndex, which sets the
--     target explicitly (:185-207; from neutral the game's sync time runs
--     from the last shift, no grind). The
--     lever's hold covers every gear between the start and the target too:
--     gearboxSafety refuses a stacked press that would over-rev (:124-129),
--     the box then engages a gear short of the target, which ends the
--     command (GEAR.step decides again from there, no fallback). The
--     rest of a downshift waits for GEAR.gated as its decision did: a closed
--     gate cancels it (GEAR.step decides again; a pending goal would block
--     its over-rev guard). vown
--     passes the plan's acceleration, the throttle, the lateral use, its
--     emergency (the obstacle stop or the straight stop), the TCS episode and
--     the speed profile; vBend = the lowest profile speed bound by a bend
--     (lim "curve" or "crest") within the braking distance plus BEND_LEAD_S.
--   * obs.reverse (vown's slow back-off, 0.4.4 P1b): own mode R at a
--     standstill (event shift reason "reverse"), gear 1 at a standstill once
--     it ends, past GEAR.step's gates; auto mode
--     the selector's R at a standstill and D again once it ends; arcade
--     selects R by the brake at a standstill itself. obs.revStop (vown: an
--     emergency or a crossing stop) cancels the R request, its first too
--     (0.4.4 P1e). The standstill: the
--     wheels and obs.speed (the body's speed: obs.v is 0 rolling back). The
--     forward selector / gear before R is saved; leaveReverse (fearless_vdrive,
--     every run end) takes a car still in R to neutral at once and into that
--     forward gear under FWD_V (idleStep after the run); neutral (vown's
--     back-off without a forward gear). A shift call returning false fails.
--   * shifting(): isShifting, or a command not engaged yet: vown holds the
--     speed loop's I and the TCS coefficient meanwhile.
--   * Own manuals open the clutch before a stop or low-rpm braking can stall
--     the engine, and restart from 1st after a braking stop.
--   * Faults -> the arcade gearbox for the rest of the run, event
--     gear_fallback {reason, gear, rpm, v}: a command not engaged within
--     ENGAGE_S ("stuck"), the engine not running ("stall"), the rpm over
--     OVERREV_SHARE * maxRPM for OVERREV_S ("overrev"), a shift call that
--     fails ("no_shift"), moving in neutral ("neutral", e.g. the run started
--     rolling in N: GEAR.step cannot tell the gear for the speed) or an error
--     in this module ("error"). Auto mode: no selector index or a failed
--     shiftToGearIndex at the start ("no_select"), no forward gear
--     (gearIndex >= 1) within ENGAGE_S of the first throttle ("no_drive").
--     The run goes on.
--   * restoreSelector(runId): fearless_vdrive's gearbox restore, before the
--     player's mode: the selector the run changed back (realistic first; the
--     M<gear> modes as M1), at a standstill only (wheelspeed under STOP_V:
--     the game's shift logic selects P or R at any speed). Kept past finish.
--   * Launches: a departure from a stop (under STOP_V) with throttle until
--     LAUNCH_END_V or LAUNCH_END_S; its traction control share goes to
--     GEAR.launchLearn into profile.gear (the run's profile, in place, like
--     fearless_vlearn; not into a frozen one) on the surface carrying the
--     most load (fearless_vlearn.contactSurfaces) at the stop. The launch
--     gear: GEAR.launchGear from the profile, the surface and the game's
--     friction. At the end (finish) event gear_summary {mode, reason, shifts,
--     fallback, launches = {{surf, g, share, next}}, launch = profile.gear.launch,
--     grinds (synchro_wear events), synchro = {{g, w}} (the worn gears)}.
--   * addPlan: plan.gear (gearIndex), rpm, gmode ("own" | "auto" | "arcade").
--   * startFor(runId, v) -> g | nil: the M3 start gear (GEAR.startGear) for
--     the move's top speed v, own mode only, from the rpm-per-speed k an
--     earlier run of this car learned (kept across resets; nil before any
--     such run). The run then launches in g and holds it: only an over-rev
--     upshift changes the gear (plan 3.8: no shift at the limit in a turn).
local GEAR = require("fearless/gear")

local M = {}

local STOP_V = 0.5          -- m/s: under this the car is stopped (the launch gear)
local CLUTCH_STOP_V = 1     -- m/s: declutch before the stationary wait (_095313, line 6444)
local CLUTCH_IDLE = 1.35     -- idle share: leave room before rpm sinks below idle (_095313, line 12032)
local CLUTCH_LOCK_IDLE = 3.2 -- idle share: more headroom on hard braking before the wheels lock (_095313)
local HARD_BRAKE = 0.8       -- pedal share: anticipate lock under heavy braking (_095313, no ABS)
local BRAKE_EPS = 0.02       -- pedal share: count light braking even with aPlan at zero (_095313)
local UPSHIFT_BRAKE = 0.1    -- pedal share: allow light speed trim at cruise
local PEND_S = 10           -- s: leaveReverse's way out of R is tried this long
local FWD_V = 2             -- m/s: under this leaveReverse engages the forward gear from neutral
local ROLLING_V = 2         -- m/s: a run starting faster marks the lever stale (beginRun)
local LAUNCH_END_V = 10     -- m/s: a launch ends here ...
local LAUNCH_END_S = 4      -- ... or after this many s
local ROLLBACK_V = 2        -- m/s: a failed start may slide back this fast and still take 1st
local NOSTART_THR = 0.3     -- throttle: a start that holds it ...
local NOSTART_S = 1         -- ... this long without the car moving is no start (a lower launch gear)
local ENGAGE_S = 1.5        -- s: a command not engaged by then is a fault
local OVERREV_SHARE = 1.03  -- of maxRPM: the game's limiter may overshoot maxRPM a little
local OVERREV_S = 0.2       -- s over it
local BEND_LEAD_S = 1       -- s of travel added to the braking distance (the shift itself)
local LAUNCHES_KEPT = 20    -- launches in the summary, at most

local max, min, floor = math.max, math.min, math.floor

local function G(name) return rawget(_G, name) end
local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function round(x, k) return num(x) and floor(x * k + 0.5) / k or nil end

-- mainController.shiftToGearIndex's selector positions (hShifterModeLookup
-- inverted): dctGearbox.lua:66 (also automaticGearbox.lua:664 without jbeam
-- hShifterModePositions) and cvtGearbox.lua:65.
local DCT_SELECTOR = {R = -1, N = 0, P = 1, D = 2, S = 3, ["2"] = 4, ["1"] = 5, M1 = 6}
local CVT_SELECTOR = {R = -1, N = 0, P = 1, D = 2}
local SELECTOR_TYPES = {automaticGearbox = true, dctGearbox = true, cvtGearbox = true}

local kSeen = nil -- the last own run's rpm per (m/s * ratio), for the M3 start gear
local leverStale = false -- a shift cut off by a mode change: the game's desired index may be stale
local st = nil -- {runId, mode, reason, type, s, seq, t, cmd, goal, shifts, launches, ...}
local sel = nil -- {runId, index, from}: the selector an auto run changed (restoreSelector)
local rev = nil -- {runId, n, fwd}: the back-off asked for R in this run (leaveReverse)
local pend = nil -- {n, fwd, age}: the forward gear after leaveReverse, at a standstill (idleStep)
local revGuard = nil -- {runId}: a run that asked for R ended, R not left yet (M.revHold, 0.4.4 P1i 3)

local function electric(key)
  local ok, v = pcall(function() return G("electrics").values[key] end)
  if ok then return v end
  return nil
end

-- vown has just written the commands; the game's electrics still have the
-- previous frame's pedals. Read the current command when available.
local function pedal(key)
  local input = G("input")
  local state = input and input.state and input.state[key]
  return state and num(state.val) and state.val or electric(key .. "_input") or 0
end

local function declutch(open)
  if not open and not st.clutchOpen then return end
  local e = G("electrics").values
  if open then
    if not st.clutchOpen then st.prevClutchOverride = e.clutchOverride end
    -- The controller consumes clutchOverride next frame. The friction clutch
    -- reads clutchRatio now, before the next physics step. Leave clutch_input
    -- to the player: vown uses it to detect takeover during a back-off.
    e.clutchOverride, e.clutchRatio, e.clutch = 1, 0, 1
  elseif e.clutchOverride == 1 then
    e.clutchOverride = st.prevClutchOverride
  end
  st.clutchOpen = open
end

local function setGearboxMode(mode)
  pcall(function() G("controller").mainController.setGearboxMode(mode) end)
end

-- shiftToGearIndex(idx): true when the call ran and did not return false.
local function shiftIndex(idx)
  local ok, res = pcall(function() return G("controller").mainController.shiftToGearIndex(idx) end)
  return ok and res ~= false
end

-- Whether the car stands: the wheels and (when known) the body under STOP_V
-- (locked wheels sliding back are no standstill, Codex P1b review #7).
local function standing(speed)
  local ws = electric("wheelspeed")
  local still = (num(ws) and math.abs(ws) < STOP_V) or (ws == nil and num(speed))
  return still and (not num(speed) or speed < STOP_V)
end

-- The gearbox and the engine as fearless/gear's info and config.
local function deviceInfo()
  local info, eng = {}, nil
  local ok = pcall(function()
    local pt = G("powertrain")
    local gb = pt.getDevice("gearbox")
    if gb == nil then
      -- an electric drivetrain: no gearbox device, a motor (powertrain.lua:913 getDevicesByType)
      info.type = "none"
      local okM, motors = pcall(pt.getDevicesByType, "electricMotor")
      info.electric = okM and type(motors) == "table" and #motors > 0 or nil
      return
    end
    info.type, info.ratios = gb.type, gb.gearRatios
    eng = pt.getDevice("mainEngine")
  end)
  if not ok then info.type = nil end
  if eng then
    pcall(function() info.maxRPM, info.idleRPM = eng.maxRPM, eng.idleRPM end)
    local okT, td = pcall(function() return eng:getTorqueData() end)
    if okT then info.curve = GEAR.curveFromTorqueData(td) end
  end
  if not num(info.maxRPM) then info.maxRPM = electric("maxrpm") end
  if not num(info.idleRPM) then info.idleRPM = electric("idlerpm") end
  local okS, ac = pcall(function() return G("settings").getValue("autoClutch", true) end)
  if okS then info.autoClutch = ac end
  return info
end

-- The gearbox device's synchro data of gear g: the input shaft's AV
-- difference to it, maxSynchroRate, synchroWear, maxSynchroRPMDifference
-- (rad/s); each nil when unreadable.
local function synchroOf(g)
  local av, rate, wear, cap
  pcall(function()
    local gb = G("powertrain").getDevice("gearbox")
    local r = gb.gearRatios[g]
    if num(gb.outputAV1) and num(r) and num(gb.inputAV) then av = gb.outputAV1 * r - gb.inputAV end
    rate = gb.shiftMaxSynchroRate and gb.shiftMaxSynchroRate[g]
    wear = gb.synchroWear and gb.synchroWear[g]
    cap = gb.shiftMaxSynchroAVCapability and gb.shiftMaxSynchroAVCapability[g]
  end)
  return av, rate, wear, cap
end

-- The device's synchroWear {gear = wear} (a copy; nil without one) and isGrindingShift.
local function wearTable()
  local t, grinding = nil, false
  pcall(function()
    local gb = G("powertrain").getDevice("gearbox")
    grinding = gb.isGrindingShift == true
    if type(gb.synchroWear) ~= "table" then return end
    t = {}
    for g, w in pairs(gb.synchroWear) do
      if num(g) and num(w) then t[g] = w end
    end
  end)
  return t, grinding
end

-- The held lever let go (shiftUpOnUp: the shift goes on, manualGearbox.lua:143-150).
local function release()
  local h = st.hold
  if not h then return end
  st.hold = nil
  st.lastHold = {to = h.to, t = round(h.nT, 1000), av = round(h.av, 10), why = h.why or "release"}
  pcall(function() G("controller").mainController.shiftUpOnUp() end)
end

-- Before a gearbox mode change of ours: a shift under way is cut off (see the header).
local function markStale()
  if (st and st.cmd) or electric("isShifting") == true then leverStale = true end
end

local function fallback(c, reason, v)
  declutch(false)
  markStale()
  release()
  st.mode, st.fallback, st.cmd, st.goal = "arcade", reason, nil, nil
  setGearboxMode("arcade")
  c.send("gear_fallback", st.runId, {reason = reason, gear = st.gear, rpm = round(st.rpm, 1), v = round(v, 10)})
end

-- The vehicleController's jbeam hShifterModePositions {mode = index}
-- (controller.lua merges the controller list's entry with v.data[name]), or nil.
local function jbeamPositions()
  local ok, pos = pcall(function()
    local data = G("v").data
    local name, entry = "vehicleController", nil
    for _, c in pairs(type(data.controller) == "table" and data.controller or {}) do
      if type(c) == "table" and type(c.fileName) == "string" and c.fileName:match("vehicleController$") then
        name, entry = c.name or c.fileName, c
        break
      end
    end
    local d = data[name]
    return type(d) == "table" and d.hShifterModePositions or (entry and entry.hShifterModePositions)
  end)
  if ok and type(pos) == "table" then return pos end
  return nil
end

local function selectorMap(gbType)
  if gbType == "dctGearbox" then return DCT_SELECTOR end
  -- (no gearbox device: the electric shift logic's hShifterModeLookup is the CVT's, shiftLogic electricMotor.lua:66)
  if gbType == "cvtGearbox" or gbType == "none" then return CVT_SELECTOR end
  return jbeamPositions() or DCT_SELECTOR
end

-- The selector mode of a gear name (getGearName: "S<gear>" in S, "M<gear>"
-- in the manual mode, else the mode).
local function selectorMode(name)
  if type(name) ~= "string" then return nil end
  if name:match("^S%d*$") then return "S" end
  if name:match("^M%d+$") then return "M1" end
  return name
end

-- Auto mode's start: the selector into D unless it is in D or S. False when
-- it cannot be set.
local function autoSelect(runId, gbType, fields)
  local found = electric("gear")
  if found ~= nil then found = tostring(found) end
  fields.selector = found
  local mode = selectorMode(found)
  if mode == "D" or mode == "S" then return true end
  local map = selectorMap(gbType)
  local d = map.D
  if not num(d) then return false end
  if not pcall(function() G("controller").mainController.shiftToGearIndex(d) end) then return false end
  fields.selector_set = "D"
  sel = {runId = runId, index = mode and map[mode], from = found, ev = gbType == "none" or nil}
  st.selSet = "D"
  return true
end

local function beginRun(runId, c)
  local info = deviceInfo()
  local mode, reason = GEAR.mode(info)
  local s = nil
  if mode == "own" then
    s = GEAR.new({ratios = info.ratios, maxRPM = info.maxRPM, idleRPM = info.idleRPM, curve = info.curve})
    if not s then mode, reason = "arcade", "no_data" end
  end
  st = {runId = runId, mode = mode, reason = reason, type = info.type, s = s,
    seq = info.type == "sequentialGearbox", curve = info.curve ~= nil, t = 0, shifts = 0, launches = {}, overT = 0,
    lever = info.type == "manualGearbox", sw = wearTable(), grinds = 0}
  markStale()
  -- Rolling, a player's press in the frame before the run may have set the
  -- game's desired index while isShifting is still false: the first own shift
  -- is direct. At a standstill a shift engages at once (no AV difference, no
  -- stale index), so a standing start keeps the lever.
  local ws = electric("wheelspeed")
  if num(ws) and math.abs(ws) > ROLLING_V then leverStale = true end
  setGearboxMode((mode == "own" or mode == "auto") and "realistic" or "arcade")
  local fields = {mode = mode, type = info.type, reason = reason}
  if mode == "own" then fields.curve = st.curve end
  local selected = mode ~= "auto" or autoSelect(runId, info.type, fields)
  st.selFound = fields.selector
  c.send("gear_mode", runId, fields)
  if not selected then fallback(c, "no_select", 0) end
end

-- The run's start: the mode, set in the game. True once it ran (the caller
-- sets the arcade mode otherwise).
function M.begin(runId, c)
  if st and st.clutchOpen then declutch(false) end
  st, sel, pend, revGuard = nil, nil, nil, nil
  local ok, err = pcall(beginRun, runId, c)
  if not ok then
    c.sendError("gear", err, runId)
    st = nil
    return false
  end
  return true
end

-- A command not engaged yet, or the game's shift under way (own mode only).
local function busy()
  return st.cmd ~= nil or st.goal ~= nil or electric("isShifting") == true
end

function M.shifting(runId)
  if not st or st.runId ~= runId or st.mode ~= "own" then return false end
  return busy()
end

-- The lowest speed of the profile bound by a bend within dist of s, or nil.
local function bendSpeed(path, prof, s, dist)
  if type(path) ~= "table" or type(prof) ~= "table" or not num(s) or not num(dist) then return nil end
  local pts, n = path.pts, path.n
  if type(pts) ~= "table" or not num(n) or n < 1 then return nil end
  local lo, hi = 1, n
  while hi - lo > 1 do
    local mid = floor((lo + hi) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid end
  end
  local best = nil
  for i = lo, n do
    local p = pts[i]
    if p.s > s + dist or p.s >= prof.endS then break end
    local lim = prof.lim and prof.lim[i]
    if p.s >= s and (lim == "curve" or lim == "crest") and (not best or prof.v[i] < best) then best = prof.v[i] end
  end
  return best
end

-- One command towards gear `to` (a sequential box: one step; a manual box:
-- the lever, held, while the game's shift logic is idle); false when the
-- call failed.
local function shiftTo(to)
  local from = st.gear
  local lever = st.lever and num(from) and from ~= 0 and not leverStale and electric("isShifting") ~= true
  local ok = pcall(function()
    local mc = G("controller").mainController
    if not lever then return mc.shiftToGearIndex(to) end
    st.hold = {to = to, from = from, nT = 0}
    for _ = 1, math.abs(to - from) do
      if to > from then mc.shiftUpOnDown() else mc.shiftDownOnDown() end
    end
  end)
  if ok then st.cmd = {to = to, t = st.t, from = lever and from or nil} end
  return ok
end

-- The held lever in neutral: let go once the synchro has had its time, for
-- the target and every gear between it and the start (the one engaged when
-- gearboxSafety refused a stacked press). The first neutral frame is not
-- counted (the game's timer starts within it).
local function holdStep(dt)
  local h = st.hold
  if not h or st.gear ~= 0 then return end
  if not h.seen then h.seen = true return end
  h.nT = h.nT + dt
  local dir = h.to > h.from and -1 or 1
  local why, avTo = nil, nil
  for g = h.to, h.from - dir, dir do
    local av, rate, wear, cap = synchroOf(g)
    local r = GEAR.syncRelease(h.nT, av, rate, wear, cap)
    if r == "wait" then return end
    if g == h.to then why, avTo = r, av end
  end
  h.why, h.av = why, avTo and math.abs(avTo) or nil
  release()
end

-- The command engaged: its gear, or (a lever command) one between the start
-- and the target that gearboxSafety stopped it at; the latter ends the goal
-- too (GEAR.step decides again from the gear the box is in).
local function engaged(cmd, gear)
  if not num(gear) then return false end
  if gear == cmd.to then return true end
  if not cmd.from or gear == 0 or (gear - cmd.from) * (cmd.to - gear) <= 0 then return false end
  st.goal = nil
  return true
end

-- synchro_wear when a gear's wear grew (once the grinding is over).
local function wearStep(c)
  if not st.sw then return end
  local t, grinding = wearTable()
  if not t or grinding then return end
  for g, w in pairs(t) do
    local was = st.sw[g] or 0
    if w > was + 1e-9 then
      st.grinds = st.grinds + 1
      c.send("synchro_wear", st.runId, {gear = g, wear = round(w, 1e6), delta = round(w - was, 1e6),
        shift = st.lastShift, hold = st.lastHold})
    end
    st.sw[g] = w
  end
end

local function nextStep(gear)
  if not st.seq or not num(gear) then return st.goal end
  if st.goal > gear then return gear + 1 end
  return gear - 1
end

local function profileGear(profile, create)
  if type(profile) ~= "table" then return nil end
  if type(profile.gear) ~= "table" then
    if not create then return nil end
    profile.gear = {}
  end
  return profile.gear
end

-- The launch's lesson (fearless/gear launchLearn) once it ends.
local function launchEnd(l, obs)
  local share = l.t > 0 and l.tcsT / l.t or 0
  local nextG
  if l.surf and not st.frozen and type(obs.profile) == "table" then
    nextG = GEAR.launchLearn(profileGear(obs.profile, true), l.surf, share, l.mu, st.s.n)
  else
    nextG = GEAR.launchGear(profileGear(obs.profile), l.surf, l.mu, st.s.n)
  end
  if #st.launches < LAUNCHES_KEPT then
    st.launches[#st.launches + 1] = {surf = l.surf or false, g = l.g, share = round(share, 100), next = nextG,
      dur = round(l.t, 100)}
  end
end

-- A start that does not move the car (an uphill start on soft ground in the loose surface's 2nd:
-- throttle up, no wheelspin, rpm sunk) goes to 1st at once and the profile learns the lower gear.
local function noStartStep(obs, dt, gear, notMoving)
  local trying = notMoving and (obs.thr or 0) >= NOSTART_THR and not obs.tcs and not obs.reverse and not obs.emergency
    and num(gear) and gear > 1 and not st.stopLaunch
  st.noStartT = trying and (st.noStartT or 0) + dt or 0
  if st.noStartT < NOSTART_S then return end
  st.noStartT, st.stopLaunch = 0, true
  if st.stopSurf and not st.frozen and type(obs.profile) == "table" then
    GEAR.launchStuck(profileGear(obs.profile, true), st.stopSurf, st.stopMu, st.s.n)
  end
  st.noStarts = (st.noStarts or 0) + 1
end

local function launchStep(obs, v, dt, gear, stopped)
  noStartStep(obs, dt, gear, v < STOP_V)
  if stopped then
    st.arm, st.launch = true, nil
    return
  end
  if st.arm and (obs.thr or 0) > 0 then
    st.arm = false
    st.launch = {g = gear, surf = st.stopSurf, mu = st.stopMu, t = 0, tcsT = 0}
  end
  local l = st.launch
  if not l then return end
  if obs.emergency then st.launch = nil return end
  l.t = l.t + dt
  if obs.tcs then l.tcsT = l.tcsT + dt end
  if v >= LAUNCH_END_V or l.t >= LAUNCH_END_S then
    st.launch = nil
    launchEnd(l, obs)
  end
end

-- The surface carrying the most load and the game's friction while stopped.
local function stopSurface()
  local lrn = G("fearless_vlearn")
  if lrn then
    local ok, _, surf = pcall(lrn.contactSurfaces, st.runId)
    if ok and type(surf) == "string" then st.stopSurf = surf end
  end
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  if ok and num(mu) and mu > 0 then st.stopMu = mu end
end

-- Auto mode: the game shifts; only the one check that a forward gear engages.
-- The back-off's reverse (fearless_vown VEH.backoffStep, 0.4.4 P1b): an
-- automatic's selector into R at a standstill while obs.reverse, back into
-- D at a standstill once it ends (st.rev: R set by us).
local function autoReverse(obs)
  local want = obs.reverse == true
  if want == (st.rev == true) then return end
  if not standing(num(obs.speed) and obs.speed or obs.v) then return end
  -- (back into the selector found before R: D or S; a failed call is tried again next frame)
  local idx = want and selectorMap(st.type).R or (rev and rev.fwd) or selectorMap(st.type).D
  if not num(idx) then return end
  if shiftIndex(idx) then st.rev = want or nil end
end

local function autoStep(c, obs, dt)
  autoReverse(obs)
  if st.engaged or dt <= 0 then return end
  if st.gear and st.gear >= 1 then st.engaged = true return end
  if not st.thrT then
    if num(obs.thr) and obs.thr > 0 then st.thrT = st.t end
    return
  end
  if st.t - st.thrT > ENGAGE_S then fallback(c, "no_drive", max(num(obs.v) and obs.v or 0, 0)) end
end

local function stepRun(c, obs)
  local dt = num(obs.dt) and obs.dt > 0 and obs.dt or 0
  st.t = st.t + dt
  local gear, rpm = electric("gearIndex"), electric("rpm")
  local prevGear, prevRpm = st.gear, st.rpm
  st.gear, st.rpm = num(gear) and gear or nil, num(rpm) and rpm or nil
  -- (an emergency wins over the back-off's R, also its first ask: Codex P1b review)
  if obs.reverse and obs.revStop then obs.reverse = false end
  -- the back-off's first ask for R: the forward selector / gear to go back to (leaveReverse)
  if obs.reverse and not (rev and rev.runId == st.runId) then
    local map, fwd = selectorMap(st.type), 1
    if st.mode == "auto" or SELECTOR_TYPES[st.type] then
      local m = selectorMode(electric("gear") ~= nil and tostring(electric("gear")) or nil)
      fwd = (m == "D" or m == "S") and map[m] or map.D
    end
    rev = {runId = st.runId, n = num(map.N) and map.N or 0, fwd = fwd}
  end
  if st.mode == "auto" then return autoStep(c, obs, dt) end
  if st.mode ~= "own" then return end
  if obs.frozen then st.frozen = true end
  if dt <= 0 then return end
  local s, v = st.s, max(num(obs.v) and obs.v or 0, 0)
  local running = electric("engineRunning")
  if running == 0 or running == false then return fallback(c, "stall", v) end
  if st.rpm and st.rpm > OVERREV_SHARE * s.maxRPM then
    st.overT = st.overT + dt
    if st.overT >= OVERREV_S then return fallback(c, "overrev", v) end
  else
    st.overT = 0
  end
  holdStep(dt)
  wearStep(c)
  local shiftingNow = electric("isShifting") == true
  if st.cmd and not shiftingNow and engaged(st.cmd, st.gear) then st.cmd, st.hold, leverStale = nil, nil, false end
  if st.cmd and st.t - st.cmd.t > ENGAGE_S then return fallback(c, "stuck", v) end
  if st.goal and st.gear == st.goal and not shiftingNow and not st.cmd then st.goal = nil end
  if st.goal and not st.cmd and not shiftingNow then
    if st.gear and st.goal < st.gear
      and GEAR.gated({emergency = obs.emergency == true, lat = obs.lat, tcs = obs.tcs == true}) then
      st.goal = nil
    elseif not shiftTo(nextStep(st.gear)) then
      return fallback(c, "no_shift", v)
    end
  end
  local stopped = v < STOP_V
  -- (the reverse's standstill by the body too: v is the forwards speed, 0 rolling back)
  local still = stopped and standing(obs.speed)
  -- (a start that did not move the car and slides back slowly still counts: 1st goes in)
  if st.lever then
    local speed = num(obs.speed) and obs.speed or v
    stopped = stopped and (standing(speed) or (st.stopLaunch == true and speed < ROLLBACK_V))
  end
  if stopped then stopSurface() end
  local launch = st.startGear or GEAR.launchGear(profileGear(obs.profile), st.stopSurf, st.stopMu, s.n)
  -- (a failed start without a lever, a sequential box: 1st too, until the car drives)
  if not st.lever and st.stopLaunch then
    if v >= ROLLBACK_V then st.stopLaunch = nil else launch = 1 end
  end
  local inhibitUp = false
  local wasOpen = st.clutchOpen
  if st.lever then
    local speed = num(obs.speed) and obs.speed or v
    local nearStop = speed < CLUTCH_STOP_V
    local brake = pedal("brake")
    -- The forward plan can still hold at the faced car's stop point while
    -- the back-off drives away. revStop has already vetoed unsafe reverse.
    local planBraking = not obs.reverse and (obs.emergency == true
      or (num(obs.aPlan) and obs.aPlan < -GEAR.DEMAND_A))
    local holding = pedal("parkingbrake") > BRAKE_EPS or planBraking
    local braking = brake > BRAKE_EPS or holding
    local thr = obs.reverse and pedal("throttle") or (obs.thr or 0)
    local drive = thr > 0 and not braking
    inhibitUp = holding or brake >= UPSHIFT_BRAKE or (nearStop and not drive)
    if not nearStop and (v >= STOP_V or speed >= ROLLBACK_V) then -- (not a failed start sliding back slowly)
      st.moved, st.stopLaunch = true, nil
    elseif braking and (st.moved or (st.gear and st.gear > 1)) then
      st.stopLaunch = true
    end
    if st.stopLaunch then launch = 1 end
    local launchGear = obs.reverse and -1 or launch
    local launching = drive and (nearStop or st.launch or obs.reverse) and st.gear == launchGear and not busy()
    local idleShare = brake >= HARD_BRAKE and CLUTCH_LOCK_IDLE or CLUTCH_IDLE
    -- On braking, leave one frame for a rapid rpm drop in the current gear.
    local rpmNext = st.rpm
    if braking and rpmNext and prevRpm and st.gear == prevGear and not wasOpen then
      rpmNext = rpmNext + min(0, rpmNext - prevRpm)
    end
    local lowRpm = st.gear and st.gear ~= 0 and rpmNext and rpmNext <= idleShare * s.idleRPM
    declutch((not drive and (nearStop or st.clutchOpen)) or (lowRpm and not launching) or false)
  end
  -- the back-off (obs.reverse): R at a standstill, nothing else meanwhile;
  -- once it ends the launch gear at a standstill whatever GEAR.step's gates
  -- (vown holds the car until a forward gear is in)
  local revTo = obs.reverse and -1 or (st.gear == -1 and 1) or nil
  if revTo and (obs.reverse or stopped) then
    if still and st.gear ~= revTo and not st.cmd and not st.goal and not shiftingNow then
      st.goal, st.shifts = revTo, st.shifts + 1
      st.lastShift = {from = st.gear, to = revTo, reason = "reverse", n = st.shifts}
      c.send("shift", st.runId, {from = st.gear, to = revTo, rpm = round(st.rpm, 1), v = round(v, 10), reason = "reverse"})
      if not shiftTo(nextStep(st.gear)) then return fallback(c, "no_shift", v) end
    end
    return
  end
  launchStep(obs, v, dt, st.gear, stopped)
  local vBend = nil
  if num(obs.brake) and obs.brake > 0 then
    vBend = bendSpeed(obs.path, obs.prof, obs.s, v * v / (2 * obs.brake) + v * BEND_LEAD_S)
  end
  st.obs = {v = v, lat = obs.lat, emergency = obs.emergency == true, tcs = obs.tcs == true, vBend = vBend}
  local since = s.since
  local cmd, why = GEAR.step(s, {dt = dt, v = v, gear = st.gear, rpm = st.rpm or 0,
    shifting = busy() or ((wasOpen or st.clutchOpen) and not stopped),
    aPlan = obs.aPlan, thr = obs.thr, lat = obs.lat, emergency = obs.emergency == true, tcs = obs.tcs == true,
    vBend = vBend, stopped = stopped, launch = launch, reverse = obs.reverse == true})
  if why == "neutral" then return fallback(c, "neutral", v) end
  if not cmd or cmd.gear == st.gear then return end
  if inhibitUp and cmd.gear > st.gear then
    s.since = since + dt -- a rejected decision does not start the shift cooldown
    return
  end
  if st.startGear and cmd.reason ~= "launch" and cmd.reason ~= "overrev" then return end
  st.goal = cmd.gear
  st.shifts = st.shifts + 1
  st.lastShift = {from = st.gear, to = cmd.gear, reason = cmd.reason, n = st.shifts}
  local sw = st.sw and st.sw[cmd.gear]
  c.send("shift", st.runId, {from = st.gear, to = cmd.gear, rpm = round(st.rpm, 1), v = round(v, 10),
    reason = cmd.reason, sw = round(sw, 1e6)})
  if not shiftTo(nextStep(st.gear)) then return fallback(c, "no_shift", v) end
end

-- One own AI frame (after the writes). obs: {dt, v, aPlan, thr, lat (lateral
-- use / limit), emergency, tcs (an episode on), brake (the plan's braking,
-- m/s^2), path, prof, s (the speed profile and the car on it), profile,
-- frozen}. An error ends own shifting for the run (arcade).
function M.step(runId, c, obs)
  if not st or st.runId ~= runId then return end
  local ok, err = pcall(stepRun, c, type(obs) == "table" and obs or {})
  if not ok then
    c.sendError("gear", err, runId)
    if st and (st.mode == "own" or st.mode == "auto") then pcall(fallback, c, "error", 0) end
  end
end

-- plan.gear, rpm and gmode (a table in place).
function M.addPlan(plan)
  if type(plan) ~= "table" or not st then return plan end
  plan.gear, plan.rpm, plan.gmode = st.gear, round(st.rpm, 1), st.mode
  return plan
end

function M.startFor(runId, v)
  if not st or st.runId ~= runId or st.mode ~= "own" or not kSeen then return nil end
  local g = GEAR.startGear(st.s, kSeen, v)
  st.startGear = g
  return g
end

-- The end of the run: the summary.
function M.finish(runId, c, info)
  if not st or st.runId ~= runId then return end
  if st.s and num(st.s.k) and st.s.k > 0 then kSeen = st.s.k end
  markStale()
  local ok, err = pcall(function()
    declutch(false)
    release()
    local pg = type(info) == "table" and profileGear(info.profile) or nil
    local worn = nil
    for g, w in pairs(st.sw or {}) do
      if w > 0 then
        worn = worn or {}
        worn[#worn + 1] = {g = g, w = round(w, 1e6)}
      end
    end
    c.send("gear_summary", runId, {mode = st.mode, reason = st.reason, shifts = st.shifts, fallback = st.fallback,
      launches = st.launches, launch = pg and pg.launch or nil, selector = st.selFound, selector_set = st.selSet,
      grinds = st.grinds, synchro = worn})
  end)
  if not ok then c.sendError("gear", err, runId) end
  st = nil
end

-- The run's end (fearless_vdrive, before the player's gearbox mode): the
-- selector this run changed, back in the realistic mode at a standstill.
-- True when it shifted.
-- forget: an electric car's is dropped without a shift (fearless_vdrive: the
-- player's mode is arcade, which picks the direction itself and drops a P at
-- a standstill to N at once, without the brake on that frame).
function M.restoreSelector(runId, forget)
  local s = sel
  if not s or s.runId ~= runId then return false end
  sel = nil
  if forget and s.ev then return false end
  local ws = electric("wheelspeed")
  if not num(s.index) or not (num(ws) and math.abs(ws) < STOP_V) then return false end
  setGearboxMode("realistic")
  return (pcall(function() G("controller").mainController.shiftToGearIndex(s.index) end))
end

-- The car out of the back-off's R (pend): in the realistic mode only (a
-- shift call switches an arcade gearbox to realistic; the arcade picks the
-- direction itself), neutral while it is in R (again when a gearbox mode
-- change cut the shift off), then the forward selector / gear saved before R
-- once the car is slower than FWD_V (a back-off never exceeds 1.5 m/s: the
-- forward gear holds the driver's car where a neutral would let it roll
-- back on); done once a forward gear is in, the driver shifted
-- elsewhere or after PEND_S. Returns "neutral" | "forward" | nil.
local function pendStep(dt)
  -- (the guard: until a non-R gear is in; R again with no way out pending
  -- (a shift under way at the end completed): the way out again)
  local gNow = electric("gearIndex")
  if revGuard and num(gNow) and gNow >= 0 and electric("isShifting") ~= true then revGuard = nil end
  if revGuard and not pend and num(gNow) and gNow < 0 and rev then
    pend = {runId = revGuard.runId, n = rev.n, fwd = rev.fwd, age = 0}
  elseif revGuard and not pend and num(gNow) and gNow < 0 then
    pend = {runId = revGuard.runId, n = revGuard.n, fwd = revGuard.fwd, age = 0}
  end
  local p = pend
  if not p then return nil end
  p.age = p.age + (num(dt) and dt or 0)
  local g = electric("gearIndex")
  if p.age > PEND_S or (num(g) and g >= 1) or (num(g) and g ~= p.n and g >= 0) then
    pend = nil
    return nil
  end
  -- (an arcade gearbox now: waits, the player's realistic mode may come next)
  if electric("gearboxMode") ~= "realistic" then return nil end
  if not (num(g) and g == p.n) or electric("isShifting") == true then
    if electric("isShifting") ~= true then shiftIndex(p.n) end
    return "neutral"
  end
  local v = electric("airspeed")
  if (not num(v) or v < FWD_V) and shiftIndex(p.fwd) then
    pend = nil
    return "forward"
  end
  return "neutral"
end

-- The run's end (fearless_vdrive: endRun, every end, and again after the
-- player's gearbox mode is set): a car the back-off put in R leaves it at
-- once (Codex P1b review #5: the driver's throttle drove it backwards after
-- a takeover): pendStep now, then every frame without a run (idleStep).
function M.leaveReverse(runId)
  local r = rev
  if r and r.runId == runId then
    rev = nil
    pend = {runId = runId, n = r.n, fwd = r.fwd, age = 0}
    revGuard = {runId = runId, n = r.n, fwd = r.fwd}
  end
  if not (pend and pend.runId == runId) then return nil end
  return pendStep(0)
end

-- No run (fearless_vdrive's frame): the pending way out of R.
function M.idleStep(dt) pendStep(dt) end

-- 0.4.4 P1i 3 (Codex review 3 of 041e65b: a DCT refusing the way out of R
-- drove backwards on the player's throttle, 1.06 -> 7.80 m/s): true while
-- the car is in R (gearIndex < 0) in the realistic mode (the arcade's
-- throttle in R brakes) because of a back-off: its run asks / asked for R
-- and no non-R gear has been in since its end (the player's own shift out
-- of R ends it too). fearless_vdrive passes no throttle meanwhile and holds
-- the brake.
function M.revHold()
  local g = electric("gearIndex")
  if not (num(g) and g < 0) or electric("gearboxMode") ~= "realistic" then return false end
  return revGuard ~= nil or (rev ~= nil and st ~= nil and rev.runId == st.runId)
end

-- The back-off found no forward gear (fearless_vown, phase "held"): neutral.
function M.neutral(runId)
  if not st or st.runId ~= runId then return false end
  local map = selectorMap(st.type)
  return shiftIndex(num(map.N) and map.N or 0)
end

function M.debugState() return st end
function M.debugReverse() return rev, pend end
function M.debugSelector() return sel end

return M
