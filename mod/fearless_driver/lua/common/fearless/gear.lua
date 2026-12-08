-- fearless/gear: the own AI's gear choice in a manual or sequential car
-- (docs/v0.3.5-grip-plan.md 3.9; 8 task 6). Pure: no game API, like
-- grip/learn/shadow (fearless_vgear reads the game, calls step() every frame
-- of the own AI's run and sends the command to
-- mainController.shiftToGearIndex; a sequential box takes it one step at a
-- time, the caller's job).
--   * M.mode(info) -> "own" | "auto" | "arcade", reason. info = {type (the
--     gearbox device's type; "none" when the car has no gearbox device; nil
--     when it could not be read), electric (true when the car has an
--     electricMotor device), autoClutch (the player's setting, nil = the
--     game's default true), ratios, maxRPM}. own: manualGearbox /
--     sequentialGearbox with the auto clutch, a forward ratio and a maxRPM
--     (reason "manual" / "sequential"); auto: automaticGearbox / dctGearbox /
--     cvtGearbox (reason "automatic" / "dct" / "cvt": the realistic gearbox
--     in the selector's D or S, the game's own automatic shifts) and an
--     electric drivetrain (type "none" with info.electric, reason "electric":
--     the electric shift logic's realistic mode in D; its arcade mode adds
--     its own R / D choice, neutralSelectionDelay and auto brake); arcade
--     otherwise, reason "no_gearbox" (no gearbox and no motor), "no_autoclutch",
--     "no_data" or "other" (a type this module does not know).
--   * M.curveFromTorqueData(td) -> curve | nil: engine:getTorqueData()
--     (combustionEngine.lua:25-240: curves[finalCurveName].torque[rpm + 1] =
--     Nm) as {{rpm, Nm}, ...} every CURVE_STEP rpm.
--   * M.new(cfg) -> s | nil, "no_data". cfg = {ratios (gearbox.gearRatios:
--     [1..n] forward, [0] and [-1] ignored), maxRPM, idleRPM, curve (torque
--     {{rpm, Nm}, ...} rising rpm, or nil)}. s.n gears, s.upRpm[g] (g < n:
--     the upshift point at full demand), s.calmUp[g] (g < n: the one at no
--     demand), s.bandLow (the power band's low edge), s.peakRpm, s.share
--     (the held demand share, 0..1), s.aFilt (the realized acceleration).
--   * M.step(s, obs) -> {gear, reason} | nil[, "neutral"], once per frame.
--     obs = {dt (s), v (forward m/s), gear (gearIndex: -1 R, 0 N, 1..n), rpm, shifting
--     (isShifting or a command not engaged yet), thr (the throttle output,
--     0..1), aPlan (planned acceleration, m/s^2), lat (lateral use / its limit), emergency (emergency
--     braking or the obstacle stop), tcs (a traction control episode on),
--     vBend (the target speed of the next bend within the braking distance,
--     nil = none), stopped, launch (the gear to start in, launchGear's;
--     default 1), reverse (the AI wants reverse)}. reason: "up", "calm",
--     "down", "corner", "launch", "overrev", "reverse". The target may skip
--     gears.
--     nil, "neutral": moving in neutral (no shift under way); the rpm says
--     nothing of the road speed there, so the caller falls back to arcade.
--   * M.gated(obs) -> true while a gear change waits (emergency, lateral use
--     over LAT_MAX, traction control): the caller checks it before each
--     further step of a sequential box's multi-step change too.
--   * M.syncRelease(nT, av, rate, wear, cap) -> "wait" | "go" | "nosync":
--     a manual box's lever held in neutral (fearless_vgear). The game's
--     manualGearbox grinds and wears the synchro when the time from neutral
--     to the shift (availableSyncTime) times maxSynchroRate is under the
--     input shaft's AV difference (manualGearbox.lua:233-242; the direct
--     shiftToGearIndex gives it two frames). nT: s in neutral; av: |rad/s|
--     the target gear's input speed differs by; rate: maxSynchroRate (nil =
--     SYNC_RATE); wear: the target's synchroWear (scales rate and cap as
--     manualGearbox.lua:211); cap: maxSynchroRPMDifference in rad/s (nil =
--     none). "go" once nT * rate covers av * SYNC_MARGIN or nT reaches
--     SYNC_MAX_S; "nosync": over the cap (no time syncs it, :219). An
--     unknown av waits SYNC_FALLBACK_S.
--   * M.syncScale(wear): the synchro's capacity share at that wear
--     (manualGearbox.lua:211: 1 to 0.1, falling to 0.4 at 1).
--   * Demand share, like an automatic's shift map: share = max(thrShare,
--     accShare), clamped to 0..1. thrShare = (thr - THR_CALM) / (THR_FULL -
--     THR_CALM) from the throttle output (it includes the follow bound);
--     accShare = aFilt / A_FULL from the realized forward acceleration (dv/dt
--     low-passed over ACC_TAU, reset at a stop or a gap over ACC_GAP_S), only
--     while thr > COAST_THR (a roll downhill is no demand). The two cover
--     both regimes: a low gear accelerates hard at a part throttle, a high
--     gear saturates the throttle. aPlan is the speed profile's slope and
--     reads high behind a lead, so it does not count. Held with a peak-hold
--     decay (s.share falls at most 1 / SHARE_DECAY_S per second: after a
--     kick the schedule stays sporty for a few seconds, no hunting after a
--     kickdown); while braking (aPlan < -DEMAND_A) it does not decay at all,
--     so a hard driver braking into a bend keeps its sporty map for the
--     bend's gear and the exit. The calm point calmUp[g] = floor * r(g)
--     / r(g+1) lands the next gear at the cruise floor (max(CRUISE_SHARE *
--     maxRPM, CRUISE_IDLE * idleRPM)), at most upRpm[g].
--   * Rules (plan 3.9), in order: nothing while shifting or in emergency,
--     nor within HOLD_S of a command on an rpm over STALE_SHARE of the road
--     speed's in the gear (the old gear's, the frame the shift engages).
--     Stopped: reverse when wanted, else the launch gear (no hold). In gear:
--     up at UP_CAP * maxRPM whatever else ("overrev" when one of the next
--     blocks held, else "up"); no shift over LAT_MAX lateral use, during
--     traction control or within HOLD_S of the last command. Braking for a bend (vBend < BEND_MARGIN * v): down to the
--     gear for the bend's speed ("corner": the lowest one running it under
--     UP_HYST of its upshift point at the held share, M.upPoint), never up. Braking (aPlan < -DEMAND_A):
--     never up. Up at calmUp[g] + (upRpm[g] - calmUp[g]) * s.share: upRpm[g]
--     is where the next gear's power at rpm * r(g+1) / r(g) is at least this
--     one's (the first such rpm from the power peak up, at most UP_CAP *
--     maxRPM; UP_PLAIN * maxRPM without a curve); reason "up" at it (within
--     SCAN_STEP), "calm" under it. Down ("down") only at a kick (s.share >=
--     KICK_SHARE) under the power band (power under BAND_SHARE of the peak;
--     BAND_PLAIN * maxRPM without a curve) to the lower gear of the most
--     power, DOWN_GAIN more than now; at a moderate demand the car stays in
--     gear and the throttle rises until it kicks.
--     Any downshift lands at DOWN_MAX * maxRPM at most and under UP_HYST of
--     the new gear's upshift point at the held share (M.upPoint, the current
--     map: so it never shifts straight back up, even at a constant kick
--     share in a narrow power band).
--     The rpm of another gear comes from rpm / (v * ratio), averaged over
--     K_TAU in clean frames (in gear, v > K_MIN_V, rpm over the slipping
--     clutch, no traction control): the clutch slips at low rpm.
--   * M.launchGear(profileGear, surf, mu, maxGear) -> g: the profile's
--     launch gear on the surface, otherwise LAUNCH_LOOSE on a loose surface
--     (mu < LAUNCH_MU), otherwise 1; at most maxGear.
--     M.launchLearn(profileGear, surf, tcsShare, mu, maxGear) -> g: one
--     launch's lesson into profileGear.launch[surf] = {g, n launches}: a
--     traction control share over LAUNCH_SPIN moves the gear up (at most
--     LAUNCH_MAX), one under LAUNCH_SMOOTH back down (not under the
--     surface's default; a gear under the default stays). fearless/profile validates the field.
--     M.launchStuck(profileGear, surf, mu, maxGear) -> g: the lesson of a start that did not
--     move the car (throttle up, no wheelspin): one gear lower, down to 1st, also under the default.
--   * M.startGear(s, k, v) -> g: the M3 start gear (plan 3.8): the lowest
--     gear whose over-rev speed (UP_CAP * maxRPM / (k * ratio)) is at least
--     START_MARGIN * v, else the highest. k = rpm per (m/s * ratio) (s.k of
--     an earlier run); nil without a valid k or v.

local M = {}

M.UP_CAP = 0.97        -- share of maxRPM: the latest upshift (and the over-rev guard)
M.UP_PLAIN = 0.9       -- share of maxRPM: the upshift point without a power curve
M.DOWN_MAX = 0.9       -- share of maxRPM: the rpm after a downshift at most
M.UP_HYST = 0.95       -- a downshift lands under this share of the gear's upshift point
M.LAT_MAX = 0.5        -- lateral use (share of the limit) over which no gear changes
                       -- (a shift cuts the drive; only the UP_CAP over-rev guard overrides)
M.HOLD_S = 1           -- s: no new command within this of the last (hunting)
M.BAND_SHARE = 0.7     -- the power band: power at least this share of the peak
M.BAND_PLAIN = 0.5     -- share of maxRPM: the band's low edge without a curve
M.DOWN_GAIN = 0.05     -- a demand downshift needs this much more power
M.DEMAND_A = 0.5       -- m/s^2 of planned deceleration that counts as braking (no upshift)
M.THR_CALM = 0.3       -- throttle at and under which the demand share is 0
M.THR_FULL = 0.9       -- ... and at and over which it is 1
M.SHARE_DECAY_S = 3    -- s: the held demand share falls from 1 to 0 in this at the most
M.A_FULL = 3           -- m/s^2 of realized acceleration that counts as full demand
M.ACC_TAU = 0.3        -- s: the realized acceleration's low-pass time constant
M.ACC_GAP_S = 0.5      -- s: a sample gap over this resets the realized acceleration
M.COAST_THR = 0.1      -- throttle at and under which the realized acceleration is no demand
M.KICK_SHARE = 0.8     -- held demand share from which a demand downshift runs (a kick)
M.CRUISE_SHARE = 0.4   -- share of maxRPM: the cruise floor a calm upshift lands at
M.CRUISE_IDLE = 2.0    -- ... at least this many idle rpm
M.BEND_MARGIN = 0.95   -- vBend under this share of v: braking for the bend
M.CURVE_STEP = 50      -- rpm between the samples taken from getTorqueData
M.SCAN_STEP = 10       -- rpm resolution of the upshift points
M.K_TAU = 0.5          -- s: averaging of rpm / (v * ratio)
M.STALE_SHARE = 1.1    -- rpm over this share of the road speed's in the gear, within
                       -- HOLD_S of a command: still the old gear's (not acted on, not learned)
M.K_MIN_V = 3          -- m/s: rpm / (v * ratio) only above this
M.K_MIN_IDLE = 1.5     -- ... and over this many idle rpm (the clutch no longer slips)
M.LAUNCH_MU = 0.7      -- the game's friction under which a surface is loose
M.LAUNCH_LOOSE = 2     -- the default launch gear on a loose surface
M.LAUNCH_MAX = 3       -- the highest launch gear
M.LAUNCH_SPIN = 0.5    -- traction control share of a launch that moves the gear up
M.LAUNCH_SMOOTH = 0.1  -- ... under which it moves back down
M.LAUNCH_N_MAX = 1000  -- launches counted per surface, at most
M.START_MARGIN = 1.1   -- M3 start gear: over-rev speed over the move's top speed
M.SYNC_RATE = 5000     -- rad/s^2: manualGearbox.lua:629's default maxSynchroRate
M.SYNC_MARGIN = 1.25   -- the lever's hold over the synchro's time (frame timing, wall clock)
M.SYNC_MAX_S = 0.4     -- s: the lever is released by then in any case
M.SYNC_FALLBACK_S = 0.1 -- s: the hold when the AV difference cannot be read

local huge, floor, min, max = math.huge, math.floor, math.min, math.max

local function isFinite(n) return type(n) == "number" and n == n and n ~= huge and n ~= -huge end

-- Mode --------------------------------------------------------------------------

local AUTO_TYPES = {automaticGearbox = "automatic", dctGearbox = "dct", cvtGearbox = "cvt"}
local OWN_TYPES = {manualGearbox = "manual", sequentialGearbox = "sequential"}

function M.mode(info)
  if type(info) ~= "table" or type(info.type) ~= "string" then return "arcade", "no_data" end
  if info.type == "none" then
    if info.electric == true then return "auto", "electric" end
    return "arcade", "no_gearbox"
  end
  if AUTO_TYPES[info.type] then return "auto", AUTO_TYPES[info.type] end
  local own = OWN_TYPES[info.type]
  if not own then return "arcade", "other" end
  if info.autoClutch == false then return "arcade", "no_autoclutch" end
  local r = type(info.ratios) == "table" and info.ratios[1]
  if not (isFinite(r) and r > 0 and isFinite(info.maxRPM) and info.maxRPM > 0) then return "arcade", "no_data" end
  return "own", own
end

-- Engine curve ------------------------------------------------------------------

function M.curveFromTorqueData(td)
  if type(td) ~= "table" or type(td.curves) ~= "table" then return nil end
  local c = td.curves[td.finalCurveName] or td.curves[1]
  local t = type(c) == "table" and c.torque
  if type(t) ~= "table" then return nil end
  local top = isFinite(td.maxRPM) and td.maxRPM or #t
  local out = {}
  for rpm = 0, top - 1, M.CURVE_STEP do
    local nm = t[rpm + 1]
    if isFinite(nm) then out[#out + 1] = {rpm, nm} end
  end
  if #out < 2 then return nil end
  return out
end

local function torqueAt(curve, rpm)
  if rpm <= curve[1][1] then return curve[1][2] end
  for i = 2, #curve do
    local a, b = curve[i - 1], curve[i]
    if rpm <= b[1] then return a[2] + (b[2] - a[2]) * (rpm - a[1]) / (b[1] - a[1]) end
  end
  return curve[#curve][2]
end

-- Engine power at rpm (kW; 0 at maxRPM and over, nil without a curve).
function M.power(s, rpm)
  if not s.curve then return nil end
  if rpm >= s.maxRPM or rpm <= 0 then return 0 end
  return max(torqueAt(s.curve, rpm), 0) * rpm / 9549.3
end

-- The rpm in gear `to` at the rpm `rpm` in gear `from` (same road speed).
function M.rpmIn(s, rpm, from, to) return rpm * s.ratios[to] / s.ratios[from] end

-- State -------------------------------------------------------------------------

function M.new(cfg)
  if type(cfg) ~= "table" or type(cfg.ratios) ~= "table" then return nil, "no_data" end
  local ratios = {}
  local i = 1
  while isFinite(cfg.ratios[i]) and cfg.ratios[i] > 0 do ratios[i] = cfg.ratios[i] i = i + 1 end
  local maxRPM = cfg.maxRPM
  if #ratios < 1 or not isFinite(maxRPM) or maxRPM <= 0 then return nil, "no_data" end
  local idle = isFinite(cfg.idleRPM) and cfg.idleRPM > 0 and cfg.idleRPM < maxRPM and cfg.idleRPM or 0.12 * maxRPM
  local curve = nil
  if type(cfg.curve) == "table" and #cfg.curve >= 2 then
    curve = {}
    for j, p in ipairs(cfg.curve) do
      if type(p) ~= "table" or not isFinite(p[1]) or not isFinite(p[2]) or (j > 1 and p[1] <= cfg.curve[j - 1][1]) then
        curve = nil
        break
      end
      curve[j] = {p[1], p[2]}
    end
  end
  local s = {ratios = ratios, n = #ratios, maxRPM = maxRPM, idleRPM = idle, curve = curve,
    upRpm = {}, calmUp = {}, share = 0, aFilt = 0, vPrev = nil, since = huge, k = nil}
  local cap = M.UP_CAP * maxRPM
  if curve then
    local peak, peakRpm = 0, idle
    for rpm = idle, cap, M.SCAN_STEP do
      local p = M.power(s, rpm)
      if p > peak then peak, peakRpm = p, rpm end
    end
    s.peakRpm, s.peakPower = peakRpm, peak
    s.bandLow = peakRpm
    for rpm = idle, peakRpm, M.SCAN_STEP do
      if M.power(s, rpm) >= M.BAND_SHARE * peak then s.bandLow = rpm break end
    end
    for g = 1, s.n - 1 do
      local up = cap
      for rpm = peakRpm, cap, M.SCAN_STEP do
        if M.power(s, M.rpmIn(s, rpm, g, g + 1)) >= M.power(s, rpm) then up = rpm break end
      end
      s.upRpm[g] = up
    end
  else
    s.bandLow = M.BAND_PLAIN * maxRPM
    for g = 1, s.n - 1 do s.upRpm[g] = M.UP_PLAIN * maxRPM end
  end
  local cruise = max(M.CRUISE_SHARE * maxRPM, M.CRUISE_IDLE * idle)
  for g = 1, s.n - 1 do s.calmUp[g] = min(cruise * ratios[g] / ratios[g + 1], s.upRpm[g]) end
  return s
end

-- The upshift point of gear g (g < n) at the held demand share.
function M.upPoint(s, g) return s.calmUp[g] + (s.upRpm[g] - s.calmUp[g]) * s.share end

-- The highest rpm a downshift may land at in gear g: under UP_HYST of the
-- current map's upshift point, so it never shifts straight back up (the
-- full-power point would hunt at a constant kick share in a narrow band).
local function downLimit(s, g)
  local lim = M.DOWN_MAX * s.maxRPM
  if g < s.n then lim = min(lim, M.UP_HYST * M.upPoint(s, g)) end
  return lim
end

-- rpm per (m/s * ratio): the clean frames' average, else this frame's.
local function rpmPerV(s, obs, g)
  if s.k then return s.k end
  if obs.v > 0.5 and obs.rpm > 0 then return obs.rpm / (obs.v * s.ratios[g]) end
  return nil
end

local function updateK(s, obs, g, dt)
  if obs.v <= M.K_MIN_V or obs.rpm <= M.K_MIN_IDLE * s.idleRPM or obs.tcs then return end
  local k = obs.rpm / (obs.v * s.ratios[g])
  if not s.k then s.k = k else s.k = s.k + (k - s.k) * min(dt / M.K_TAU, 1) end
end

-- The gear for the bend's speed: the lowest one that will not need an
-- upshift there (the bend's speed under UP_HYST of its upshift point at the
-- held share), but
-- no lower than the rpm at the current speed allows.
local function cornerGear(s, kv, v, vBend, g)
  local target = s.n
  for c = 1, s.n - 1 do
    if kv * vBend * s.ratios[c] < M.UP_HYST * M.upPoint(s, c) then target = c break end
  end
  while target < g and kv * v * s.ratios[target] > downLimit(s, target) do target = target + 1 end
  return min(target, g)
end

-- The lower gear of the most power within its downshift limit (without a
-- curve: the lowest one within it, the highest rpm).
local function demandGear(s, rpm, g)
  local best, bestP = nil, nil
  local now = M.power(s, rpm)
  for c = g - 1, 1, -1 do
    local r = M.rpmIn(s, rpm, g, c)
    if r > downLimit(s, c) then break end
    if s.curve then
      local p = M.power(s, r)
      if p > now * (1 + M.DOWN_GAIN) and (not bestP or p > bestP) then best, bestP = c, p end
    else
      best = c
    end
  end
  return best
end

function M.gated(obs)
  return (obs.emergency or obs.tcs or (obs.lat or 0) > M.LAT_MAX) and true or false
end

function M.syncScale(wear)
  if not isFinite(wear) or wear <= 0.1 then return 1 end
  if wear >= 1 then return 0.4 end
  return 1 - (wear - 0.1) / 0.9 * 0.6
end

function M.syncRelease(nT, av, rate, wear, cap)
  if not isFinite(nT) then return "wait" end
  if nT >= M.SYNC_MAX_S then return "go" end
  if not isFinite(av) then return nT >= M.SYNC_FALLBACK_S and "go" or "wait" end
  local k = M.syncScale(wear)
  av = av < 0 and -av or av
  if isFinite(cap) and av > cap * k then return "nosync" end
  local r = (isFinite(rate) and rate > 0 and rate or M.SYNC_RATE) * k
  return nT * r >= av * M.SYNC_MARGIN and "go" or "wait"
end

local function clamp01(x) return x < 0 and 0 or (x > 1 and 1 or x) end

-- The realized forward acceleration, low-passed (s.aFilt, m/s^2): reset at a
-- stop, on a missing speed and after a gap in the samples.
local function realizedAccel(s, obs, dt)
  local v = obs.v
  if obs.stopped or not isFinite(v) or dt <= 0 or dt > M.ACC_GAP_S or not s.vPrev then
    s.vPrev, s.aFilt = isFinite(v) and not obs.stopped and v or nil, 0
    return 0
  end
  local a = (v - s.vPrev) / dt
  s.vPrev = v
  s.aFilt = s.aFilt + (a - s.aFilt) * min(1, dt / M.ACC_TAU)
  return s.aFilt
end

-- This frame's demand share (0..1) from the throttle output and the realized
-- acceleration, not aPlan: behind a lead the profile keeps its free ramp
-- (2-4 m/s^2 at a part throttle), which would kick down and hunt.
local function demandShare(s, obs, dt)
  local thr = isFinite(obs.thr) and obs.thr or 0
  local a = realizedAccel(s, obs, dt)
  local acc = thr > M.COAST_THR and clamp01(a / M.A_FULL) or 0
  return max(clamp01((thr - M.THR_CALM) / (M.THR_FULL - M.THR_CALM)), acc)
end

local function command(s, gear, reason)
  s.since = 0
  return {gear = gear, reason = reason}
end

function M.step(s, obs)
  local dt = isFinite(obs.dt) and obs.dt > 0 and obs.dt or 0
  s.since = s.since + dt
  local aPlan = isFinite(obs.aPlan) and obs.aPlan or 0
  -- Braking holds the share (no decay): a hard driver braking into a bend
  -- keeps its sporty map for the bend's gear and the exit.
  local decay = aPlan < -M.DEMAND_A and 0 or dt / M.SHARE_DECAY_S
  s.share = max(demandShare(s, obs, dt), s.share - decay)
  local g, v, rpm = obs.gear, max(obs.v or 0, 0), obs.rpm or 0
  if type(g) ~= "number" or obs.shifting or obs.emergency then return nil end
  if obs.stopped then
    if obs.reverse then
      if g ~= -1 then return command(s, -1, "reverse") end
      return nil
    end
    local launch = min(max(floor(obs.launch or 1), 1), s.n)
    if g ~= launch then return command(s, launch, "launch") end
    return nil
  end
  if g == 0 then return nil, "neutral" end
  if g < 1 or g > s.n then return nil end
  -- In the frame a shift engages the rpm can still be the old gear's (the
  -- electrics lag the gearbox): acted on, the over-rev guard below would
  -- climb the box a gear per shift at the same speed.
  if s.since < M.HOLD_S and s.k and rpm > M.STALE_SHARE * s.k * v * s.ratios[g] then return nil end
  updateK(s, obs, g, dt)
  local blocked = M.gated({lat = obs.lat, tcs = obs.tcs}) or s.since < M.HOLD_S
  if g < s.n and rpm >= M.UP_CAP * s.maxRPM then return command(s, g + 1, blocked and "overrev" or "up") end
  if blocked then return nil end
  if obs.vBend and obs.vBend < M.BEND_MARGIN * v then
    local kv = rpmPerV(s, obs, g)
    if kv then
      local c = cornerGear(s, kv, v, max(obs.vBend, 0), g)
      if c < g then return command(s, c, "corner") end
    end
    return nil
  end
  if aPlan < -M.DEMAND_A then return nil end
  if g < s.n then
    local up = M.upPoint(s, g)
    if rpm >= up then return command(s, g + 1, up < s.upRpm[g] - M.SCAN_STEP and "calm" or "up") end
  end
  if s.share >= M.KICK_SHARE and g > 1 and rpm < s.bandLow then
    local c = demandGear(s, rpm, g)
    if c then return command(s, c, "down") end
  end
  return nil
end

-- Launch gear -------------------------------------------------------------------

local function validLaunch(g) return isFinite(g) and g == floor(g) and g >= 1 and g <= M.LAUNCH_MAX end
M.validLaunch = validLaunch

local function defaultLaunch(mu)
  if isFinite(mu) and mu < M.LAUNCH_MU then return M.LAUNCH_LOOSE end
  return 1
end

local function entry(profileGear, surf)
  local launch = type(profileGear) == "table" and type(profileGear.launch) == "table" and profileGear.launch
  local e = launch and surf ~= nil and launch[surf]
  if type(e) == "table" and validLaunch(e.g) then return e end
  return nil
end

function M.launchGear(profileGear, surf, mu, maxGear)
  local e = entry(profileGear, surf)
  local g = e and e.g or defaultLaunch(mu)
  if isFinite(maxGear) and maxGear >= 1 then g = min(g, floor(maxGear)) end
  return g
end

local function setLaunch(profileGear, surf, g)
  if type(profileGear.launch) ~= "table" then profileGear.launch = {} end
  local old = entry(profileGear, surf)
  local n = old and isFinite(old.n) and old.n >= 0 and old.n or 0
  profileGear.launch[surf] = {g = g, n = min(n + 1, M.LAUNCH_N_MAX)}
  return g
end

function M.launchLearn(profileGear, surf, tcsShare, mu, maxGear)
  local g = M.launchGear(profileGear, surf, mu, maxGear)
  if type(profileGear) ~= "table" or type(surf) ~= "string" or not isFinite(tcsShare) then return g end
  local top = M.LAUNCH_MAX
  if isFinite(maxGear) and maxGear >= 1 then top = min(top, floor(maxGear)) end
  local low = min(defaultLaunch(mu), top)
  if tcsShare > M.LAUNCH_SPIN then
    g = min(g + 1, top)
  elseif tcsShare < M.LAUNCH_SMOOTH then
    -- never up: a lesson of a start that did not move (launchStuck) can sit under the default
    g = min(g, max(g - 1, low))
  end
  return setLaunch(profileGear, surf, g)
end

-- A start that did not move the car (throttle up, no wheelspin, a slope or a soft ground): one gear
-- lower on this surface, down to 1st. Returns the gear to start in.
function M.launchStuck(profileGear, surf, mu, maxGear)
  local g = max(M.launchGear(profileGear, surf, mu, maxGear) - 1, 1)
  if type(profileGear) ~= "table" or type(surf) ~= "string" then return g end
  return setLaunch(profileGear, surf, g)
end

function M.startGear(s, k, v)
  if type(s) ~= "table" or not (isFinite(k) and k > 0 and isFinite(v) and v > 0) then return nil end
  for g = 1, s.n do
    if M.UP_CAP * s.maxRPM / (k * s.ratios[g]) >= M.START_MARGIN * v then return g end
  end
  return s.n
end

return M
