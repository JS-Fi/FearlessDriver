-- fearless_vown: the own driver, a fearless_vdrive back-end (docs/v0.3-plan.md
-- 5.1-5.3, 5.5; the contract is in vgame.lua). It follows the route window GE
-- sends (start opts.path, then setPath), plans the speed with fearless/speed,
-- steers with pure pursuit (fearless/control) and writes all four channels
-- every frame with "FILTER_AI" and source "fearless": the game's steering rate
-- limit applies, the driving assistants do not (vehicle/input.lua). A write
-- takes effect in the next frame.
--   * STARTING proof: two consecutive frames in which every channel got a
--     fresh own write (counted by fearless_vinput) that reached input.state:
--     its source is set to a marker before the write and must read
--     "fearless" after it (the source alone survives between writes).
--   * Steering gain G0 from the front wheel angle (wheel nodes, esc.lua): a
--     sweep at standstill before driving, refined while driving; the
--     understeer K from the yaw rate in steady corners. The realised input is
--     electrics.steering_input (after the rate limit), not the requested one.
--     The profile's steer (docs/v0.3.5-grip-plan.md 3.7, 8 task 5) gives
--     bounded start values: K of the start surface (fearless_vlearn's first
--     known one; before that the entry with the most steady seconds) with a
--     prior of at most K_TAU of steady samples, and a moving start's G0 (the
--     sweep measures its own). fearless_vlearn records them back (info.steer).
--   * Speed (docs/v0.3.5-grip-plan.md 3.5): three speed-dependent limits
--     aLat(v), aBrake(v), aAccel(v) = f * k * mu_game * g from the run's
--     learned grip (fearless/grip; the lowest surface in contact, unknown =
--     the default), f <= the menu's limit cap (start opts.cap, then setCap).
--     An empty profile gives today's f = min(0.70, cap), k = K0 (0.6 * 0.95).
--     The shoulder's and the evasion's limits stay minimums.
--   * Stopping capability stopCap = min(base, base * brakeThermalEfficiency,
--     deficitCap), base = EMERGENCY_SHARE * mu_game * g: a hard braking that
--     decelerates under DEFICIT_RATIO of the plan caps it (only on a steady
--     surface, control DEFICIT_SETTLE_S), the slow recovery needs
--     RECOVER_AFTER_S clean, a fast one (control RECOVER_FAST_S) follows hard
--     brakes that meet the start value's plan; learning never raises it
--     above the start. aBrake(v) <=
--     stopCap at every speed; the radar's vMax, the obstacle stop and the
--     braking past the profile's end use it. A fall of a limit or stopCap by
--     LIMIT_DROP (or a change of the surface carrying the most load) rebuilds
--     the profile at once, a rise only above LIMIT_RISE (the lateral one above
--     LIMIT_RISE_LAT: every search step drives its new est).
--     The limit search (docs/v0.3.5-grip-plan.md 3.4, 8 task 4): every frame
--     probeOk tells fearless_vlearn whether this bend may search the lateral
--     limit (the curve limit binds, the menu cap 1.00, under PROBE_V_MAX, no
--     evasion or shoulder, normal driving, >= PROBE_MARGIN to the road edge);
--     fearless/grip raises est in a successful search bend (the rise
--     rebuilds above LIMIT_RISE) and takes it back at the early abort (a
--     fall: rebuilt at once). plan.probe = 1 while the bin searches here.
--     Recovery (8 task 4c): after the own AI's search abort or lateral grip
--     loss off the line or by understeer (fearless_vlearn lastLoss; a slide
--     is the countersteer's), or in a search bend while the lateral demand
--     is at RECOVER_DEMAND of the limit and the line error over RECOVER_LINE
--     grows, the car lifts: throttle 0 and the speed loop's I held (no exit
--     acceleration at the limit: the throttle's share of the friction
--     ellipse goes back to the lateral grip). An abort's or a loss's
--     recovery also brakes lightly (RECOVER_BRAKE, a human's lift and a
--     touch of the brake; the plan's brake if more); the generic trigger
--     only lifts, so a plain search bend never brakes. It ends once the line
--     error is under RECOVER_END_LINE and the demand under the share, after
--     RECOVER_S at the limit or after RECOVER_MAX_S in all. plan.recover = 1
--     meanwhile. Known limitation: on a real rear-drive car a lift (and the
--     brake) at the limit shifts load forward and can start a lift-off
--     oversteer; the countersteer above handles that slide.
--     The profile ends at 0 at the window end or the goal, so a car whose GE
--     goes silent stops on the route. Gears (docs/v0.3.5-grip-plan.md 3.9, 8
--     task 6): fearless_vgear picks the mode at the start (a manual or
--     sequential box with the auto clutch: realistic, the own AI shifts; an
--     automatic, DCT or CVT: realistic in D or S, the game shifts; else
--     arcade like the game AI) and shifts after every frame's writes;
--     while a shift is under way the speed loop's I and the TCS coefficient
--     hold. Below smoothShiftLogicAV 3 the brake is 0 and the parking brake
--     holds (fearless/control gate), so arcade never selects reverse (in
--     realistic the car stays in its forward gear: the same gate only parks it).
--   * Without ABS a brake that locks the wheels is eased at once (slip limiter).
--   * Driven wheels that spin cut the throttle (traction control after the game AI's).
--   * The pedal model in shadow mode (docs/v0.3.5-grip-plan.md 3.6, 8 task
--     5b): fearless_vlearn gets the speed loop's requested acceleration and
--     its feedforward (info.ff) with the TCS coefficient and measures R(v),
--     B and P(v) per gear (fearless/shadow) and the TCS episodes; nothing of
--     it reaches the pedals (plan.ffT / ffB next to the model's mT / mB).
--   * A sliding rear axle (its slip angle over 4..10 degrees) blends the
--     steering into a counter-steer and eases the throttle (fearless/control
--     counterSteer; start opts.countersteer, default on).
--   * Own checks: the game AI must stay disabled (else foreign), loss of
--     control, off the road, arrival / window end; the watchdog, crash and
--     reverse guards are fearless_vdrive's.
--   * Stops: "follow" (watchdog, GE stop, reload with a path) brakes at
--     0.5 * A_brake along the route; "straight" (lost control, off road,
--     crash, no path) brakes fully with the steering straight.
--   * Obstacles (fearless_vobstacle, plan 5.6): the profile ends
--     OBSTACLE_GAP before the nearest confirmed one (from the car's front),
--     like at the window end; a lost one lets the run go on, and once the
--     car has stopped in front of it the run parks ("obstacle"). The stop
--     brakes gently while that still fits, else as hard as it must, at most
--     stopCap; the top speed is sized for that.
--   * Other cars (docs/v0.4-traffic-plan.md 10.2, 10.3, 10.12; fearless/guard
--     on fearless_vtraffic's state, at each new observation): the nearest
--     car ahead in the driving path's corridor ends the profile at its
--     stopping point (a hard stop like an obstacle's, limit "vehicle",
--     planned with stopCap), a close one also caps the profile's top speed
--     at the comfort target;
--     the vehicle guard brakes fully at once (thr 0, brake 1 through
--     slipLimit, the steering on the path) when the braking curtain would
--     no longer avoid a predicted conflict, without ending the run. Stopped
--     because of a car (TRAFFIC_WAIT) the run never parks: it goes on once
--     the cause is gone. Without traffic all of it is idle.
--   * Evasion (docs/v0.3.3-evasion-plan.md 2, 4; start opts.evasion, default
--     on): fearless/evader decides whether a confirmed short static obstacle
--     can be passed; until it accepts a manoeuvre the stop plan above holds.
--     Since 0.3.6 8.4 an accepted obstacle is a constraint of the driving
--     line (fearless/cons: an evasion corridor and a cut beside the
--     footprint): the commitment drives the decision's validated local
--     solution, and every later window is solved within the active
--     constraints and validated from the car (consWindow; one that fails
--     keeps the driving path, never an unbounded line). Two paths: st.win
--     is GE's route window solved that way (road coordinates: the goal, the
--     off-road check, the next window's anchor) and st.path the driving
--     path = st.win, or the local solution until the first such window.
--     Steering, the speed profile, the radar and the driving line all use
--     st.path. The radar skips the obstacles being passed; a new obstacle
--     on the driving path gets the stop plan along it and is decided at
--     once with the active constraints (decision 4). A passed constraint
--     keeps its corridor without the cut until the driving path at the car
--     is back within the line mode's own bounds (evader.prune), then the
--     window is built as outside an evasion.
--   * Driving line (docs/v0.3.6-line-plan.md; start opts.line, "full" by
--     default, or "centre"): in full, every window's path chooses its line
--     within the road's bounds (fearless/path opts.bounds from fearless/line),
--     anchored to the previous window st.win (the line driven outside a
--     manoeuvre); a failed choice falls back to the centre line. A path's
--     samples then sit dev off the raw route, so everything measured against
--     the road (the edge room, the off-road checks) adds dev to the lateral
--     place on the path. The evasion keeps working on st.win's line: its
--     road half-width already takes the room left beside dev (fearless/
--     evader roadHalf), and its candidates and probes are offsets from it.
--   * Profiling moves (docs/v0.3.7-profiling-plan.md 3.1, fearless_vprofile):
--     start opts.maneuver is the move's target table, updated in place by
--     vprofile every frame ({v, a} or pedals {throttle, brake}, M1's steer):
--     the speed profile keeps only its stops (MAN_FREE lateral and
--     accelerating limits), the line is the centre, the loss of control
--     checks only the slip angle, the path's end does not park and learning
--     runs with src "profile". opts.g0 (a later move) skips the standstill
--     sweep. M.maneuverState() is vprofile's read-out.
local P = require("fearless/path")
local SP = require("fearless/speed")
local C = require("fearless/control")
local O = require("fearless/obstacle")
local EV = require("fearless/evade")
local EVR = require("fearless/evader")
local CN = require("fearless/cons")
local WIN = require("fearless/window")
local GRIP = require("fearless/grip")
local LN = require("fearless/line")
local PR = require("fearless/profile")
local EDGE = require("fearless/edge")
local MX = require("fearless/matext")
local L = require("fearless/learn")

local M = {}
M.FAIL_REASON = "input_blocked"

local OWN_SOURCE, FILTER = "fearless", "FILTER_AI"
local PENDING_SOURCE = "fearless_pending" -- marker while proving (never a player source)
local CHANNELS = {"steering", "throttle", "brake", "parkingbrake"}
local PROOF_FRAMES = 2
local GRAVITY = 9.81
local MU_GAME = 0.95            -- ai.lua: mu = 0.95 * obj:getStaticFrictionCoef()
local EST_SHARE = 0.6           -- estimate without a profile: 0.6 * mu * g (plan 5.3)
local F_LIMIT = 0.70            -- safety factor, fixed in part 2
local CAP_MIN, CAP_MAX = 0.5, 1.0 -- the menu's limit cap (plan 2): f never exceeds it
local STOP_SHARE = 0.5          -- controlled stop: 0.5 * A_brake
local ACCEL_FULL = 4            -- m/s^2 at full throttle: pedal scales only, the speed loop
local BRAKE_FULL = 10           -- corrects them (the brake's torque does not shrink with the grip)
local PATH_HW = 3               -- m, half-width when a point has none
-- m: the own path may leave GE's route line by this much and is smoothed
-- strongly within it (fearless/path corridor). The route's map nodes jitter
-- sideways by a few tenths of a metre, which a plain smoothing turns into
-- phantom curves that brake the car on straight roads; 0.75 m stays within
-- the lane, so it does not change which lane the car drives.
local PATH_CORRIDOR = 0.75
-- m: the same for the height (fearless/path corridorZ). The heights jitter
-- too (Codex measured +-0.3 m), and kz from them limits the speed at a crest
-- (speed: v = sqrt(0.8 g / kz)); 0.35 m irons that jitter out while a real
-- crest keeps its curvature (the path's height span holds it on the route).
local PATH_CORRIDOR_Z = 0.35
-- How far ahead of the rear axle a new window keeps the previous path's line
-- (fearless/path anchor): each window is smoothed anew, and without it the
-- line under the car would shift by tenths of a metre every 0.5 s, so pursuit
-- would weave. The anchor covers the pursuit look-ahead plus the distance to
-- the next window (0.5 s, +0.1 s margin), at least 30 m: at 111 m/s that is
-- 70.6 + 67 m (docs/v0.3.4-topspeed-plan.md 3.6); beyond it the new path takes over.
local ANCHOR_MIN = 30
local ANCHOR_TIME_S = 0.6
local ANCHOR_STILL = 1          -- m of anchor for a constrained solve while the car stands still
local STILL_V = 0.3             -- m/s: standing still for ANCHOR_STILL (= PARK_SPEED)
local LAST_RESORT_RUN = 10      -- m beyond a last-resort pass's end its braking plans the stop
local DECIDE_FREE_S = 1         -- s of travel a decision's line is free before an obstacle's cut
-- The run's first window on the full road's line (0.3.6 8.2) is anchored to
-- the car's own lateral place instead (startAnchor), fading into the
-- centre path over a window's continuity anchor. Without it the first line could start up to
-- 0.76 m beside the car (the stage-1 centre path is smoothed too, it need
-- not pass where the car stands).
local DEFAULT_WHEELBASE = 2.7
local DEFAULT_LOCK = 450        -- steeringWheelLock (degrees) when the jbeam has none
local STEER_RATIO = 15          -- default G0: front wheel angle = lock / ratio
local CALIB_SPEED = 0.5         -- m/s: a start faster than this skips the sweep
local CALIB_PHASES = {{s = 0.4, t = 0.5}, {s = -0.4, t = 0.6}, {s = 0, t = 0.3}}
local CALIB_SAMPLE_S = 0.15     -- the last part of a sweep phase is sampled
local LEARN_TAU = 2             -- s, time constant of the G0 refinement
local K_MAX = 0.01              -- s^2/m^2
-- K is learned from the yaw rate (fearless/control understeerK) from a
-- lateral acceleration of K_ALAT up, so the small inputs of a long curve at
-- top speed count too. The least squares weigh the first samples fully, so
-- one curve at speed teaches it; the 3 s forgetting spans several weaves.
local K_ALAT = 0.3              -- m/s^2
local K_TAU = 3                 -- s
-- Without a profile's K (cold): K = 0 weighs as one sample of u^2 r = 3
-- m/s^3 (0.027 m/s^2 at 111 m/s): weak, so one slow curve teaches it too (R
-- 60 m at 11 m/s: u^2 r ~ 22).
local K_PRIOR_X = 3             -- m/s^3
-- A profile's K (8 task 5) weighs as at most K_TAU of steady samples of a
-- typical curve the K learning takes, so a new run corrects it in a few
-- seconds: the K_TAU forgetting gives a steady curve's samples the weight
-- (1 - e^(-t / K_TAU)) x^2 after t, x = u^2 r = u * aLat; t = K_TAU gives
-- 0.63 x^2, i.e. x0 = 0.795 x. The typical curve is the window's middle: u
-- 60 m/s (8 .. 111) and aLat 4 m/s^2 (K_ALAT .. emergency() 7.5 on mu 1):
-- x = 240, x0 = 190 m/s^3. In such a curve a K 3 times off is within 20 %
-- after ~1.9 K_TAU (5.7 s), 0.3 times after ~0.9 K_TAU; a faster or tighter
-- curve outweighs it sooner (R 2 km at 111 m/s: x = 684). A weaker prior (60)
-- let the entry's yaw lag on a slow steering actuator push K 70 % high
-- (tests/lua/test_highspeed_steer.lua, slow steering).
local K_LOAD_X = 190            -- m/s^3
-- The yaw rate answers the input ~0.15 s late (wheels, then yaw): K is
-- learned from the input low-passed by as much, else a steering ramp would
-- look like understeer.
local K_LAG = 0.15              -- s
local LOST_BETA = math.rad(25)
local LOST_HEADING = math.rad(60)
local CHECK_SPEED = 3           -- m/s: loss of control and off road are checked above this
local OFFROAD_MARGIN = 2        -- m beyond the half-width
local PARK_SPEED = 0.3          -- m/s
local END_REACH = 5             -- m before the profile end counts as there
local END_MARGIN = 1            -- m: the car's reference point stops this far before an end
local SLIP_BASE, SLIP_SHARE = 0.5, 0.25 -- a wheel slipping more than this (m/s) is locking
local BRAKE_EASE = 0.7          -- a locking brake drops to this share at once
local BRAKE_HOLD = 0.9          -- the cap recovers fast up to this share of the locking brake ...
local BRAKE_RECOVER, BRAKE_PROBE = 2, 0.3 -- ... (per s), slowly above it
local TCS_HOLD = 0.9            -- a TCS coefficient under this holds the speed loop's I
local SLIDE_THROTTLE = 0.7      -- a full slide keeps 30 % of the throttle (a sudden lift worsens it)
local SLIDE_HOLD = 0.1          -- a slide weight over this holds the speed loop's I too
local SLIDE_RATE_TAU = 0.05     -- s, smoothing of the front axle's travel turn rate
-- The recovery's lift (header, 8 task 4c): the generic trigger is fearless/
-- learn's at-limit share and its abort's line sign (grown RECOVER_LINE_GROW
-- within RECOVER_GROW_S), from half the abort's line (0.5 m): at 40 m/s the
-- abort's 0.5 m came too late for a lift to hold the bend (the line error
-- grew to 1.4-2.5 m), from 0.25 m the fake car's R 170 m bends stay under
-- 0.7 m. Only in a search bend: a bend at the limit runs a steady line
-- error of up to ~0.5 m (R 70 m at 25 m/s), and the lift must not change it.
local RECOVER_DEMAND = 0.9      -- lateral demand / limit (learn DEMAND_RATIO)
local RECOVER_LINE, RECOVER_LINE_GROW, RECOVER_GROW_S = 0.25, 0.02, 0.1 -- m, m, s
local RECOVER_END_LINE = 0.3    -- m: back on the line
local RECOVER_S = 1.5           -- s: the longest lift at the limit (a bend at the limit keeps the demand at it)
local RECOVER_MAX_S = 3         -- s: the longest lift in all
-- An abort's or a loss's recovery also brakes lightly (a human's lift and a
-- touch of the brake): the lift alone gave the fake car ~0.85 m/s^2 (the
-- throttle was often ~0 at the abort already), and a 10 % search step had
-- gone 3-5 % over the limit. With learn's saturation abort (ABORT_SAT, from
-- 0.2 m) 0.1 held every abort's bend under 0.85 m at mu x0.8-1.2; 0.15
-- gained ~0.1 m but cost an abort more, 0.3-0.45 cost more lateral grip
-- than they gave. The generic trigger only lifts: with the brake there
-- every R 70 m bend at the limit braked (its steady ~0.5 m line error) and
-- bin 2's search stalled under real / 1.1.
local RECOVER_BRAKE = 0.1       -- pedal
local OBSTACLE_GAP = 5          -- m between the car's front and an obstacle it stops for
local RADAR_DOWN, RADAR_UP = 0.5, 2 -- m/s: radar vMax changes that rebuild the profile
local OBSTACLE_MOVE = 0.25      -- m: a smaller change of the stop point keeps the profile
local EMERGENCY_SHARE = 0.8     -- an obstacle stop that no longer fits gently: <= 0.8 * mu_game * g
-- The stopping capability's deficit (docs/v0.3.5-grip-plan.md 3.5): a brake
-- of DEFICIT_BRAKE or more for DEFICIT_HOLD_S above DEFICIT_MIN_SPEED whose
-- deceleration (slope corrected, over the last DEFICIT_WINDOW_S) stays under
-- DEFICIT_RATIO of the plan's caps the capability at DEFICIT_KEEP of the
-- measured. The window starts DEFICIT_HOLD_S - DEFICIT_WINDOW_S after the
-- brake came on, past the brake pressure's build-up, so a deficit is seen
-- within 0.3 s of a hard braking (plan: < 0.5 s).
local DEFICIT_BRAKE, DEFICIT_HOLD_S, DEFICIT_WINDOW_S = 0.8, 0.3, 0.2
local DEFICIT_RATIO, DEFICIT_KEEP = 0.8, 0.9
local DEFICIT_MIN_SPEED = 3     -- m/s
-- The deficit cap goes back towards the base only after RECOVER_AFTER_S
-- without a deficit and with the brakes' efficiency at RECOVER_BTE or more,
-- by RECOVER_RATE of the base per s (2 %/s: ~5 s from 0.9 back to 1), or
-- fast once hard brakes met the plan without it (control RECOVER_PROOF_S,
-- RECOVER_FAST_S; 0.4.5 PF fix 5).
local RECOVER_AFTER_S, RECOVER_BTE, RECOVER_RATE = 10, 0.9, 0.02
local STOP_CAP_MIN = 0.5        -- m/s^2: the capability's floor (a molten brake reads 0; the radar divides by it)
local STOP_CAP_EVENT = 0.05     -- a fall of the capability's share of its base by this much is a stop_cap event
-- The learned limits rebuild the profile at once when one of them (or the
-- stopping capability) falls by LIMIT_DROP at the car's speed, and when one
-- rises by more than LIMIT_RISE (the hysteresis of part 2).
local LIMIT_DROP, LIMIT_RISE = 0.01, 0.05
-- The lateral limit's rise rebuilds from 2 %: under fearless/grip's halved
-- search step (PROBE_STEP_MIN 2.5 %, 8 task 4c), so every search drives its
-- new est (a 5 % step under LIMIT_RISE kept the old profile, and its abort
-- had nothing to take back).
local LIMIT_RISE_LAT = 0.02
local V_MAX = 150               -- m/s, the speed profile's technical ceiling (docs/v0.3.4-topspeed-plan.md 3.1)
local MU_SHOULDER = 0.55        -- friction estimate off the road (rays cannot see grass or gravel)
local DEFAULT_WIDTH, DEFAULT_LENGTH = 1.9, 4.5 -- m, when obj:getInitialWidth / Length is missing
-- The limit search (docs/v0.3.5-grip-plan.md 3.4): only under PROBE_V_MAX
-- (the grip bins 1-3; 3.3) and with at least PROBE_MARGIN between the car's
-- side and the road edge (the route's half-width around the raw route, less
-- the driving path's offset from it and the line error, on the nearer side;
-- on the full road's line in a bend on the bend's outside, where the search's
-- slide goes: 0.3.6 8.3 decision 7).
local PROBE_V_MAX = 50          -- m/s
local PROBE_MARGIN = 1.0        -- m
-- While the run's search may run, the full road's line keeps PROBE_MARGIN on
-- the outside of the bends that can bind (|k| >= PROBE_DEMAND * limit() /
-- PROBE_V_MAX^2): its outer bound loses this much more than line.EDGE_MARGIN
-- (the tracking allowance covers the line error), + 0.05 m so the room is
-- not on the threshold itself.
local SEARCH_EXTRA = PROBE_MARGIN - LN.EDGE_MARGIN + 0.05
-- The bend binds the plan at its limit: the curve limit binds at the car, or
-- the lateral demand is at PROBE_DEMAND of the limit (fearless/learn
-- DEMAND_RATIO): a rebuild mid-bend lets the forward pass from the car's
-- speed bind the rest of the bend ("none") at the same lateral limit.
local PROBE_DEMAND = 0.9
local STRAIGHT_STOPS = {lost_control = true, off_road = true, crash = true}
-- m/s^2: a profiling move's lateral and accelerating limits in its speed
-- profile (docs/v0.3.7-profiling-plan.md 3.1: the move's own speed program
-- drives, the learned limits do not bind)
local MAN_FREE = 100

local abs, sqrt, atan2, acos, tan, min, max = math.abs, math.sqrt, math.atan2, math.acos, math.tan,
  math.min, math.max

local st = nil -- the run's driver state (one run per car), nil when not driving

local function G(name) return rawget(_G, name) end
local function OB() return G("fearless_vobstacle") end
-- the other cars (0.4.0 10.1): observation only, read into st.traffic
local function VT() return G("fearless_vtraffic") end
local function LRN() return G("fearless_vlearn") end
local function VG() return G("fearless_vgear") end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function electric(key)
  local ok, v = pcall(function() return G("electrics").values[key] end)
  if ok then return v end
  return nil
end

-- obj:<name>() as three numbers, or nil.
local function vec(name)
  local ok, x, y, z = pcall(function()
    local o = G("obj")
    local v = o[name](o)
    return v.x, v.y, v.z
  end)
  if ok and num(x) and num(y) and num(z) then return x, y, z end
  return nil
end

-- The four writes. While proving (st.proving) each channel's source is set
-- to a marker first, so st.fresh tells whether every write reached input.state.
local function write(cmd)
  st.maneuverSteer, st.maneuverSteerT = cmd.steering, st.t
  local inp = G("input")
  local fresh = true
  for _, k in ipairs(CHANNELS) do
    local s = st.proving and type(inp.state) == "table" and inp.state[k] or nil
    if s then s.source = PENDING_SOURCE end
    inp.event(k, cmd[k], FILTER, nil, nil, nil, OWN_SOURCE)
    if not (s and s.source == OWN_SOURCE) then fresh = false end
  end
  if st.proving then st.fresh = fresh end
end

-- Geometry and steering gain --------------------------------------------------

-- Wheels from their nodes (ai.lua calculateWheelBase): the front wheels (for
-- the angle), the wheelbase and the rear axle's offset along the forward axis.
local function geometry()
  local geo = {wheelbase = DEFAULT_WHEELBASE, rear = -DEFAULT_WHEELBASE / 2, front = {}}
  local fx, fy, fz = vec("getDirectionVector")
  if not fx then return geo end
  local list = {}
  local ok = pcall(function()
    local o = G("obj")
    for _, wd in pairs(G("wheels").wheels) do
      local p = o:getNodePosition(wd.node1)
      list[#list + 1] = {wd = wd, along = p.x * fx + p.y * fy + p.z * fz}
    end
  end)
  if not ok or #list < 2 then return geo end
  local avg = 0
  for _, e in ipairs(list) do avg = avg + e.along / #list end
  local fSum, fN, rSum, rN, front = 0, 0, 0, 0, {}
  for _, e in ipairs(list) do
    if e.along > avg then
      fSum, fN = fSum + e.along, fN + 1
      front[#front + 1] = e.wd
    else
      rSum, rN = rSum + e.along, rN + 1
    end
  end
  if fN > 0 and rN > 0 and fSum / fN - rSum / rN > 0.5 then
    geo.wheelbase, geo.rear, geo.front = fSum / fN - rSum / rN, rSum / rN, front
  end
  return geo
end

-- Mean front wheel angle (rad, >= 0; esc.lua: acos of the planar node1 ->
-- node2 cosine, folded above pi/2), or nil.
local function frontAngle(geo)
  local o, sum, n = G("obj"), 0, 0
  for _, wd in ipairs(geo.front) do
    local ok, cv = pcall(function() return o:nodeVecPlanarCosRightForward(wd.node1, wd.node2) end)
    if ok and num(cv) then
      local a = acos(clamp(cv, -1, 1))
      if a > math.pi / 2 then a = math.pi - a end
      sum, n = sum + a, n + 1
    end
  end
  if n == 0 then return nil end
  return sum / n
end

-- Before any measurement: the wheel angle at full lock guessed from the
-- steering wheel lock.
local function defaultG0(wheelbase)
  local ok, lock = pcall(function() return G("v").data.input.steeringWheelLock end)
  if not ok or not num(lock) or lock <= 0 then lock = DEFAULT_LOCK end
  return tan(math.rad(clamp(lock / STEER_RATIO, 25, 40))) / wheelbase
end

-- The limit share f under the run's cap.
local function share() return min(F_LIMIT, st and st.cap or CAP_MAX) end

local function validCap(v)
  if num(v) and v >= CAP_MIN and v <= CAP_MAX then return v end
  return nil
end

-- The surface's static friction coefficient (1 when unavailable).
local function surfaceMu()
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  if not ok or not num(mu) or mu <= 0 then return 1 end
  return mu
end

-- Allowed acceleration on the current surface (m/s^2).
local function limit() return share() * EST_SHARE * MU_GAME * surfaceMu() * GRAVITY end

-- The hardest obstacle stop (m/s^2). Not scaled by the menu's cap: the cap is
-- a driving style, an obstacle stop is safety.
local function emergency() return EMERGENCY_SHARE * MU_GAME * surfaceMu() * GRAVITY end

-- Lateral acceleration of a manoeuvre over a shoulder: the driving limit on
-- at most MU_SHOULDER, whatever the road under the car is.
local function shoulderLimit()
  return share() * EST_SHARE * MU_GAME * min(surfaceMu(), MU_SHOULDER) * GRAVITY
end

-- The hardest braking over a shoulder (m/s^2): the emergency share on at
-- most MU_SHOULDER (mu: the surface's coefficient, default now), never above
-- stop (the stopping capability).
local function shoulderStop(stop, mu)
  return min(stop, EMERGENCY_SHARE * MU_GAME * min(mu or surfaceMu(), MU_SHOULDER) * GRAVITY)
end

local function active() return st.ev and st.ev.rec end

-- The profile's limit: over a shoulder the whole profile stays calmer while
-- the manoeuvre lasts (fearless/speed takes a(v), not a(s)).
local function driveLimit()
  local a, rec = limit(), active()
  -- (also a path whose lane bounds were widened onto a probed shoulder
  -- strip for a moving meeting, 0.4.2 9b B3: path.meetWide)
  if (rec and rec.shoulder) or (st.path and st.path.meetWide) then a = min(a, shoulderLimit()) end
  return a
end

-- The stopping capability (docs/v0.3.5-grip-plan.md 3.5): emergency() as its
-- base, lowered at once by the brakes' heat (st.bte) and by a measured
-- deceleration deficit (st.deficitCap); learning never raises it, but for
-- the measured share of a car without ABS (st.nab, q111).
local function stopCap()
  local base = emergency()
  local a = base * (st and st.bte or 1)
  -- a car without ABS (st.noAbs: slipLimit's reading) starts lower (0.4.5 PF 2)
  if st and st.noAbs then a = min(a, (st.nab and st.nab.share or C.NOABS_STOP_SHARE) * base) end
  if st and st.deficitCap then a = min(a, st.deficitCap) end
  return min(base, max(STOP_CAP_MIN, a))
end

-- The learned limits (docs/v0.3.5-grip-plan.md 3.3, 3.5). g: {profile,
-- surfs, mu, cap, stop, shoulder} (gripCtx). In dir at speed v: f * k *
-- mu_game * g over the lowest surface in contact (fearless/grip minLimit),
-- written as f * (k / K0) * EST_SHARE * MU_GAME * mu * g so that an empty
-- profile (k = K0, f = min(0.70, cap)) is exactly limit(); the plan drives
-- by grip's fp (the style's gripShare prior, g.prior, raises f on an
-- unconfirmed bin: laterally in full to 20 m/s, blended out to 30 m/s; the
-- braking only with brakePrior, the profile's ramps into a bend; 0.4.3 M, 5b),
-- and the second result stays the learned f. The shoulder's
-- limit stays a minimum, the braking never exceeds the stopping capability.
-- (0.4.8 N3) g.race (the pass's wish profile, the driving profile while an
-- overtake is live, VEH.powerCtx, and the evasion's checks of a pass,
-- evadePopts): on a loose surface the racing share GRIP.raceFp, not the 0.7
-- share: the customer's racing style on gravel ("ei aikeitakaan ohitella":
-- the 0.7 share's track, ~0.27 g in a bend, was slower than the traffic).
local function dirLimit(g, dir, v, brakePrior)
  -- (the racing share per surface before the minimum, GRIP.minLimit race)
  local lim = GRIP.minLimit(g.profile, g.surfs, dir, v, g.cap, g.prior, brakePrior, g.race)
  local a = lim.fp * (lim.k / GRIP.K0) * EST_SHARE * MU_GAME * g.mu * GRAVITY
  if g.shoulder then a = min(a, g.shoulder) end
  if dir == "brake" then a = min(a, g.stop) end
  return a, lim.f
end

-- The grip context of this frame: the run's profile (r.profile, learned in
-- place by fearless_vlearn), the surfaces in contact (vlearn's last step;
-- nil = unknown -> the defaults) and what limit() and stopCap() read now.
local function gripCtx(profile)
  local lrn = LRN()
  local surfs, main
  if lrn and lrn.contactSurfaces then surfs, main = lrn.contactSurfaces(st.runId) end
  local rec = active()
  local shoulder = (rec and rec.shoulder) or (st.path and st.path.meetWide) -- (as driveLimit)
  -- the style's grip prior (VEH.style()'s gripShare; VEH is declared below this)
  local sty = st.traffic and st.traffic.style or require("fearless/style").fearless
  return {profile = type(profile) == "table" and profile or nil, surfs = surfs, main = main, mu = surfaceMu(),
    cap = st.cap or CAP_MAX, stop = stopCap(), shoulder = shoulder and shoulderLimit() or nil,
    prior = type(sty) == "table" and sty.gripShare or nil}
end

-- The same context frozen (the profile's bins copied): what a rebuilt
-- profile planned with, compared every frame against the live one.
local function frozenCtx(g)
  local surfs = {}
  for i, x in ipairs(type(g.surfs) == "table" and g.surfs or {}) do surfs[i] = x end
  return {profile = GRIP.snapshot(g.profile, surfs), surfs = surfs, main = g.main, mu = g.mu, cap = g.cap,
    stop = g.stop, shoulder = g.shoulder, prior = g.prior}
end

-- The three limits and the stopping capability at speed v.
local function limitsAt(g, v)
  local lat, f = dirLimit(g, "lat", v)
  return {lat = lat, brake = dirLimit(g, "brake", v), accel = dirLimit(g, "accel", v), stop = g.stop, f = f}
end

local LIMIT_KEYS = {"lat", "brake", "accel", "stop"}

-- Whether the limits moved enough since the profile was built (3.5): a fall
-- of LIMIT_DROP of any of them or a change of the surface carrying the most
-- load (when the profile knows either) rebuilds at once, a rise only above
-- LIMIT_RISE (the old 5 % hysteresis, so a steady drive does not rebuild).
local function limitsMoved(g, now, v)
  -- (0.4.8 N3 fix) live and built limits in the same mode: a profile built
  -- with the pass's racing share (g.race) compares the live context's racing
  -- limits, so a change of the effective racing limit rebuilds (the share's
  -- own switch rebuilds as the power mode's, "power")
  local pg = st.profG
  if not pg then return true end
  local was = limitsAt(pg, v)
  if pg.race and not g.race then
    g.race = true
    now = limitsAt(g, v)
    g.race = nil
  end
  for _, q in ipairs(LIMIT_KEYS) do
    if now[q] < (1 - LIMIT_DROP) * was[q] then return true, "drop" end
    if now[q] > (1 + (q == "lat" and LIMIT_RISE_LAT or LIMIT_RISE)) * was[q] then return true, "rise" end
  end
  if g.main ~= st.profG.main and (GRIP.hasSurface(g.profile, g.main) or GRIP.hasSurface(g.profile, st.profG.main)) then
    return true, "surface"
  end
  return false
end

-- The lowest of f(v) over 0..v0 (f is linear between the grip bins'
-- centres, so its lowest value is at one of them or at an end).
local function lowestTo(f, v0)
  local a = min(f(0), f(v0))
  for _, c in ipairs(GRIP.CENTERS) do
    if c < v0 then a = min(a, f(c)) end
  end
  return a
end

-- State -----------------------------------------------------------------------

local function validGoal(d)
  if num(d) and d >= 0 then return d end
  return nil
end

-- path is both the route window (win, goalW on it) and the driving path
-- (path, goalS on it) until a manoeuvre commits.
local function newState(r, path, window)
  local geo = geometry()
  local goal = validGoal(window and window.goalDist)
  return {runId = r.id, path = path, win = path, seq = num(window and window.seq) and window.seq or 0,
    goalS = goal, goalW = goal, geo = geo, G0 = defaultG0(geo.wheelbase), K = 0, kLearn = C.newUndersteer(0, K_PRIOR_X), t = 0,
    -- (0.4.8 fix J) the run's start counts as a quiet frame (VEH.trackSkip
    -- "after" for TRACK_HOLD_S): a car handed over at speed converges on
    -- its line from wherever the driver left it (15:53: ~2.1 m off at
    -- 6.8 m/s), not its tracking; those samples held the p95 at 1.9 m for
    -- the window's 20 s and closed the own-lane corridor at a meeting
    trackQuietT = 0,
    long = C.newLong(), brakeCap = 1, lockBrake = 1, mode = path and "calib" or "stop_straight",
    tcs = C.newTcs(), slide = C.newSlide(), trackWin = LN.newTrackWindow(),
    calib = {i = 1, t = 0, samples = {}}, profDirty = true, bend = nil,
    profile = type(r.profile) == "table" and r.profile or nil, bte = 1, capRep = 1, capT = 0}
end

-- The car's half-width (m), read once per run.
local function halfWidth()
  if not st.halfW then
    local okW, w = pcall(function() return G("obj"):getInitialWidth() end)
    st.halfW = (okW and num(w) and w > 0 and w or DEFAULT_WIDTH) / 2
  end
  return st.halfW
end

-- The car's body from the rear axle (fearless/evader ctx.car): half-width,
-- front and rear ends along the forward axis.
local function bodyDims(geo)
  geo = geo or st.geo
  local w, len = DEFAULT_WIDTH, DEFAULT_LENGTH
  local okW, a = pcall(function() return G("obj"):getInitialWidth() end)
  if okW and num(a) and a > 0 then w = a end
  local okL, b = pcall(function() return G("obj"):getInitialLength() end)
  if okL and num(b) and b > 0 then len = b end
  local front = len / 2 - geo.rear -- the position at the body's centre when the front is unknown
  local px, py = vec("getPosition")
  local qx, qy = vec("getFrontPosition")
  local dx, dy = vec("getDirectionVector")
  local l = dx and sqrt(dx * dx + dy * dy) or 0
  if px and qx and l > 1e-6 then front = ((qx - px) * dx + (qy - py) * dy) / l - geo.rear end
  front = clamp(front, 0, len)
  return {halfWidth = w / 2, front = front, rear = len - front}
end

local function kinematics(geo)
  geo = geo or st.geo
  local x, y, z = vec("getPosition")
  local vx, vy = vec("getVelocity")
  local dx, dy = vec("getDirectionVector")
  if not (x and vx and dx) then return nil end
  local l = sqrt(dx * dx + dy * dy)
  if l < 1e-6 then return nil end
  local fx, fy = dx / l, dy / l
  -- the body's lateral centre, not the ref node (M.centreLat; left = (-fy, fx)):
  -- the line, the room and the gaps all hold the car's centre
  local cl = geo.centreLat or 0
  if cl ~= 0 then x, y = x - fy * cl, y + fx * cl end
  local okR, r = pcall(function() return G("obj"):getYawAngularVelocity() end)
  return {x = x, y = y, z = z, fx = fx, fy = fy, vx = vx, vy = vy, u = vx * fx + vy * fy, w = vx * fy - vy * fx,
    speed = sqrt(vx * vx + vy * vy), r = okR and num(r) and r or 0,
    rx = x + fx * geo.rear, ry = y + fy * geo.rear}
end

-- The rear axle's place on the path (pure pursuit measures from there).
-- A profiling move's path (fearless_vprofile M3) runs round one circle many
-- times: its laps overlap, so a search over the whole path (a new path, no
-- hint) would pick whichever lap's chords lie closest, often a late one near
-- the path's end, whose stop then brakes the car. The move's first projection
-- on a path starts from the car's last place along it (the path's start at
-- first) instead.
local function manHint(path, s)
  local pts = path.pts
  for i = 1, path.n - 1 do
    if pts[i + 1].s >= s then return i end
  end
  return path.n - 1
end

local function project(k)
  if not st.path then return nil end
  local hint = st.hint
  if hint == nil and st.man then hint = manHint(st.path, st.manS or 0) end
  local pr = P.project(st.path, k.rx, k.ry, hint, k.z)
  st.hint = pr.i
  if st.man then st.manS = pr.s end
  return pr
end

-- The highest speed the scan allows (docs/v0.3.4-topspeed-plan.md 3.3): an
-- obstacle entering its reach is confirmed (lim.tConfirm) and stopped for with
-- the stopping capability with a margin (control OBS_STOP_SHARE of stopCap,
-- 0.4.5 PF fix 1b). Without the scan's limits the old constants apply.
local function radarMax(lim)
  local a = C.OBS_STOP_SHARE * stopCap()
  if lim then return O.maxSpeed(a, lim.tConfirm, OBSTACLE_GAP, lim.reach) end
  return O.maxSpeed(a, O.CONFIRM_S, OBSTACLE_GAP)
end

-- The stop of the active record's last-resort constraints on the driving
-- path (see rebuildProfile), nil when none.
local function lastResortS(rec)
  local s
  for _, c in ipairs(rec.list or {}) do
    if c.lastResort and c.back then
      local e = P.project(st.path, c.back.x, c.back.y).s + st.dims.rear + EV.FACE_GAP + LAST_RESORT_RUN
      s = s and min(s, e) or e
    end
  end
  return s
end

-- The speed profile from the car's place and speed (the forward pass keeps
-- the plan reachable, so the speed loop's integrator does not wind up). The
-- goal and the window end are for the reference point: the rear axle (which
-- the profile follows) stops that much earlier. g: the frozen grip context
-- (frozenCtx) the three limits come from (aBrake <= g.stop at every speed).
-- A binding obstacle stop that no longer fits with the normal braking brakes
-- with what it needs from the car's place, at most the stopping capability
-- (st.obsHard): planning the full braking would let the forward pass speed
-- up towards the obstacle first.
local function rebuildProfile(g, s0, v0)
  local stopping = st.mode == "stop_follow"
  local stopS = min(st.goalS or math.huge, st.path.length) + st.geo.rear - END_MARGIN
  -- what an "end" of the profile is in plan.lim (docs/v0.3.4-topspeed-plan.md 4)
  local limEnd = st.goalS and st.goalS <= st.path.length and "end" or "window"
  -- hard: a stop that must be reached, braking up to g.stop if needed
  -- (a confirmed obstacle; the scan_failed stop within the scanned reach)
  local hard = false
  if stopping and st.stopS and st.stopS < stopS then stopS, limEnd, hard = st.stopS, "end", st.stopA ~= nil end
  local function brakeF(v) return (dirLimit(g, "brake", v)) end
  -- (q103) a drawn bend overshoot asks (1 + f) of the lateral limit in the plan's bend speed, nothing else
  local over = not (g.race or st.man) and st.bendOver and st.bendOver.f or 0
  -- (q103 phase 3) the calm side (level < 100, an ordinary drive only: st.calmOf): the bend and acceleration shares
  -- scale the limits the plan is built from, nothing else; 1 at 100 % (an exact no-op)
  local calm = st.calmOf and st.calmOf(g)
  -- (q162) above 100 % the level's permanent bend share (> 1, VEH.hiGrip) takes the calm side's place: the bend speed only
  local gripS, accS = calm and calm.gripShare or st.hiGrip and st.hiGrip(g) or 1, calm and calm.accelShare or 1
  -- (latR: the real limit; latU: the calm share's, the bend speed's. The friction ellipse, so the braking and the
  -- acceleration capability, reads the real one: the share softens the bend speed, never the stopping)
  local function latR(v) return (dirLimit(g, "lat", v)) end
  local function latU(v) return latR(v) * gripS end
  local latF = over > 0 and function(v) return latU(v) * (1 + over) end or latU
  -- (what the learning is told: the scale this plan was built with, the ending frame's too)
  st.profOver, st.profOverId = over > 0 and over or nil, over > 0 and st.bendOver.id or nil
  -- (g.power: the pass's wish profile only, VEH.wishProf: the car's measured
  -- full-throttle envelope instead of the grip estimate, 0.4.3 5f)
  local function accF(v)
    local a = dirLimit(g, "accel", v) * accS
    if g.power then a = g.power(v, a) end
    return a
  end
  -- a profiling move (opts.maneuver) passes the learned limits by (docs/
  -- v0.3.7-profiling-plan.md 3.1): the profile keeps only its stops (the
  -- stopping capability, the radar's top speed, an obstacle, the path's end)
  if st.man then
    latF, accF, brakeF = SP.const(MAN_FREE), SP.const(MAN_FREE), SP.const(g.stop)
  end
  local aBrake = brakeF
  if stopping then
    if st.stopA then
      -- the stop's braking was sized at its start: never over the capability now
      aBrake = SP.const(min(st.stopA, g.stop))
    else
      aBrake = function(v) return STOP_SHARE * brakeF(v) end
    end
  end
  -- A manoeuvre committed with a harder entry braking (evade.plan aNeed)
  -- brakes that hard until the ramp's end: else the backward pass could not
  -- bring the car down to the entry speed where the ramp starts.
  local rec = active()
  local aNow = brakeF(v0)
  -- (over a shoulder at most its grip's braking: the same cap as the
  -- evasion's checks, evadePopts stopMax)
  if not stopping and rec and not rec.pastS1 and rec.aNeed > aNow then
    local cap = rec.shoulder and shoulderStop(g.stop, g.mu) or g.stop
    aBrake = SP.const(min(cap, max(aNow, rec.aNeed)))
  end
  st.obsHard = false
  if st.obsStopS and st.obsStopS <= stopS then stopS, limEnd, hard = st.obsStopS, "obstacle", true end
  -- the car ahead's stopping point (fearless/guard leadStop, 0.4.0 10.2):
  -- a hard stop like an obstacle's
  if st.leadStopS and st.leadStopS <= stopS then stopS, limEnd, hard = st.leadStopS, "vehicle", true end
  local late = st.lateMeet and st.lateMeet.stop
  if late then
    local s = P.project(st.path, late.x, late.y, nil, late.z).s
    if s <= stopS then stopS, limEnd, hard = s, "vehicle", true end
  end
  -- a crossing car's yield stop (fearless/cross, 0.4.0 10.6): the same hard stop
  local crossS = st.crossStop and st.crossStop.stopS
  if crossS and crossS <= stopS then stopS, limEnd, hard = crossS, "vehicle", true else crossS = nil end
  -- a turn sharper than the car without probed room (VEH.turnStep, 0.4.5 PG)
  if st.turnStopS and st.turnStopS <= stopS then stopS, limEnd, hard = st.turnStopS, "turn_room", true end
  -- a closed corner the car cannot steer in its lane (VEH.cornerWaitStep, stop-047 L)
  if st.cornerWaitS and st.cornerWaitS <= stopS then stopS, limEnd, hard = st.cornerWaitS, "corner_wait", true end
  -- (0.4.8 fix G2) the standing escape's hold (VEH.passStandRecheck): a hard stop at the car, braked at the
  -- capability like a car ahead's stop (only while the hold is on; its own name: no lead feed-forward scale)
  local shS = st.standBack and st.standBack.held and st.standHoldS
  if shS and shS <= stopS then stopS, limEnd, hard = shS, "stand_hold", true end
  -- A last-resort pass (fearless/evader: the stop no longer fit before
  -- the obstacle) brakes through it: a stop LAST_RESORT_RUN beyond the
  -- pass's end that does not fit either, so the car brakes up to the
  -- stopping capability until its front is past the obstacle
  -- (evasionStep drops the stop there).
  local lrS = not stopping and rec and lastResortS(rec)
  -- (a confirmed obstacle's own stop, not a last resort's: the margin below)
  local obsOwn = limEnd == "obstacle"
  -- the hardest braking of a hard stop: the stopping capability, a last-
  -- resort shoulder pass's its grip (0.3.6 review 2: as evadePopts stopMax)
  local hardCap = g.stop
  if lrS and lrS <= stopS then
    stopS, limEnd, hard, obsOwn = lrS, "obstacle", true, false
    if rec.shoulder then hardCap = shoulderStop(g.stop, g.mu) end
  end
  -- The car ahead's stopping point is planned with the stopping capability
  -- (0.4.0 10.2: "fearless" follows close): only the stop's own ramp
  -- (fearless/speed stopBrake), curves and other limits keep aBrake.
  local stopBrake = nil
  if limEnd == "vehicle" or limEnd == "stand_hold" then
    stopBrake = SP.const(hardCap)
    -- (0.4.5 PD review 2) a gap front's stop with the room (VEH.gapRoom):
    -- the braking that stops there from now (at least 1 m/s^2), below the
    -- capability (VEH is not in scope here)
    local room = stopS - s0
    if st.gapRoomOn and stopS == st.leadStopS and room > 0 then
      stopBrake = SP.const(min(hardCap, max(1, v0 * v0 / (2 * room))))
    end
    st.obsHard = v0 * v0 > 2 * hardCap * (stopS - s0)
  elseif hard then
    local room = stopS - s0
    -- A confirmed obstacle's stop ramps with at most OBS_STOP_SHARE of the
    -- capability while that fits (0.4.5 PF fix 1b: a car braking 0.8-1.0
    -- of stopCap never trips the deficit, and a ramp at stopCap left it
    -- short); else at the rate the room needs, up to the capability.
    local aObs = obsOwn and C.OBS_STOP_SHARE * hardCap or nil
    if aObs and v0 * v0 <= 2 * min(lowestTo(aBrake, v0), aObs) * room then
      local ab = aBrake
      stopBrake = function(v) return min(ab(v), aObs) end
    elseif aObs or v0 * v0 > 2 * lowestTo(aBrake, v0) * room then
      aBrake = SP.const(room > 0 and min(hardCap, v0 * v0 / (2 * room)) or hardCap)
      st.obsHard = true
    end
  end
  -- With obstacle detection the car stays slow enough to stop (with the
  -- stopping capability) for what the scan can see and confirm (radarMax).
  if st.scanOn and not st.radarV then st.radarV = radarMax(OB() and OB().limits(st.runId)) end
  local vMax = st.scanOn and min(V_MAX, st.radarV) or V_MAX
  -- the comfort gap to the car ahead (fearless/guard comfort): its target
  -- caps the whole profile (behind a car the road beyond does not matter yet)
  local vmaxName = vMax < V_MAX and "reach" or "vmax"
  -- (q103 phase 3) the calm side's speed ceiling, the road pace times the level's factor
  if calm and calm.vCeil and calm.vCeil < vMax then vMax, vmaxName = calm.vCeil, "level" end
  -- (0.4.8 fix C) a comfort target's entry (VEH.comfortFilter): a static
  -- ramp at the car down to it at the entry's rate (SP ramp), not a flat
  -- vMax. Its speed at the car falls with time from the entry's start
  -- (ce.v, ce.t), within ce.band of the car's (re-based there; VEH is not
  -- in scope here):
  -- anchored at the car's own speed at every 10 Hz rebuild it followed the
  -- car, and the feed-forward's braking at the plan's 3.9 m/s^2 was 6 m/s^2
  -- at 50 m/s (the drag), never corrected; a car under it holds the plan
  -- flat (fearless/speed's hump) and eases off.
  local entry = nil
  local ce = st.comfortIn
  if st.comfortV and st.comfortV < vMax and ce and v0 > st.comfortV then
    ce.v, ce.t = ce.v or v0, ce.t or st.t
    local vR = ce.v - ce.a * max(0, st.t - ce.t)
    local lo, hi = v0 - ce.band[1], v0 + ce.band[2]
    if vR < lo or vR > hi then
      vR = clamp(vR, lo, hi)
      ce.v, ce.t = vR, st.t
    end
    entry = {s0, vR, ce.a, st.comfortV}
  elseif st.comfortV and st.comfortV < vMax then
    vMax, vmaxName = st.comfortV, "vehicle"
  end
  -- the lane mode's speed caps (VEH.laneCapsStep: ranges ahead of the car
  -- where it was then, placed from where it is now)
  local caps, lc = nil, st.laneCaps
  if lc then
    local base = s0 - (st.t - lc.t) * lc.v
    caps = {}
    -- (a late way in's slow cap for a car the pass passes, cp.slow: off
    -- under the committed pass and in the acceptance's profile, st.slowOff;
    -- the pass's own line and checks keep the car clear of it, 0.4.3 Q2-c)
    local off = st.slowOff or (st.pass and st.pass.plan and st.pass.plan.ids)
    local live = st.pass and not st.pass.done
    local gb = not live and not (st.laneBuild and st.laneBuild.fail) and st.laneGapBack or nil
    local gt = gb ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[gb]
    if gt and type(gt.accel) == "number" and -gt.accel >= 1 then gb = nil end -- (VEH.GAP_BACK_LEAD_A)
    -- (0.4.8 fix D, m1: only the track's generation it was set for, a pooled id's new car never)
    if gb ~= nil and not (gt and gt.gen == st.laneGapGen) then gb = nil end
    for _, cp in ipairs(lc.list) do
      local skip = false
      for _, id in ipairs(cp.slow ~= nil and off or {}) do skip = skip or id == cp.slow end
      -- (nor for a done gap pass's front car, VEH.gapBackId's, a failed
      -- solve's cap kept: 0.4.7 int M4; VEH is not in scope here)
      if cp.slow ~= nil and cp.slow == gb then skip = true end
      -- (a squeeze range for a car the active commitment owns: off, VEH.committed)
      if cp.sq ~= nil and st.sqOff and st.sqOff.ids[cp.sq] then skip = true end
      if not skip then caps[#caps + 1] = {base + cp[1], base + cp[2], cp[3]} end
    end
    if #caps == 0 then caps = nil end
  end
  -- the overtake's way back (10.5 (b)): the speed held behind the lead
  if st.passCaps then
    caps = caps or {}
    for _, cp in ipairs(st.passCaps) do caps[#caps + 1] = cp end
  end
  -- (q124c) the near pass held back beside the passed car (VEH.nearCap), on the line it was set on
  local nc = st.pass and st.pass.nearCap
  if nc and nc.path == st.path then
    caps = caps or {}
    caps[#caps + 1] = nc
  end
  -- a squeeze past a standing car (0.4.3, fearless/cons vCap): its speed cap
  -- over the influence interval on the driving path
  local sqCaps = rec and CN.caps(st.path, rec.list, st.dims)
  if sqCaps then
    caps = caps or {}
    for _, cp in ipairs(sqCaps) do caps[#caps + 1] = cp end
  end
  -- (q134c review 2) an over run (fearless/evader rec.overV): the whole path at the squeeze speed while it lasts
  if rec and rec.overV then
    caps = caps or {}
    caps[#caps + 1] = {-1e9, 1e9, rec.overV}
  end
  -- a narrow road's passage cap (0.4.3 C1, VEH.passage): "passage" in
  -- plan.lim when no other cap is there
  local capName = caps and "lane" or "passage"
  local psg = st.passageOf and st.passageOf(st.path)
  if psg and psg.caps then
    caps = caps or {}
    for _, cp in ipairs(psg.caps) do caps[#caps + 1] = cp end
  end
  -- a wide turn's band (VEH.turnCaps, 0.4.5 PG): "turn" when alone
  local tcaps = st.turnCapsOf and st.turnCapsOf(st.path)
  if tcaps then
    if not caps then capName = "turn" end
    caps = caps or {}
    for _, cp in ipairs(tcaps) do caps[#caps + 1] = cp end
  end
  -- the ramps into a bend brake with the style's grip prior (0.4.3 5b) where
  -- this frame brakes plainly; a stop's share, a sized stop, an evasion's or a
  -- hard stop's braking hold there too, and every other ramp keeps aBrake
  local curveBrake = aBrake
  if aBrake == brakeF and not st.man then curveBrake = function(v) return (dirLimit(g, "brake", v, true)) end end
  -- the bend limits' minimum filter for the route's node polygon only (an
  -- evasion's line is a smooth spline, and its swerve kept its validated speeds)
  -- (q103) latR: the unscaled limit the friction ellipse (the longitudinal share) keeps; the guard reads this plan, the
  -- one the car drives (its braking is the unscaled ellipse's)
  local latE = (over > 0 or gripS ~= 1) and latR or nil
  st.prof = SP.profile(st.path, {aLat = latF, aLatEllipse = latE, aBrake = aBrake, aAccel = accF, stopS = max(stopS, 0),
    v0 = v0, sStart = s0, vMax = vMax, stopBrake = stopBrake, caps = caps, curveBrake = curveBrake,
    curveSpan = not active() and SP.CURVE_SPAN or 0, ramp = entry})
  -- (0.4.8 fix C round 2) the entry never weakens a hard stop: the ramp is
  -- one more static limit (min with every other, the hard stop's ramp
  -- included, whose samples keep their own lim "end" and feed-forward);
  -- a hard stop that no longer fits (obsHard) ends it: the flat target
  -- again, as before the entry. (Ending it whenever the stop's ramp bound
  -- the car stepped the flat target in: 9.4 m/s^2 at 33 m/s, 75 m behind a
  -- 14 m/s lead, in the fast approach whose lead appears.)
  if entry and st.obsHard then
    st.comfortIn, vMax, vmaxName = nil, st.comfortV, "vehicle"
    st.prof = SP.profile(st.path, {aLat = latF, aLatEllipse = latE, aBrake = aBrake, aAccel = accF, stopS = max(stopS, 0),
      v0 = v0, sStart = s0, vMax = vMax, stopBrake = stopBrake, caps = caps, curveBrake = curveBrake,
      curveSpan = not active() and SP.CURVE_SPAN or 0})
  end
  st.profG, st.profDirty, st.profVMax = g, false, vMax
  -- (0.4.5 PD) a live gap pass's front car by its motion (VEH.leadStep)
  st.prof.lead = st.gapLead
  -- "reach": the scan's reach lowered vMax; "obstacle": a detected obstacle's stop;
  -- "vehicle": a car ahead's stopping point or comfort target; "lane": a lane speed cap
  -- (or another range cap); "passage": only a narrow road's passage cap
  st.limName = {vmax = vmaxName, ["end"] = limEnd, cap = capName, entry = "vehicle"}
  -- (the crossing car's stop binds the profile's end: VEH.waitStep, VEH.crossStep)
  if crossS and stopS == crossS then st.limName.cross = true end
end

-- What binds the plan at s for the log (docs/v0.3.4-topspeed-plan.md 4).
local function limAt(s)
  local l = SP.limAt(st.path, st.prof, s)
  return st.limName[l] or l
end

-- The offset (m, right-positive) of path from the raw route where pr (a
-- projection onto path) is, from its samples' dev (fearless/path): the place
-- on the road is dev + pr.lat. 0 where the samples carry none.
local function devAt(path, pr)
  local pts = path and path.pts
  local a, b = pts and pr and pts[pr.i], pts and pr and pts[pr.i + 1]
  if not (a and b and num(a.s) and num(b.s)) then return 0 end
  local da, db = num(a.dev) and a.dev or 0, num(b.dev) and b.dev or 0
  local span = b.s - a.s
  return da + (db - da) * (span > 1e-9 and clamp((pr.s - a.s) / span, 0, 1) or 0)
end

-- The room (m) between the car's side and the nearer road edge where pr is:
-- the route's half-width around the raw route less |the path's offset from it
-- (fearless/path dev) + the line error| and the car's half-width. nil when
-- the road is not known there.
-- On the full road's line in a bend the room is on the bend's outside (k > 0
-- bends right: the outside is left), where a search's slide takes the car:
-- the inside's room does not protect it (0.3.6 8.3 decision 7). The centre
-- line keeps the nearer edge (0.3.5).
local function roadMargin(pr)
  if not (pr and num(pr.hw) and pr.hw > 0 and num(pr.lat) and st.path and st.path.pts) then return nil end
  local o = devAt(st.path, pr) + pr.lat
  local p = st.path.pts[pr.i]
  local k = st.lineNow ~= "centre" and p and num(p.k) and p.k or 0
  if abs(k) > 1e-4 then return pr.hw + (k > 0 and o or -o) - halfWidth() end
  return pr.hw - abs(o) - halfWidth()
end

-- Whether this frame's bend may search the lateral limit (3.4). latDemand:
-- the lateral acceleration asked (m/s^2), latLimit the limit now.
local function probeOk(lim, v, pr, g, latDemand, latLimit)
  local binds = lim == "curve" or (lim == "none" and latDemand >= PROBE_DEMAND * latLimit)
  -- (q103) no speculative search in a drawn bend overshoot: the bend itself is the experiment
  if st.bendOver then return false end
  if not binds or st.mode ~= "drive" or active() or g.shoulder then return false end
  if (st.cap or CAP_MAX) < CAP_MAX - 1e-9 or v >= PROBE_V_MAX then return false end
  local room = roadMargin(pr)
  return room ~= nil and room >= PROBE_MARGIN
end

-- Control -------------------------------------------------------------------------

local function absOn()
  local h = electric("hasABS")
  return h == true or (num(h) and h > 0)
end

-- Without ABS: a locking wheel (slip far above any braking slip) eases the
-- brake at once; the cap comes back fast to just under the brake that
-- locked, then probes higher slowly (a crude ABS). st.brkCmd (the commanded
-- brake) and st.noAbs: stopCap and stopCapStep's deficit window (0.4.5 PF 2).
local function slipLimit(brk, v, dt)
  st.brkCmd, st.noAbs = brk, not absOn()
  if st.noAbs and not st.nab then st.nab = C.newNoAbs(PR.noAbsShare(st.profile)) end -- (q111)
  if not st.noAbs then
    st.brakeCap = 1
    return brk
  end
  local slip = 0
  pcall(function()
    for _, wd in pairs(G("wheels").wheels) do slip = max(slip, abs(wd.lastSlip or 0)) end
  end)
  if brk > 0 and v > 1 and slip > SLIP_BASE + SLIP_SHARE * v then
    local applied = electric("brake")
    applied = num(applied) and applied or brk
    if not st.locking then st.lockBrake = applied end
    st.locking = true
    st.brakeCap = max(0.05, min(st.brakeCap, applied) * BRAKE_EASE)
  else
    st.locking = false
    local rate = st.brakeCap < BRAKE_HOLD * st.lockBrake and BRAKE_RECOVER or BRAKE_PROBE
    st.brakeCap = min(1, st.brakeCap + rate * dt)
  end
  return min(brk, st.brakeCap)
end

-- The driven wheels' largest slip (m/s).
local function drivenSlip()
  local slip = 0
  pcall(function()
    for _, wd in pairs(G("wheels").wheels) do
      if wd.isPropulsed and not wd.isBroken then slip = max(slip, abs(wd.lastSlip or 0)) end
    end
  end)
  return slip
end

-- Traction control (fearless/control tcsCoef, after the game AI's): the driven
-- wheels' largest slip gives the throttle coefficient, smoothed. Only slip
-- under throttle is wheelspin: braking (its slip is the slip limiter's) or
-- coasting opens it again. Also at a standstill (ai.lua skips it there): a
-- spin that ended in a stop (uphill, an obstacle) opens again once the wheels
-- grip, else the car could not pull away; wheels spinning in place (a car
-- held on a climb or on ice) are cut, so the tyres find their static grip.
-- The working slip is the loose surfaces' (plan 0.4.2 3.5) only when every
-- surface in contact (fearless_vlearn's last step) is loose: mixed asphalt
-- and gravel, an unknown material or no contact yet keep the asphalt's,
-- the narrower one.
local function tractionCoef(speed, dt, driving)
  local target = 1
  if driving then
    local lrn, cls = LRN(), nil
    local surfs = lrn and lrn.contactSurfaces and lrn.contactSurfaces(st.runId)
    if type(surfs) == "table" and #surfs > 0 then
      cls = "loose"
      for i = 1, #surfs do
        if L.surfaceClass(surfs[i]) ~= "loose" then cls = nil break end
      end
    end
    target = C.tcsCoef(drivenSlip(), speed, cls)
  end
  return C.tcsSmooth(st.tcs, target, dt)
end

-- G0 from the wheel angle and K from the yaw rate, only while the realised
-- steering holds still (the wheels and the yaw lag the input) and the tyres
-- grip: not from a rear slip angle of SLIDE_ON / 2 up (the raw angle, the
-- slide weight lags its build-up, whose yaw does not come from the steering)
-- nor while traction control cuts the throttle under TCS_HOLD (wheelspin; on
-- gravel it trims ~5 % through a whole curve that still grips).
local K_BETA = C.SLIDE_ON / 2
local K_TCS = TCS_HOLD
local function learnSteer(k, dt, slide, betaR)
  st.kStep, st.g0Step = nil, nil
  local s = electric("steering_input")
  if not num(s) or dt <= 0 then return end
  -- the start surface once fearless_vlearn knows it, before any K sample
  if st.kSeed and LRN() then
    local _, surf = LRN().contactSurfaces(st.runId)
    if surf then
      st.kSeed = nil
      local kp, _, ks = PR.steerStart(st.profile, surf)
      if kp and ks ~= st.kSurf then st.K, st.kLearn, st.kSurf = kp, C.newUndersteer(kp, K_LOAD_X), ks end
    end
  end
  local steady = st.prevS ~= nil and abs(s - st.prevS) < 0.3 * dt
  st.prevS = s
  st.sLag = (st.sLag or s) + (s - (st.sLag or s)) * min(1, dt / K_LAG)
  if not steady or slide > 0 or abs(betaR) >= K_BETA or st.tcs.v < K_TCS then return end
  if abs(s) >= 0.1 then
    local d = frontAngle(st.geo)
    if d and d > 0.01 then
      st.G0 = st.G0 + (tan(d) / (abs(s) * st.geo.wheelbase) - st.G0) * min(1, dt / LEARN_TAU)
      st.g0Step = true
    end
  end
  local kNew, counted = C.understeerK(st.kLearn, st.G0, st.sLag, k.u, k.r, dt / K_TAU, K_ALAT, emergency(), K_MAX)
  st.K, st.kStep = kNew or st.K, counted or nil
  if counted then st.kSeed = nil end -- learning began: the start K stays
end

-- Oversteer recovery: the rear axle's slip angle (rad, right +: the rear
-- moves right of the heading) and the smoothed slide weight (0 when
-- countersteer is off, st.slide nil).
local function slideWeight(k, dt)
  local betaR = k.u > 0.5 and atan2(C.lateralAt(k.w, k.r, st.geo.rear), k.u) or 0
  if not st.slide then return 0, betaR end
  -- The front axle's travel direction (rear + wheelbase ahead) and its turn rate.
  local wf = C.lateralAt(k.w, k.r, st.geo.rear + st.geo.wheelbase)
  local travel = C.travelAngle(k.u, wf)
  local sl = st.slide
  if dt > 0 and sl.travel then -- smoothed over ~0.05 s: frame-to-frame velocity jitter
    sl.rate = (sl.rate or 0) + ((travel - sl.travel) / dt - (sl.rate or 0)) * min(1, dt / SLIDE_RATE_TAU)
  end
  sl.travel, sl.wf = travel, wf
  return C.slideSmooth(sl, C.slideTarget(betaR, k.u), dt), betaR
end

-- The brakes' smallest thermal efficiency (wheels.lua: wd.brakeThermalEfficiency,
-- 0 for a molten brake), 1 when the wheels do not tell.
local function brakeEfficiency()
  local e
  pcall(function()
    for _, wd in pairs(G("wheels").wheels) do
      local x = wd.brakeThermalEfficiency
      if num(x) and not wd.isBroken then e = min(e or 1, x) end
    end
  end)
  return e and clamp(e, 0, 1) or 1
end

local function round2(x) return math.floor(x * 100 + 0.5) / 100 end

-- The driving line's fields of the plan sample (docs/v0.3.6-line-plan.md 4):
-- line (what the window drives), dev (the path's offset from the raw route
-- at the car), bnd_l / bnd_r (the room fearless/line gave it there, left and
-- right of the raw route; nil without bounds), track (the tracking allowance
-- in them: line.TRACK's or the run's p95 envelope by speed, whichever is
-- larger, VEH.trackAtFn) and path_ms
-- (the window's build time).
local function planLine(plan, pr)
  plan.line = st.lineNow
  if not pr then return end
  plan.dev = round2(devAt(st.path, pr))
  local p = st.path and st.path.pts and st.path.pts[pr.i]
  if p and num(p.blo) and num(p.bhi) then
    -- the effective allowance: the table's, or the run's p95 the window was built with
    local tm = st.path.trackEnv or st.path.trackMin or (st.win and st.win.trackMin) or 0
    plan.bnd_l, plan.bnd_r, plan.track = round2(-p.blo), round2(p.bhi), round2(max(LN.track(nil, p.k), tm))
  end
  if st.win and num(st.win.ms) then plan.path_ms = round2(st.win.ms) end
  -- the edge check (0.3.6 8.3): the run's extra edge margins and the
  -- probe's accepted reach ahead of the car
  local run = st.edgeRun
  if run then
    plan.edge_m_l, plan.edge_m_r = round2(run.extra.left), round2(run.extra.right)
    local res = OB() and OB().edgeResult and OB().edgeResult(st.runId)
    if res and num(res.ahead) then plan.edge_ok = round2(res.ahead) end
  end
end

-- One frame of the stopping capability (3.5): the brakes' heat, a measured
-- deficit in a hard braking (also under ABS: the applied brake counts, not
-- the wheels), the slow recovery and the stop_cap events. Returns true
-- when the capability fell.
local function stopCapStep(c, k, dt)
  local before = stopCap()
  st.bte = brakeEfficiency()
  if dt <= 0 then return stopCap() < before end
  st.capT = st.capT + dt
  local brk = electric("brake")
  if not num(brk) then brk = st.lastBrk or 0 end
  local why
  -- the surfaces in contact and the friction estimate: a change of either
  -- marks st.capSurfT, the deficit window counts only DEFICIT_SETTLE_S
  -- after it (0.4.5 PF fix 5)
  local lrn, surfs, main = LRN(), nil, nil
  if lrn and lrn.contactSurfaces then surfs, main = lrn.contactSurfaces(st.runId) end
  local names = {}
  if type(surfs) == "table" then
    for i = 1, #surfs do names[i] = tostring(surfs[i]) end
    table.sort(names)
  end
  local key, mu = tostring(main) .. "|" .. table.concat(names, ","), surfaceMu()
  if st.capSurf and (key ~= st.capSurf or abs(mu - st.capMu) > C.DEFICIT_MU_TOL * st.capMu) then
    st.capSurfT = st.capT
  end
  -- (q116) the no-ABS learner's own settling: only other ground counts, not a hop (no contact) nor the friction
  -- estimate moving with the load (4-7 % from throttle to brake in log 20261207_170111: no braking ever counted)
  local ground = table.concat(names, ",")
  if ground ~= "" then
    if st.nabGround and ground ~= st.nabGround then st.nabGroundT = st.capT end
    st.nabGround = ground
  end
  if key ~= st.capSurf or not st.capMu or abs(mu - st.capMu) > C.DEFICIT_MU_TOL * st.capMu then
    st.capSurf, st.capMu = key, mu
  end
  local steady = not st.capSurfT or st.capT - DEFICIT_WINDOW_S - st.capSurfT >= C.DEFICIT_SETTLE_S
  -- a hard braking: the applied brake (also under ABS), or without ABS the
  -- anti-lock cutting a firm commanded brake (slipLimit: the deficit then is
  -- the car's and the anti-lock's together, 0.4.5 PF 2)
  local cmd = st.brkCmd or 0
  local cut = st.noAbs and cmd >= C.DEFICIT_CUT_BRAKE and (st.brakeCap or 1) < cmd - C.DEFICIT_CUT_GAP
  if (brk >= DEFICIT_BRAKE or cut) and k.u > DEFICIT_MIN_SPEED then
    local hb = st.hardBrake or {t = 0, hist = {}}
    st.hardBrake = hb
    hb.t = hb.t + dt
    local fx, fy, dz = vec("getDirectionVector")
    local n3 = fx and sqrt(fx * fx + fy * fy + dz * dz) or 0
    local h = hb.hist
    h[#h + 1] = {t = st.capT, u = k.u, gs = n3 > 1e-6 and GRAVITY * dz / n3 or 0}
    while #h > 2 and h[2].t <= st.capT - DEFICIT_WINDOW_S do table.remove(h, 1) end
    local span = h[#h].t - h[1].t
    if hb.t >= DEFICIT_HOLD_S and span >= 0.5 * DEFICIT_WINDOW_S and steady then
      local gs = 0
      for _, e in ipairs(h) do gs = gs + e.gs / #h end
      -- the tyres' deceleration: the speed's fall less gravity's pull uphill
      local measured = (h[1].u - h[#h].u) / span - gs
      local plan = max(-(st.aPlanPrev or 0), 0)
      local expected = min(plan, stopCap())
      -- During or after a fast recovery (st.capClaim, until a valid window
      -- confirms it) the claimed capability holds too: the ramp's target
      -- while it runs, then stopCap. A window under DEFICIT_RATIO of it that
      -- also fell short of the plan is a deficit (0.4.5 PF fix 8: 6.04 m/s^2
      -- raised stopCap to 7.46, the next window measured 5.67, under the
      -- radar's 0.8 x 7.46; the plan's 5.97 alone missed it).
      local claim = st.capClaim and (st.capFast and st.capClaim or stopCap()) or nil
      local refuted = claim and measured < DEFICIT_RATIO * claim and measured < plan
      if (expected > 0 and measured < DEFICIT_RATIO * expected) or refuted then
        st.deficitCap = min(st.deficitCap or math.huge, DEFICIT_KEEP * max(measured, 0))
        st.deficitClear, st.capFast, st.capProof, st.capClaim, st.capDemo = 0, nil, 0, nil, nil
        why = "deficit"
        if st.noAbs and st.nab then -- (q111) the stored share falls too (not from a damaged car)
          local share = C.noAbsLower(st.nab, st.deficitCap / emergency())
          if share and not st.frozen then PR.noAbsRecord(st.profile, share) end
        end
      elseif st.deficitCap then
        -- the proof of a deficit gone (control RECOVER_PROOF_S, summed over
        -- the hard brakes since the deficit): valid windows decelerating at
        -- DEFICIT_RATIO of the start value (stopCap without the deficit); a
        -- weaker one ends the proof and a running fast recovery (PF fix 8)
        local dc = st.deficitCap
        st.deficitCap = nil
        local start = stopCap()
        st.deficitCap = dc
        if measured >= DEFICIT_RATIO * start then
          st.capProof = (st.capProof or 0) + dt
          st.capDemo = min(st.capDemo or math.huge, measured)
        else
          st.capProof, st.capDemo, st.capFast = 0, nil, nil
        end
        if st.capProof >= C.RECOVER_PROOF_S and not st.capFast then
          -- (the target: the demonstrated deceleration's share, at most the start)
          st.capFast, st.capClaim = true, min(start, st.capDemo / DEFICIT_RATIO)
        end
      elseif claim and measured >= DEFICIT_RATIO * claim then
        st.capClaim = nil -- (the restored capability confirmed)
      end
    end
  else
    st.hardBrake = nil
  end
  if st.deficitCap and not why and st.capFast then
    -- the fast recovery once a hard braking met the plan (control RECOVER_FAST_S)
    local dc = st.deficitCap
    st.deficitCap = nil
    local start = stopCap()
    local target = min(start, st.capClaim or start)
    st.deficitCap = dc + start / C.RECOVER_FAST_S * dt
    if st.deficitCap >= target then
      -- (the claim stays until a later valid window confirms it, PF fix 8)
      st.deficitCap = target < start and target or nil
      st.capFast, st.capProof, st.capDemo = nil, nil, nil
    end
  elseif st.deficitCap and not why then
    st.deficitClear = (st.deficitClear or 0) + dt
    if st.deficitClear >= RECOVER_AFTER_S and st.bte >= RECOVER_BTE then
      local base = emergency()
      st.deficitCap = st.deficitCap + RECOVER_RATE * base * dt
      if st.deficitCap >= base then st.deficitCap = nil end
    end
  end
  -- (q111, q116) a car without ABS: its brakings raise its share, full ones under it lower it
  if st.noAbs and st.nab then
    local okD, dmg = pcall(function() return G("beamstate").damage end)
    dmg = okD and num(dmg) and dmg or 0
    local fx, fy, dz = vec("getDirectionVector")
    local n3 = fx and sqrt(fx * fx + fy * fy + dz * dz) or 0
    local was = st.nab.share or C.NOABS_STOP_SHARE
    local share = C.noAbsStep(st.nab, {dt = dt, u = k.speed, brk = brk, cut = cut == true,
      slip = atan2(C.lateralAt(k.w, k.r, st.geo.rear), max(k.u, 0)),
      gs = n3 > 1e-6 and GRAVITY * dz / n3 or 0, base = emergency(), cap = stopCap(),
      ok = ground ~= "" and (not st.nabGroundT or st.capT - st.nabGroundT >= C.DEFICIT_SETTLE_S),
      bad = st.frozen or dmg > (st.nabDmg or dmg)})
    st.nabDmg = dmg
    if share then
      if not st.frozen then PR.noAbsRecord(st.profile, share) end
      why = why or (share > was and "noabs_up" or "noabs_down")
    end
  end
  local now = stopCap()
  local ratio = now / emergency()
  if why or ratio < (1 - STOP_CAP_EVENT) * st.capRep then
    -- (a car without ABS: its lower start told once, 0.4.5 PF 2)
    local w = why or (st.noAbs and not st.noAbsSent and "no_abs") or "heat"
    if w == "no_abs" then st.noAbsSent = true end
    c.send("stop_cap", st.runId, {why = w, old = round2(before), new = round2(now), bte = round2(st.bte),
      share = st.noAbs and st.nab and st.nab.share and round2(st.nab.share) or nil})
    st.capRep = ratio
  elseif ratio > st.capRep then
    st.capRep = ratio
  end
  return now < before
end

-- One frame of the recovery (header): whether the car lifts this frame.
-- e: |line error| (m), latDemand / latLimit (m/s^2) as for probeOk, slide
-- the countersteer's weight (a slide ends the recovery: countersteer's).
-- Second result: whether it brakes too (RECOVER_BRAKE: an abort's or a
-- loss's recovery only).
local function recoverStep(dt, e, latDemand, latLimit, slide)
  local lrn = LRN()
  local n, kind, why
  if lrn and lrn.lastLoss then n, kind, why = lrn.lastLoss(st.runId) end
  -- a slide (its slip angle or the countersteer) keeps the slide's throttle
  -- (SLIDE_THROTTLE: a sudden lift worsens it); the abort, the line and
  -- understeer lift
  local fresh = n ~= nil and n ~= st.lossSeen and (kind == "probe_abort" or why == "line" or why == "yaw")
  st.lossSeen = n
  if st.mode ~= "drive" or not e or slide > 0 then
    st.recover, st.recHist = nil, nil
    return false, false
  end
  local h = st.recHist or {}
  st.recHist = h
  h[#h + 1] = {t = st.t, e = e}
  while #h > 2 and h[2].t <= st.t - RECOVER_GROW_S + 1e-9 do table.remove(h, 1) end
  local atLim = latLimit > 0 and latDemand >= RECOVER_DEMAND * latLimit
  -- the generic trigger only in a search bend (plan.probe of the last frame)
  local probing = st.plan ~= nil and st.plan.probe == 1
  local grows = atLim and h[1].t <= st.t - RECOVER_GROW_S + 1e-9 and h[#h].e - h[1].e >= RECOVER_LINE_GROW - 1e-9
  if grows then
    for _, x in ipairs(h) do
      if x.e <= RECOVER_LINE then grows = false end
    end
  end
  local rc = st.recover
  if fresh then
    st.recover = {t = 0, tLim = 0, brake = true} -- a new loss or abort starts it again
  elseif grows and probing and not rc then
    st.recover = {t = 0, tLim = 0, brake = false}
  elseif rc then
    -- RECOVER_S counts at the limit only: past the bend the lift holds until
    -- the line is back (a full throttle at a bend exit 0.4 m off the line
    -- started an understeer loss), at most RECOVER_MAX_S
    rc.t, rc.tLim = rc.t + dt, rc.tLim + (atLim and dt or 0)
    if rc.tLim >= RECOVER_S - 1e-9 or rc.t >= RECOVER_MAX_S - 1e-9 or (e < RECOVER_END_LINE and not atLim) then
      st.recover = nil
    end
  end
  return st.recover ~= nil, st.recover ~= nil and st.recover.brake
end

-- One frame of driving (or stopping): steering, pedals, traction control,
-- slip limiter, the arcade gate, then the four writes.
-- A profiling move's speed (fearless_vprofile; docs/v0.3.7-profiling-plan.md
-- 3.1): its target speed man.v (with its rate man.a) under the profile's stops,
-- or its pedals: man.brake > 0 brakes so hard, man.throttle opens so far while
-- the profile still allows more speed. -> vPlan, aPlan, pedals {thr, brk} or nil.
local function manTarget(man, vPlan, aPlan, v)
  if num(man.brake) and man.brake > 0 then return vPlan, aPlan, {thr = 0, brk = clamp(man.brake, 0, 1)} end
  if num(man.throttle) and man.throttle > 0 then
    if v < vPlan then return vPlan, aPlan, {thr = clamp(man.throttle, 0, 1), brk = 0} end
    return vPlan, aPlan, nil
  end
  if num(man.v) and man.v < vPlan then return max(man.v, 0), num(man.a) and man.a or 0, nil end
  return vPlan, aPlan, nil
end

-- The other cars (docs/v0.4-traffic-plan.md 10.2, 10.3, 10.12) ---------------------------
-- (one table: the main chunk is at LuaJIT's 200 locals)
local VEH = {
  measure = require("fearless/cost").measure,
  MAN = require("fearless/maneuver"),
  GD = require("fearless/guard"),
  CR = require("fearless/cross"),
  STYLE = require("fearless/style"),
  LM = require("fearless/lanemode"),
  LP = require("fearless/lanepick"),
  -- m: a lane build whose way in needs less is in its lane (st.laneEntry
  -- ends): line's entry.h counts the previous line's whole +-LANE_MIN_W / 2
  -- band, so a line on the lane's bound needs LANE_MIN_W / 2 (+ 0.15 m of tracking)
  ENTRY_DONE = LN.LANE_MIN_W / 2 + 0.15,
  CAP_MOVE = 2,        -- m: a lane speed cap's range moving less keeps the profile
  CAP_PAST = 5,        -- m: a slow cap lasts this far beyond the meeting point
  -- a moving meeting on a narrow road over a probed shoulder strip (0.4.2 9b
  -- B3, docs/v0.4.2-meet-plan.md 4.2, 8.1, 8.3: VEH.meetStep)
  MT = require("fearless/meet"),
  MEET_MOVE_V = 1,     -- m/s: an oncoming car slower than this is no moving meeting (B2's evader passes a standing one)
  MEET_HOLD = 1,       -- s: a moving meeting's record outlives lanemode's meeting missing this long (a new window)
  MEET_PROBE_S = 20,   -- m: the probed candidate's meeting stretch this much longer each end (meetProbe; 10 m
                       -- fell short of the stretch's drift once the mirrors widened the meeting, 0.4.2 play test)
  MEET_REPROBE = 2,    -- s: an accepted strip's line leaving it is probed again at most this often (meetAfterBuild)
  MEET_AHEAD_T = 4,    -- s: a line past the strip's far end ("ahead") is driven on while that end lies at least
  MEET_AHEAD_S = 30,   -- m: this long at the car's speed and this far ahead of it (meetAfterBuild)
  COMFORT_MOVE = 0.25, -- m/s: a smaller change of the comfort target keeps the profile (0.1 stepped the plan
                       -- less behind a car on a 4-6 % descent, but dirtied the profile at almost every 10 Hz
                       -- look and dropped the rebuild's and the departure's plan continuity: a lost pass)
  -- the comfort target's smoothing (0.4.2 9d: it moves ~1 m/s per m/s of the
  -- own speed, and its swings rebuilt the profile into throttle / brake flapping)
  COMFORT_RISE = 1,    -- m/s^2: the target rises at most this fast ...
  COMFORT_TAU = 1,     -- s: ... low-passed (a fall passes at once)
  -- (0.4.8 fix C) a comfort target that comes in more than COMFORT_ENTRY_DV m/s below the own speed (a
  -- new lead, or none before) is ramped down to at COMFORT_ENTRY_A m/s^2 from the car's speed until the
  -- car is within COMFORT_ENTRY_END m/s of it (VEH.comfortFilter, rebuildProfile)
  COMFORT_ENTRY_A = 4, COMFORT_ENTRY_DV = 1, COMFORT_ENTRY_END = 0.5,
  -- m/s: (round 2) only behind a lead at least this fast (a standing or stopping car keeps the flat target)
  COMFORT_ENTRY_VL = 3,
  -- m/s: the entry ramp's speed at the car stays this much under / over the car's (rebuildProfile)
  COMFORT_ENTRY_BAND = {1, 0.8},
  -- (0.4.8 fix F1) while the entry is on, its rate is at least COMFORT_ENTRY_NEED_K x the
  -- deceleration that brings the car to the lead's motion now (VEH.comfortNeed), at most the
  -- stopping capability (0.4.8 fix G1: no cutoff; obsHard ends it, the hard stop stays in the min)
  COMFORT_ENTRY_NEED_K = 1.2,
  -- the pass-ready gap (0.4.3, VEH.readyGap): its growth is how much slower
  -- than the lead the car falls back; the comfort target falls with guard's
  -- COMFORT_K of it (0.3 m/s^2, under COAST0's lift: the drop back a lift)
  READY_RATE = 1,      -- m/s: the pass-ready gap moves at most this fast ...
  READY_TAU = 2,       -- s: ... low-passed
  -- the lift's deceleration (fearless/control longitudinal aCoast), measured
  -- while both pedals are released on level ground
  COAST0 = 0.4,        -- m/s^2 before a measurement
  COAST_MIN = 0.2, COAST_MAX = 1.5,
  COAST_SETTLE = 0.3,  -- s: released this long before the measuring starts (the drive's lag)
  COAST_WIN = 0.5,     -- s: one measurement's span ...
  COAST_GAIN = 0.3,    -- ... and its weight in the running mean
  COAST_SPEED = 5,     -- m/s: slower, no measurement
  COAST_GRADE = 0.03,  -- |grade| over this: no measurement
  FF_TAU = 0.5,        -- s: the feed-forward's mean acceleration over this much travel ahead ...
  FF_NEAR = 1,         -- m/s: ... when it ends this close to the profile's speed cap
  FF_SMOOTH = 0.1,     -- s: the accelerating feed-forward's low-pass time constant
  FF_OVER = 1.1,       -- the smoothed feed-forward at most this much of the point one (the saw's low is 3/4 of its high)
  CLEAR = 2,           -- rounds (10 Hz) without a conflict release the guard's braking
  -- parked cars and the oncoming lane's reservation (10.4)
  PK = require("fearless/parked"),
  RS = require("fearless/reserve"),
  TR = require("fearless/traffic"),
  PARK_HIT_STEP = 0.5, -- m: parkHits places the own body this often along the path
  PARK_REACH_T = 6,    -- s: a parked car this far ahead (at the car's speed) is decided ...
  PARK_REACH_MIN = 60, -- m: ... at least this far (cons.LOCAL_REACH at most)
  NARROW_SPARE = 0.3,  -- m each side: a narrow road's own side narrower than the car + 2 this is no meeting room
  NARROW_HOLD = {oncoming = true, stopped = true}, -- the classes a narrow road's stop keeps waiting for
  NARROW_PARK_REACH = 40, -- m: a parked car facing us this near ahead is still waited for (VEH.narrowHolds, 69b)
  SQUEEZE_HARD_GAP = 0.1, -- m: a standoff's squeeze on the hard physical bound needs the car's width + this (69a)
  MEET_STOP_PAD = 3,   -- m: a narrow road's stop keeps minGap + this to the oncoming car's front (0.4.3 L2)
  STRIP_HYST = 0.5,    -- s: a narrow stop's strip release / re-make needs the opposite state this long (0.4.4 P1h)
  STANDOFF_S = 2.0,    -- s: both cars standing this long at a narrow stop is a standoff: squeeze past along the own
                       -- edge if the road's own room fits, else the back-off's call (0.4.10 39c) -- learnable (L2b)
  EDGE_CLEAN_M = 300,  -- m without a bad edge cell on its side end the edge guard's centre line (0.4.3 item 4b)
  BLOCK_PAD = 0.6,     -- m beyond the own half-width each side: the corridor a still car blocks (2 NARROW_SPARE)
  RAY_TOL = 0.05,      -- m: a sight ray hit this short of its target is blocked
  -- the overtake of a slower car ahead (10.5)
  PS = require("fearless/pass"),
  PW = require("fearless/power"), -- the full-throttle envelope (VEH.powerStep, VEH.passAccel; 0.4.3 5f)
  TN = require("fearless/tune"), -- the self-tuning params (self-tune (c))
  LV = require("fearless/level"), -- the driving level's parameters (q103)
  PN = require("fearless/passnet"), -- the pass value model (logged; it decides only with weights that say drive, VEH.passModel)
  POWER_LAT = 3, -- m/s^2: a sample needs less lateral acceleration (a bend's load takes from the drive)
  PASS_DRIFT = 2,      -- m: recheck the exit once a passed car is this far ahead of its prediction
  REC_BLOCK_T = 1,     -- s: a manoeuvre standing still behind its own parked car this long is given up (recBlocked)
  PASS_DIVIDER_T = 1,  -- s: a pass accepted while closing on the lead reaches the divider at least this far
                       -- ahead (at the car's speed), so a lead speeding up meanwhile is seen (PASS_DRIFT)
                       -- before the car is out (style.passDividerT in its place: the fearless style's
                       -- shorter wait leaves a later speeding up to the locked choice after the divider) ...
  PASS_DIVIDER_DV = 3, -- m/s: ... closing = faster than the lead by more than this (a following car's line
                       -- goes out at once; waiting would not move its divider ahead)
  PASS_GROUND_T = 0.15, -- s: a pass whose line was taken on a moved ground probe and whose own probe's verdict
                       -- is still out this near the divider (the front's time to it, evader DIV_ACC) is given
                       -- up "ground_late" (VEH.passGround; the decision allows evader BG_MARGIN more)
  PASS_MATCH_DV = 0.5, -- m/s: the way back (b) ends this close to the lead's speed behind it
  PASS_GAPNOW_T = 10,  -- s: (0.4.7 pass-047 6b, Codex C1) the return into the current gap is checked this far
  PASS_GAPNOW_DT = 0.1, -- s: ... in steps of this
  PASS_GAPNOW_MERGE_T = 1.3, -- s: (0.4.8 fix K G1) ... its rear gap timed to the merge: the time to get back over
                       -- the line (no lateral return rate at hand: a constant); before it no overlap and the gap
                       -- growing, from it passGap
  JUNCTION_R = 5,      -- m: path samples this near a window's main crossing carry its mark
  PASS_REPLAN_AGE = 0.2, -- s: a plan older than this at the acceptance is planned again from the car now
  PASS_AGE0 = 0.5,     -- s: a decision's age assumed before one was measured (the probe's pad; the first lead's
                       -- only: later leads use the running st.passAgeEst; 1.0 over-padded the simulated ~0.65-0.85 s
                       -- decisions and lengthened every committed pass) -- learnable (L2b)
  PASS_AGE_EST_MIN = 0.2, -- s: a decision age sample clamped to [MIN, MAX] before the running estimate (one stalled
  PASS_AGE_EST_MAX = 3,   -- decision must not pad every later lead's probe by its whole wait)
  PASS_AGE_W = 0.5,    -- the weight of a new measurement in the car's running decision age (st.passAgeEst) ...
  PASS_AGE_K = 1.25,   -- ... and the measured one's factor
  PASS_PAD_MAX = 30,   -- m: a probe's end padded at most this far for the decision's age
  PASS_SETTLE_T = 5,   -- s: a pass whose record ended waits this long for the body back in the lane
  PASS_SIGHT_GAP = 1,  -- s: a committed pass without a sight result this long counts it short
  PASS_SHORT_TOL = 2,  -- m: the end on the candidate's line this far beyond the probe's is accepted ...
  PASS_SHORT_MAX = 100, -- m: ... a later one pads the next probe by the shortfall (+ the tolerance), at most this
  PASS_SHORT_YOUNG_MAX = 25, -- m: (0.4.19 68b) the learned shortfall below the age pad cap, for the same shape
  PASS_LOG_REPEAT = 5, -- s: an unchanged skip is logged again this long after its last record
  PASS_LOG_REPEAT_SIGHT = 2, -- s: ... a "sight" skip (0.4.8 fix I: the sight, need and needSpawn of a long hold)
  PASS_NO_TOL = 0.2,   -- s: a pass decline this long before a car's stillFor began still counts (passFirst:
                       -- the observation's stillFor lags the vehicle clock by up to an observation)
  SAME_A = 2.5,        -- m/s^2: a standing same-way car is probed from v^2 / (2 SAME_A) + minGap + v (stuckWait +
                       -- 1) ahead (parkProbe, style.parkRange at most): before the lead stop's comfort braking
                       -- for it begins, the evasion round it is decided (0.4.3 (a): braking from 231 m at 37 m/s)
}

-- A pass's sight is long enough when it reaches the need less the scan's
-- move tolerance (reserve SIGHT_MOVE: a result stays valid that far, so a
-- clear scan reads a little under trackRange). A need beyond trackRange
-- is never enough (fearless/reserve needFits, the plan's bound as well: an
-- oncoming car can be out of the tracking's reach, 10.9); it counts from
-- the divider's crossing
-- (fearless/reserve sightNeed opts.commit: passStep checks until then).
-- 10.4's parked passes keep >= need.
-- The largest |k| (1/m) of the driving path from the car (pr) to max(PATH_K_MIN,
-- PATH_K_T * v) m ahead: the line's own curvature, without the steering's
-- correction (kCmd). Times v^2 it is the lateral demand the road asked
-- (fearless/learn's pathLat, 0.4.3 A1a). nil without a path. Second
-- value: that sample (nil at k 0).
VEH.PATH_K_MIN = 10
VEH.PATH_K_T = 0.5
function VEH.pathK(path, pr, v)
  local pts = path and path.pts
  if type(pts) ~= "table" or not pr or not num(pr.i) then return nil end
  local reach = pr.s + max(VEH.PATH_K_MIN, VEH.PATH_K_T * v)
  local best, at = 0, nil
  for j = max(1, pr.i), #pts do
    local p = pts[j]
    if j > pr.i and p.s > reach then break end
    if num(p.k) and abs(p.k) > best then best, at = abs(p.k), p end
  end
  return best, at
end

-- The driving path's signed curvature at the car (1/m, right-positive as
-- the yaw rate; nil without a path): pr's segment, interpolated by pr.s
-- (fearless/learn's lineK, 0.4.7: the loose bridge's and the slide credit's
-- bend follow the line itself, not |pathLat| ahead nor the yaw rate).
function VEH.lineK(path, pr)
  local pts = path and path.pts
  if type(pts) ~= "table" or not pr or not num(pr.i) then return nil end
  local a, b = pts[pr.i], pts[pr.i + 1]
  if type(a) ~= "table" or not num(a.k) then return nil end
  if type(b) == "table" and num(b.k) and num(a.s) and num(b.s) and b.s > a.s and num(pr.s) then
    return a.k + (b.k - a.k) * max(0, min(1, (pr.s - a.s) / (b.s - a.s)))
  end
  return a.k
end

-- The plan's max-k sample fields (0.4.4 P4: a phantom curve's node kink),
-- from k_path >= PATH_K_LOG on: k_ds its distance ahead of the rear axle
-- (m, 0.1), k_lo / k_hi the line's bounds there (m, right-positive, before
-- the anchor's widening; nil without bounds), k_dev its offset from the raw
-- route, k_held 1 where the anchor held it (else 0).
VEH.PATH_K_LOG = 0.01
function VEH.pathKLog(plan, kPath, p, pr)
  if not (num(kPath) and kPath >= VEH.PATH_K_LOG and p and pr and num(p.s) and num(pr.s)) then return end
  plan.k_ds = math.floor((p.s - pr.s) * 10 + 0.5) / 10
  plan.k_lo, plan.k_hi = num(p.blo) and round2(p.blo) or nil, num(p.bhi) and round2(p.bhi) or nil
  plan.k_dev = num(p.dev) and round2(p.dev) or nil
  plan.k_held = p.held and 1 or 0
end

-- 0.4.3 5f: or, with style.sightTrust, the sight a respawned car needs
-- (needSpawn, fearless/reserve sightOk: "trust"); returns "seen" | "trust"
-- | nil (the log's sight_by). opts.tol: the parked passes' 0. "trust" only on
-- a valid, recent traffic picture (fearless_vtraffic T.okT / readBad: its
-- age and fault go to sightOk's picAge / picBad, Codex 5e/5f #2).
-- Whether the traffic picture is valid and recent (fearless_vtraffic: the
-- last sample read whole and classified, T.readBad not set, T.okT at most
-- fearless/reserve PIC_AGE old): what "trust" and the pass before the
-- divider rely on (re-review of 5e/5f #2: a car dropped from the picture,
-- or getObjects gone mid-pass, left a stale picture read as a free road).
function VEH.picOk()
  local T = st.traffic
  return T ~= nil and not T.readBad and type(T.clock) == "number" and type(T.okT) == "number"
    and T.clock - T.okT <= VEH.RS.PIC_AGE
end

function VEH.passSightOk(sight, need, needSpawn, opts)
  local T = st.traffic
  local age = T and type(T.clock) == "number" and type(T.okT) == "number" and T.clock - T.okT or nil
  opts = type(opts) == "table" and opts or {}
  -- (q97, a pass the model released) the rules' own check first: the scaled one adds conditions
  if opts.plainFirst and opts.sightScale and opts.sightScale < 1 then
    local by = VEH.passSightOk(sight, need, needSpawn, {tol = opts.tol, margin = opts.margin, bold = opts.bold})
    if by then return by end
  end
  if opts.sightScale and opts.sightScale < 1 then
    -- Shortening the plain need must still leave sight past the hard minimum and the crossing.
    local b, m = opts.bold, num(opts.margin) and max(opts.margin, 0) or 0
    if not (num(sight) and type(b) == "table" and num(b.min) and sight >= b.min + m
      and num(opts.div) and sight > opts.div and not VEH.RS.sightRayBefore(st.sightS, sight, opts.div)) then return nil end
  end
  local o = {tol = opts.tol, margin = opts.margin, bold = opts.bold, sightScale = opts.sightScale,
    picAge = age, picBad = not T or T.readBad == true}
  return VEH.RS.sightOk(sight, need, needSpawn, VEH.style(), o)
end

-- The bold sight's conditions (fearless/reserve sightOk opts.bold, 0.4.5 PC 3)
-- for an overtake: no crossing car or bad track over the need (reserve oncFree, the
-- passed cars skipped; tracked oncoming cars are RS.check's and validate's, 0.4.7), the hard minimum and the divider's crossing (reserve
-- boldNeed, from the rear axle as the sight); nil without them. margin (m): a
-- start's, reserve SIGHT_HYST as the sight's (passSightStart): oncFree over
-- need + margin, so a car just beyond the need at the start does not end the
-- pass a round later when the need drifts over it (0.4.5 PC fix 3, Codex: a car
-- 0.25 m outside, 0.05 m inside 0.1 s on: bold -> nil); the committed rounds 0.
-- plan: the pass's (fearless/pass plan.standing, a standing lead: the floor at
-- style.boldSightSlackStill, reserve boldFloor; 0.4.6 B review).
function VEH.passBold(need, skip, hardMin, div, margin, plan)
  if not (num(need) and num(hardMin) and num(div)) then return nil end
  return {free = VEH.RS.oncFree(st.traffic, need + (num(margin) and max(margin, 0) or 0), skip, VEH.style()),
    min = hardMin,
    div = div,
    still = type(plan) == "table" and plan.standing == true}
end

-- The bold acceptance's log fields (pass start, sight_by "bold"): the floor
-- (needSpawn - style.boldSightSlack), the hard minimum, the divider's crossing.
function VEH.boldLog(f, by, needSpawn, bold, sightScale)
  if by ~= "bold" then return f end
  local k = sightScale or 1
  local floor0 = VEH.RS.boldFloor(needSpawn, VEH.style(), bold and bold.still)
  f.bold, f.floor = true, floor0 and VEH.n2(floor0 * k)
  f.hardMin, f.boldDiv = bold and VEH.n2(bold.min), bold and VEH.n2(bold.div)
  return f
end

-- The bold sight's failing condition on a pass held or refused "sight" (0.4.8
-- fix I, fearless/reserve boldWhy at the start's margin as passSightStart):
-- boldWhy = "free" | "pic" | "floor" | "hardMin" | "div" with floor, hardMin
-- and boldDiv as the bold start's; nothing when the bold sight is not
-- considered (no bold conditions: reserve boldWhy "off").
-- margin (m): SIGHT_HYST unless given (a committed round's 0).
function VEH.boldWhyLog(f, sight, needSpawn, bold, sightScale, margin)
  local T = st.traffic
  local age = T and type(T.clock) == "number" and type(T.okT) == "number" and T.clock - T.okT or nil
  local why, fl = VEH.RS.boldWhy(sight, needSpawn, VEH.style(), {margin = margin or VEH.RS.SIGHT_HYST, bold = bold,
    sightScale = sightScale, picAge = age, picBad = not T or T.readBad == true})
  if why == nil or why == "off" then return f end
  f.boldWhy, f.floor = why, VEH.n2(fl)
  f.hardMin, f.boldDiv = VEH.n2(bold.min), VEH.n2(bold.div)
  return f
end

-- An overtake's start (passRound's hold, passAccept): the committed rounds'
-- test (passSightOk on the same need from the commitment) with room for their
-- drift, fearless/reserve SIGHT_HYST: no start is given up the next round for
-- a sight already at the edge (0.4.5 PC 5). fearless/watch's verdict the same.
function VEH.passSightStart(sight, need, needSpawn, bold, sightScale, div, plainFirst)
  return VEH.passSightOk(sight, need, needSpawn, {margin = VEH.RS.SIGHT_HYST, bold = bold,
    sightScale = sightScale, div = div, plainFirst = plainFirst})
end

function VEH.timer()
  local hpt = G("HighPerfTimer")
  if type(hpt) ~= "function" then return nil end
  local ok, t = pcall(hpt)
  if ok and t then return t end
  return nil
end

function VEH.stopTimer(t)
  if not t then return 0 end
  local ok, ms = pcall(function() return t:stop() end)
  return ok and num(ms) and ms or 0
end

-- (q163) f = the level's boldness, signed: (L - 100) / 50 from 100 up (1 at 150 %), (L - 100) / 70 below (-1 at 30 %),
-- 0 at 100 % (so 100 % behaves exactly as before). Every q163 knob scales with it, both ways. The sight scale 1 - SIGHT_CUT f
-- applies above 100 % only (below it the q103 calm side's sightX is the scale). The bold floor's
-- share x (1 - SHARE_CUT f) and slack + SLACK_ADD f, the near side's strip - STRIP_CUT f / side - SIDE_CUT f / surplus -
-- SURPLUS_CUT f, the model's hold PM_HOLD_S - HOLD_CUT f. Not the following distance, the head-on floors (the bold
-- view time, the divider), the drift or the unknown ground.
VEH.Q163 = {SIGHT_CUT = 0.25, SHARE_CUT = 0.3, SLACK_ADD = 60, STRIP_CUT = 0.3, SIDE_CUT = 0.1, SURPLUS_CUT = 3,
  HOLD_CUT = 3}
function VEH.levelF()
  local L = st.level
  if not num(L) then return 0 end
  local d = L - VEH.LV.DEFAULT
  return max(min(d / (d > 0 and 50 or 70), 1), -1)
end

-- The style off 100 % (q163): the base one with the bold floor moved (a copy, cached by the base and f).
function VEH.levelStyle(base, f)
  local c = st.lvSty
  if not (c and c.base == base and c.f == f) then
    local s = {}
    for k, v in pairs(base) do s[k] = v end
    local K = VEH.Q163
    if num(base.boldSightSlack) then s.boldSightSlack = base.boldSightSlack + K.SLACK_ADD * f end
    local share = num(base.boldSightShare) and base.boldSightShare or VEH.RS.BOLD_SHARE
    s.boldSightShare = share * (1 - K.SHARE_CUT * f)
    c = {base = base, f = f, s = s}
    st.lvSty = c
  end
  return c.s
end

function VEH.style()
  local s = st.traffic and st.traffic.style or VEH.STYLE.fearless
  local f = VEH.levelF()
  return f ~= 0 and VEH.levelStyle(s, f) or s
end

-- The wanted time gap (s, q117) behind the lead now: st.followT, a value for this lead only (leadStep drops it
-- when the lead changes), else the style's; fearless/guard followGap clamps it. A style without followT (nil)
-- keeps the old gap (headway, followSlack, the lead braking at leadDecelMax).
VEH.CLOSE_PASS_T, VEH.CLOSE_PASS_G, VEH.CLOSE_PASS_VL = 0.8, 4, 3 -- s, m, m/s: what "close behind a moving lead" is (ctx.close)
-- plain: the stop point's value (leadStop's reserve), without the calm side's headway.
function VEH.followT(style, plain)
  local ft = num(st.followT) and st.followT or style and style.followT
  local lv = ft and not plain and VEH.calmLv()
  return lv and max(ft, lv.headway) or ft
end

-- (q103 phase 3) The calm side (level < 100): the level's numbers while the drive is not a pass (a live pass keeps the
-- 100 % numbers), else nil. Passes below 100 % are phase B. An ordinary drive only, as VEH.calmOf: no pass profile
-- (g.race; g defaults to the plan's), profiling move or active evasion either.
function VEH.calmLv(g)
  local L = st.level
  g = g or st.profG
  if not (num(L) and L < VEH.LV.DEFAULT) or st.pass and not st.pass.done then return nil end
  if g and g.race or st.man or active() then return nil end
  return VEH.LV.of(L)
end

-- (q162) The level's permanent bend grip share above 100 % (1.03 at 110 ... 1.15 at 150), else 1: the bend speed's lateral
-- limit only (rebuildProfile's latU; the friction ellipse, braking, passes and headway read none of it). The calm side's
-- own conditions apply (an ordinary drive: no pass profile, profiling move, live pass or evasion), so the calm path
-- itself (VEH.calmLv, below 100 %) stays off.
function VEH.hiGrip(g)
  local L = st.level
  if not (num(L) and L > VEH.LV.DEFAULT) or st.pass and not st.pass.done then return 1 end
  g = g or st.profG
  if g and g.race or st.man or active() then return 1 end
  return VEH.LV.of(L).gripShare or 1
end

-- The style with the level's headway (a copy of the base one, cached): the comfort gap v * headway and the wanted
-- time gap are at least the level's. fearless/guard followGap allows the time gap up to FOLLOW_T_MAX.
function VEH.calmStyle(style, lv)
  local c = st.calmSty
  if not (c and c.base == style and c.hw == lv.headway) then
    local s = {}
    for k, v in pairs(style) do s[k] = v end
    s.headway = max(style.headway or 0.5, lv.headway)
    if num(style.followT) then s.followT = max(style.followT, lv.headway) end
    c = {base = style, hw = lv.headway, s = s}
    st.calmSty = c
  end
  return c.s
end

-- The road pace now (m/s, fearless/level roadPace): the buffer's samples of the last PACE_WINDOW s (older ones expire
-- here, with or without a new sample). The window carries no speed limit yet, so the traffic's median or 80 km/h.
function VEH.roadPace()
  return VEH.LV.roadPace(st.paceBuf, nil, st.t)
end

-- A change of the calm ceiling (m/s) that rebuilds the plan.
VEH.PACE_DIRTY = 0.5

-- The road pace's sampling, once a second from the car's step (not from the profile build, which a ceiling change
-- would never trigger): the median speed of the moving tracked cars into the buffer, and the plan marked dirty when
-- the ceiling it was built with has moved by more than VEH.PACE_DIRTY (a slow car's pace leaving or arriving).
function VEH.paceStep()
  local L = st.level
  if not (num(L) and L < VEH.LV.DEFAULT) or num(st.paceT) and st.t - st.paceT < 1 then return end
  st.paceT = st.t
  local buf = st.paceBuf
  if not buf then buf = {}; st.paceBuf = buf end
  local vs = {}
  for _, tr in pairs(st.traffic and st.traffic.tracks or {}) do
    if num(tr.speed) and tr.speed >= VEH.LV.PACE_MOVING and tr.class ~= "parked" and not tr.vUnk then
      vs[#vs + 1] = tr.speed
    end
  end
  local m = VEH.LV.median(vs)
  if m then VEH.LV.paceAdd(buf, st.t, m) end
  local c = VEH.LV.ceilingSpeed(L, VEH.roadPace())
  if c and num(st.paceCeil) and abs(c - st.paceCeil) > VEH.PACE_DIRTY then st.profDirty = true end
end

-- What rebuildProfile applies on the calm side: the level's grip and acceleration shares and the speed ceiling, for an
-- ordinary drive only (no pass profile, profiling move or evasion); nil at 100 % and above.
function VEH.calmOf(g)
  local lv = VEH.calmLv(g)
  if not lv then return nil end
  local vCeil = VEH.LV.ceilingSpeed(lv.level, VEH.roadPace())
  st.paceCeil = vCeil -- (the ceiling the plan is built with: VEH.paceStep marks it dirty when the pace moves it)
  return {gripShare = lv.gripShare, accelShare = lv.accelShare, vCeil = vCeil}
end

-- (q122) The run. While a pass of this moving lead is wanted (VEH.passWanted: the gain is there, the pass itself waits
-- for the sight, the oncoming lane or a junction), the comfort target and its entry ramp do not slow the car: it
-- keeps its speed until the last braking point, gap - follow gap <= dv^2 / (2 a) + max(RUN_PAD, tRun dv), a the real
-- braking here (stopCap). From there today's comfort braking, at the rate the room needs (the entry opens at once:
-- VEH.runFreed), or RUN_WALL_T s of travel before leadStop's wall, which stays as it is. tRun is one value per approach (the lead's id and generation, st.run;
-- style.runT, at least RUN_T_MIN), logged in the pass's dec row (VEH.passDecision) with the surplus speed. Returns
-- true while the run holds the speed.
VEH.RUN_NEW_T = 1.5 -- s: a lead this new has no decision yet
VEH.RUN_DV_MIN = 3 -- m/s: a closing speed under it is following, not a run
VEH.RUN_T_MIN, VEH.RUN_PAD, VEH.RUN_WALL_T = 0.4, 6, 1 -- s, m, s: the least tRun, the least room before the point, and the
-- time of travel left before leadStop's wall (it is the more cautious bound at high speed: the run ends before it binds)
function VEH.runHold(id, tr, v, vL, gap, a, style, wall)
  -- (lane driving on a one-way road has no pass: its lane choice gets the car by while it is not stuck. PC log 7.12.
  -- 21:48: full throttle to 190 km/h, then brakes for cars 200-350 m ahead, the next lane open before them)
  local lp = VEH.lanePickOn()
  -- (q126) nor before the pass decision has looked at this lead: coming back from a pass, or the lead just seen
  -- (PC log 7.12. 22:27: past a platoon at 41 m/s, then brakes to 35 for a car 230 m on that the next decision passed)
  local gapPass = st.pass and st.pass.plan and st.pass.plan.gap
  local seen = not gapPass and st.passWant ~= id
    and (not (st.lead and st.lead.id == id) or num(st.leadT) and st.t - st.leadT < VEH.RUN_NEW_T)
  if not (lp and not lp.stuck or st.passWant == id and VEH.passWanted() or seen
    or st.pass and not gapPass) then
    if st.run and st.run.on then st.run.freed = true end -- (the lane closed, the pass is off: brake by the ramp)
    return false
  end
  if not (num(gap) and num(vL) and num(a)) then return false end
  local gen = tr and tr.gen
  local r = st.run
  if not (r and r.id == id and r.gen == gen) then
    r = {id = id, gen = gen, t = max(VEH.RUN_T_MIN, num(style.runT) and style.runT or 1)}
    st.run = r
  end
  -- (q164) latched: a run that was freed for this lead (id, generation) does not arm again while the pass stays wanted and
  -- blocked (hold true, brake, closing speed down, hold true: throttle and brake took turns every 1-3 frames; PC log 13.12.)
  if r.freed then return false end
  local dv, ft = v - vL, VEH.followT(style)
  if not num(ft) then return false end -- a style on the old following gap (the OLD_GAP scenes) has no run
  local keep = VEH.GD.followGap(v, ft)
  local hold = dv >= VEH.RUN_DV_MIN and VEH.leadBraking(id) < VEH.GD.LEAD_BRAKE_A
    and gap - keep > dv * dv / (2 * max(a, VEH.GD.MIN_A)) + max(VEH.RUN_PAD, r.t * dv)
    and not (num(wall) and wall < v * VEH.RUN_WALL_T)
  if hold then r.on = true elseif r.on then r.freed = true end
  return hold
end

-- Whether the run of this lead has ended (the last braking point reached, or its pass no longer wanted): the
-- comfort entry then opens whatever the gap, so the braking is the ramp at the needed rate, not a flat step.
function VEH.runFreed(id, tr)
  local r = st.run
  return r ~= nil and r.freed == true and r.id == id and r.gen == (tr and tr.gen)
end

-- At each new observation: the car ahead's stopping point for the profile
-- (st.leadStopS, a move beyond OBSTACLE_MOVE rebuilds it), the comfort
-- target (st.comfortV) and the "lead" log when the car ahead changes.
function VEH.leadStep(c, k, pr)
  local GD, timer, style = VEH.GD, VEH.timer(), VEH.style()
  -- (q103 phase 3) the calm side's headway: the comfort target's only. leadStop's stop point (ego.followT, the guard's
  -- reserve) keeps the style's own time gap, as at 100 % (the base style, VEH.followT plain)
  local base, lvc = style, VEH.calmLv()
  if lvc then style = VEH.calmStyle(style, lvc) end
  local v = max(k.u, 0)
  local ego, skip, hold = {s = pr.s, v = v, dims = st.dims, hint = pr.i, stopA = stopCap()}, VEH.parkSkip(),
    VEH.leadHoldIds(c)
  -- (q116, q117) a moving lead brakes about as hard as the own car can here (guard leadDecel; without ABS its
  -- share; the heat and a measured deficit are the own car's alone, a descent both cars'), and is followed at
  -- VEH.followT. A live pass and a gap pass's ease keep the plan's lead model (VEH.wishLead).
  local fT = VEH.followT(style)
  if st.gapEase or (st.pass and not st.pass.done) then fT = nil end
  if fT then
    local a = emergency()
    ego.followT = VEH.followT(base, true)
    ego.leadA = a * (st.noAbs and (st.nab and st.nab.share or C.NOABS_STOP_SHARE) or 1)
      + VEH.comfortStop(pr, pr.s + v * v / (2 * a)) - stopCap()
  end
  -- (0.4.5 PD) a live gap pass: the gap's front car is the lead whatever
  -- the line's offset past it (the plan's, the drive's and the committed
  -- checks' one lead model: fearless/pass plan.gap)
  hold = VEH.gapHold(hold, st.pass and st.pass.plan)
  skip, hold = VEH.laneLeads(v, skip, hold)
  local stopS, id, vL, gap, hGap, D, hardF = GD.leadStop(st.traffic, st.path, ego, base, skip, hold)
  -- (Codex review B of 0.4.4, P1k item 3) a parked car is the parked logic's:
  -- one its swept-body test passes (VEH.parkHits false) is no lead to stop
  -- or hold for (a 5 degree skewed car stopped at a 0.49 m body gap, a
  -- followed straight one kept its stop at 1.2 m)
  for _ = 1, 3 do
    local tr = id ~= nil and st.traffic.tracks[id]
    if not (tr and tr.class == "parked" and not VEH.parkHits(st.path, pr.s, {id})) then break end
    local sk = {}
    for k2, v2 in pairs(skip or {}) do sk[k2] = v2 end
    sk[id], skip = true, sk
    stopS, id, vL, gap, hGap, D, hardF = GD.leadStop(st.traffic, st.path, ego, base, skip, hold)
  end
  VEH.leadHoldStep(c, id, hGap, style)
  local leadS = stopS
  -- (0.4.5 PD) a live gap pass's front car (fearless/pass plan.gap), moving:
  -- no fixed wall at its stopping point; the profile carries prof.lead,
  -- its stop by its motion and its follow target (fearless/guard
  -- egoTrack), the plan's model: the guard and the committed checks see
  -- the track the plan accepted. The comfort target still caps the drive.
  local gl = VEH.gapLead(pr, id, stopS, vL, gap, style, v)
  if gl then stopS = nil end
  st.gapLead = gl
  if st.prof then st.prof.lead = gl end
  -- (0.4.5 PD review 2) a gap front braking or standing while the gap pass
  -- is live or just after it: its stop with the room the own car has
  -- (VEH.gapRoom), no comfort target for it (the passed car follows behind)
  local rS = VEH.gapRoom(pr, id, leadS, v)
  if rS then stopS = rS end
  if (rS ~= nil) ~= (st.gapRoomOn == true) then st.profDirty = true end
  st.gapRoomOn = rS ~= nil
  -- a narrow two-way road an oncoming car cannot be met on (10.4 decision 7)
  local nsOld = st.narrowStop
  local nS = VEH.narrowStop(pr, v)
  VEH.narrowStopLog(c, nsOld, st.narrowStop)
  VEH.meetSampleStep(c, k, pr)
  if nS and (not stopS or nS < stopS) then stopS = nS end
  if st.narrowStop then st.narrowStop.bind = nS ~= nil and stopS == nS end
  -- a parked car refused (its retry pending) behind a moving lead
  local pS, pGap = VEH.parkStop(pr)
  if pS and (not stopS or pS < stopS) then stopS = pS end
  local old = st.leadStopS
  if (stopS == nil) ~= (old == nil) or (stopS and abs(stopS - old) > OBSTACLE_MOVE) then
    st.leadStopS, st.profDirty = stopS, true
  end
  local cv, gN = nil, nil
  local cs = leadS and VEH.comfortStop(pr, leadS)
  if leadS and not rS then cv, gN = GD.comfort(gap, v, vL, cs, style, nil, D, fT, hardF, VEH.comfortHeld(id)) end
  -- a wanted pass whose line out does not fit from the comfort gap: further back
  local gR = leadS and not rS and VEH.readyGap(c, id, v, vL, gN)
  if gR then cv, gN = GD.comfort(gap, v, vL, cs, style, gR, D, fT, hardF, VEH.comfortHeld(id)) end
  -- (0.4.7 pass-047 5, 2) a live gap pass's front car: the slot's follow
  -- target (fearless/guard slotV, the plan's), not the comfort gap's
  -- (the ease after it, VEH.gapEase: GAP_EASE_DV under its speed at least
  -- the comfort target, never over the slot's)
  if gl and gl.slot and leadS and not rS then
    local sv = GD.slotV(gap, v, vL, gl.slot, VEH.leadBraking(id))
    local E = st.gapEase
    local dv = gl.ease and E and min(VEH.GAP_EASE_DV, VEH.GAP_EASE_RATE * (st.t - E.t)) or 0
    if gl.ease then
      cv = min(sv, max(cv or 0, vL - dv))
      -- (0.4.7 int M4) dropping no faster than the slot's braking (slot.a,
      -- GAP_BRAKE) from the last target (E.cv: at the done the slot's): the
      -- done at 8 m/s over the front car's speed stepped the target from the
      -- slot's 21.1 to its 15.7 m/s, -8.9 m/s^2 (the 60 m X-M1 queue)
      if num(E.cv) and num(E.cvT) and num(gl.slot.a) then
        cv = min(sv, max(cv, E.cv - gl.slot.a * max(0, st.t - E.cvT)))
      end
      E.cv, E.cvT = cv, st.t
    else
      cv = sv
    end
  end
  -- (0.4.8 fix C round 2) the comfort entry only behind a moving lead whose
  -- speed is known (not a parked car's target), opened from beyond g*
  local trL = id ~= nil and st.traffic.tracks[id]
  -- (0.4.8 fix F1) a running entry goes on behind a lead slowing under the
  -- floor while its speed is known (known; the hard stop and VEH.comfortNeed
  -- bound it): ended there, the flat target 12 m/s under the car stepped to
  -- brake 0.9 where 3.7 m/s^2 was needed (a lead braking to a stop)
  local known = cv ~= nil and num(vL) and not (trL and trL.vUnk) or false
  local moving = known and vL >= VEH.COMFORT_ENTRY_VL
  -- (q122) the run: a wanted pass of this moving lead keeps the speed, no comfort target until the last braking point
  if cv and moving and VEH.runHold(id, trL, v, vL, gap, cs, style, leadS and leadS - pr.s - v * v / (2 * max(cs, 0.1))) then
    cv = nil
  end
  local cvP = pS and GD.comfort(pGap, v, 0, VEH.comfortStop(pr, pS), style) or nil
  if cvP and (not cv or cvP < cv) then cv, moving, known = cvP, false, false end
  -- (0.4.8 fix F1) the lead's motion now for the entry's rate: the gap, its
  -- speed and braking (fearless/traffic tr.accel), the follow gap at its
  -- speed (guard comfort's g*) and the standing gap
  local rel = known and num(gap) and {gap = gap, vL = vL, aL = VEH.leadBraking(id),
    gT = select(2, GD.comfort(nil, vL, vL, cs, style, nil, D, fT, hardF)), g0 = style and style.minGap or 4} or nil
  cv = VEH.comfortFilter(cv, id, v, gl ~= nil, moving, moving and num(gap) and num(gN)
    and (gap > gN or VEH.runFreed(id, trL)), rel, known)
  local oc = st.comfortV
  if (cv == nil) ~= (oc == nil) or (cv and abs(cv - oc) > VEH.COMFORT_MOVE) then
    st.comfortV, st.profDirty = cv, true
  end
  local lead = st.lead
  if (lead and lead.id) ~= id then
    if lead then
      c.send("lead", st.runId, {phase = "gone", id = lead.id})
      VEH.knobLead(c, "gone", lead.id, v)
    end
    st.followT = nil
    if id then
      st.leadT = st.t
      c.send("lead", st.runId, {phase = "new", id = id, gap = round2(gap), vl = round2(vL),
        follow_t = VEH.n2(VEH.followT(style))})
      VEH.knobLead(c, "new", id, v)
    end
  end
  if id then VEH.knobLead(c, "step", id, v) end
  st.lead = id and {id = id, gap = gap, vL = vL} or nil
  VEH.encSample(id, gap, v, vL)
  VEH.passDecisionLead(c, id)
  st.vehDue, st.vehMs = true, VEH.stopTimer(timer)
end

-- (0.4.4 P7) The followed car's hold (st.leadHold = {[track id] = {far, out}}):
-- a car leadStep followed stays a lead (fearless/guard leadStop's hold)
-- whatever the planned line's sideways offset past it, so a line that merely
-- drifted (full mode's CENTRE floor, the re-anchoring) never drops it and
-- the car never squeezes past a followed car without a plan (P3d: past the
-- stopped car of test_vown_traffic with ~0.5 m on the oncoming side, no
-- oncoming check, no sight, no reservation). Released only (a) by a plan that
-- owns the move past it: a committed pass or an evade record (leadStop's
-- skip, VEH.parkSkip) or a lane meeting's accepted strip for it
-- (VEH.meetStripKeep), or (b) once the line's clearance past it is
-- GD.LEAD_FREE_GAP (another lane: a lane change, a parked car on a wide road)
-- for LEAD_FREE_T s. A hold ends when the car is no lead by the other tests
-- (behind, gone, another level). Log "lead": phase "hold" (first kept beyond
-- the corridor, gap = the clearance), "free" (released by b), "meet" (by a).
VEH.LEAD_FREE_T = 1.0

-- The held ids for leadStop ({[id] = true}) or nil; releases the holds whose
-- clearance has been free LEAD_FREE_T s or whose meeting strip owns the car.
function VEH.leadHoldIds(c)
  local H = st.leadHold
  if not H then return nil end
  local out = nil
  -- (a live gap pass's front car stays held: VEH.gapHold, 0.4.5 PD)
  local gh = VEH.gapHold(nil, st.pass and st.pass.plan)
  for id, h in pairs(H) do
    if h.far and st.t - h.far >= VEH.LEAD_FREE_T and not (gh and gh[id]) then
      H[id] = nil
      c.send("lead", st.runId, {phase = "free", id = id, gap = round2(h.gap)})
    elseif VEH.meetStripKeep({id = id}) then
      H[id] = nil
      c.send("lead", st.runId, {phase = "meet", id = id})
    else
      out = out or {}
      out[id] = true
    end
  end
  if not out then st.leadHold = nil end
  return out
end

-- Whether the driving path's body is over the divider (fearless/reserve
-- interval) anywhere beside the held car id (its length plus the own body's).
function VEH.leadHoldOver(id)
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  local path, d = st.path, st.dims
  if not (tr and path and path.pts and d and num(tr.x) and num(tr.y)) then return true end
  local q = P.project(path, tr.x, tr.y, nil, tr.z)
  local half = (num(tr.len) and tr.len or 4.5) / 2
  return VEH.RS.interval(path, {halfWidth = d.halfWidth}, {rhd = st.rhd == true, from = q.s - half - d.front,
    to = q.s + half + (d.rear or 1)}) ~= nil
end

-- After leadStop: the holds' clearances (gaps: leadStop's holdGap), a hold
-- ended for a car no longer a lead, the chosen lead (id) held.
function VEH.leadHoldStep(c, id, gaps, style)
  local H, out = st.leadHold, nil
  local side = style.sideGap or 0.5
  for hid, h in pairs(H or {}) do
    local g = gaps and gaps[hid]
    if g then
      h.gap = g
      -- (P1k item 3) free also once passing it keeps the own body on its own
      -- side of the divider with sideGap (a car moved to the next lane of
      -- the own direction at 1.1 m stayed held)
      local free = g >= VEH.GD.LEAD_FREE_GAP or (g >= side and not VEH.leadHoldOver(hid))
      if free then h.far = h.far or st.t else h.far = nil end
      if g >= side and not h.out then
        h.out = true
        c.send("lead", st.runId, {phase = "hold", id = hid, gap = round2(g)})
      end
      out = out or {}
      out[hid] = h
    end
  end
  if id ~= nil then
    out = out or {}
    out[id] = out[id] or {}
  end
  st.leadHold = out
end

-- The stopping capability (m/s^2) the comfort gap is sized with (fearless/
-- guard comfort): stopCap less the steepest downhill pull on the path from
-- the car (pr) to the stopping point stopS. The profile's ramp down to the
-- car ahead's stopping point brakes with stopCap + g grade (fearless/speed
-- brakeAt): sized with the level capability the comfort gap fell inside
-- that ramp on a descent, the car rode the hard stop's ramp instead of the
-- comfort target and the pedals swapped throttle <-> brake 12 times in 5 s
-- (0.4.2 play test, log 223149 ~285 s: grade -13 %, stopA 8.2 -> 6.9,
-- g* 18.8 -> 22.3 m at 17.5 m/s, the gap 20.5 .. 22 m). A climb keeps the
-- level capability (the comfort gap never shrinks).
function VEH.comfortStop(pr, stopS)
  local a = stopCap()
  local path = st.path
  local pts = path and path.pts
  if not (pts and pr and num(stopS)) then return a end
  local lo = 0
  for i = max(num(pr.i) and pr.i or 1, 1), path.n or #pts do
    local p = pts[i]
    if num(p.grade) and p.grade < lo then lo = p.grade end
    if p.s > stopS then break end
  end
  return max(a + GRAVITY * lo, STOP_CAP_MIN)
end

-- The pass-ready gap (0.4.3; m, or nil) behind the lead id at v (vL the
-- lead's speed, gN the comfort gap): set (st.ready) once the evader refuses
-- the lead's wanted pass (st.passPlan) because its line out does not fit
-- from the gap ("speed", on a retry "late": cons.validate's braking
-- envelope, the line from that close too sharp at v), not for the oncoming
-- lane, sight, divider or the moving footprints. The gap the line needs:
-- style.minGap + line's laneEntryLength of a lane's shift at max(v, vL) (the
-- catch-up to the plan's sIn left out: the line fits from the lead's rear).
-- It holds until the pass starts, another lead, or the pass is no longer
-- wanted (VEH.readyOff). The gap returned (st.readyF) moves to it, and back
-- to gN, low-passed with READY_TAU at most READY_RATE fast (the drop back a lift).
function VEH.readyGap(c, id, v, vL, gN)
  local want, f = st.ready, st.readyF
  if want and (want.id ~= id or st.pass) then want, st.ready = nil, nil end
  if not want and id and not st.pass then
    local plan, ev = st.passPlan, st.ev
    local rr = plan and plan.id == id and ev and ev.retries and ev.retries[VEH.PS.id(id)]
    if rr and (rr.reason == "speed" or rr.reason == "late") then
      want = {id = id, h = 2 * (num(plan.laneHalf) and plan.laneHalf or VEH.PS.LANE_MIN)}
      st.ready = want
    end
  end
  if f and f.id ~= id then f, st.readyF = nil, nil end
  if not (want or f) or not num(gN) then
    st.readyF = nil
    return nil
  end
  local target = gN
  if want then
    target = max(gN, (VEH.style().minGap or 4) + LN.laneEntryLength(want.h, max(v, vL or 0)))
    if not want.logged then
      want.logged = true
      VEH.passLog(c, {phase = "ready", id = id, g = VEH.n2(target), gap0 = VEH.n2(gN), v = VEH.n2(v), vL = VEH.n2(vL)})
    end
  end
  if not f then f = {id = id, g = gN, t = st.t} end
  local dt = num(f.t) and max(st.t - f.t, 0) or 0
  local step = VEH.READY_RATE * dt
  f.g = f.g + max(-step, min(step, (target - f.g) * min(1, dt / VEH.READY_TAU)))
  f.t = st.t
  if not want and f.g <= gN + 0.05 then
    st.readyF = nil
    return nil
  end
  st.readyF = f
  return max(f.g, gN)
end

-- No pass-ready gap wanted any more (the pass started or is not wanted):
-- VEH.readyGap's gap falls back to the comfort gap.
function VEH.readyOff() st.ready = nil end

-- (q164) Whether the comfort target of this lead is on now (the last step's was not nil): guard comfort's nil gate is wider then.
function VEH.comfortHeld(id)
  return id ~= nil and st.comfortV ~= nil and st.comfortId == id or nil
end

-- The comfort target cv smoothed (st.comfortF) at an observation: a fall
-- passes at once (a lower comfort speed is the safe side), a rise is
-- low-passed with COMFORT_TAU and at most COMFORT_RISE fast. A new target
-- (none before, or the profile's dropped) passes at once. The car ahead's
-- hard stop (st.leadStopS) is not smoothed.
-- (0.4.8 fix C) A target that comes in below the own speed v by more than
-- COMFORT_ENTRY_DV, with no comfort target before or for another lead id,
-- opens the entry (st.comfortIn = {a, id}; not for a gap pass's front car,
-- gapLead: its slot target is the plan's): rebuildProfile then gives the
-- profile a static ramp from the car's speed down to the target at
-- COMFORT_ENTRY_A (fearless/speed ramp), not the target as the whole
-- profile's vMax, until the car is down to it (or the target goes). guard comfort's g* is sized on the own speed now,
-- so a slow lead first seen 226 m ahead at 52 m/s gave ~22 m/s at once as
-- the flat cap: brake 1.0 for 2 s where ~4 m/s^2 was needed (log 231239,
-- 23:15:12). The hard stop (leadStopS) keeps the following bound meanwhile.
-- (round 2) Only behind a moving lead (moving: at least COMFORT_ENTRY_VL,
-- its speed known), opened from beyond the comfort gap g* (far), ended
-- when the lead slows under it (and by rebuildProfile when the hard stop
-- no longer fits, obsHard): it never weakens a hard stop.
-- (0.4.8 fix F) rel (leadStep: the lead's gap, speed vL, braking aL, follow
-- gap gT at its speed, standing gap g0): F1, while the entry is on its rate
-- is at least COMFORT_ENTRY_NEED_K x VEH.comfortNeed (re-based where its
-- ramp is now), at most stopCap() (0.4.8 fix G1: the old end at 0.7 x
-- stopCap stepped to the flat target, full pedal and 9.82 m/s^2 behind a
-- lead braking at 4 m/s^2, Codex; obsHard still ends it): a lead braking at 2 m/s^2 one
-- second into the 226 m entry drew its stop in under the 4 m/s^2 ramp
-- until the hard stop no longer fitted, a full-brake step 1.62 m short
-- (Codex). F2, an entry whose id is not the lead's or whose track is a new
-- car (generation) ends before the opening checks: a new lead inside its
-- g* inherited the old lead's ramp. known (default moving): the lead's
-- speed is known; a running entry needs only that, opening one moving.
function VEH.comfortFilter(cv, id, v, gapLead, moving, far, rel, known)
  local f, t = st.comfortF, st.comfortT
  st.comfortT = st.t
  if not (cv == nil or f == nil or st.comfortV == nil or not num(t) or cv <= f) then
    local dt = max(st.t - t, 0)
    cv = f + min((cv - f) * min(1, dt / VEH.COMFORT_TAU), VEH.COMFORT_RISE * dt)
  elseif cv == nil and id ~= nil and f ~= nil and st.comfortV ~= nil and st.comfortId == id and num(t) and num(v) and f < v then
    -- (q164) a target ending (nil: free speed) behind the same lead is the top of a rise too: it climbs to the speed at
    -- COMFORT_RISE, then ends; the step from 8 m/s under the speed to full throttle was the pedals' pumping
    cv = f + VEH.COMFORT_RISE * max(st.t - t, 0)
    if cv >= v then cv = nil end
  end
  st.comfortF = cv
  -- the entry, judged on the smoothed target (the one the profile gets)
  local e = st.comfortIn
  local tr = id ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  local gen = tr and tr.gen or nil
  if e and (e.id ~= id or e.gen ~= gen) then e = nil end
  if known == nil then known = moving end
  if cv == nil or gapLead or not known or (not e and not moving) or not num(v)
    or v <= cv + VEH.COMFORT_ENTRY_END then
    e = nil
  elseif moving and far and not e
    and (st.comfortV == nil or st.comfortId ~= id or st.comfortGen ~= gen or not st.comfortMoving)
    and cv < v - VEH.COMFORT_ENTRY_DV then
    e = {a = VEH.COMFORT_ENTRY_A, id = id, gen = gen, band = VEH.COMFORT_ENTRY_BAND}
  end
  if e and rel then
    local need = VEH.comfortNeed(v, rel)
    local a = min(max(VEH.COMFORT_ENTRY_A, VEH.COMFORT_ENTRY_NEED_K * need), max(stopCap(), VEH.COMFORT_ENTRY_A))
    if abs(a - e.a) > 0.05 then
      if num(e.v) and num(e.t) then e.v, e.t = e.v - e.a * max(0, st.t - e.t), st.t end
      e.a, st.profDirty = a, true
    end
  end
  -- (0.4.19) the moving state is kept: the same lead first seen standing and
  -- turning moving later (a car pulling away) still opens the entry
  st.comfortId, st.comfortGen, st.comfortMoving = id, gen, moving
  if (e ~= nil) ~= (st.comfortIn ~= nil) then st.profDirty = true end
  st.comfortIn = e
  return cv
end

-- (0.4.8 fix F1) The constant deceleration (m/s^2) that brings the car at v
-- to the lead's motion now (rel: gap, vL, its braking aL, the follow gap gT,
-- the standing gap g0; relative kinematics): the closing speed nulled before
-- the gap falls to gT; when the lead would stop first at aL, the car's stop
-- g0 behind the lead's stopping point.
function VEH.comfortNeed(v, rel)
  local vL, aL = max(rel.vL or 0, 0), max(rel.aL or 0, 0)
  local dv = v - vL
  if dv <= 0 then return 0 end
  local room = max(rel.gap - (rel.gT or rel.g0 or 4), 1)
  local aR = dv * dv / (2 * room)
  if aL > 0.1 and 2 * room / dv > vL / aL then
    return v * v / (2 * max(rel.gap + vL * vL / (2 * aL) - (rel.g0 or 4), 1))
  end
  return aL + aR
end

-- The lift's deceleration (m/s^2) for the speed loop's coast band, measured
-- when ok (both pedals were released, no slide, TCS, recovery or shift) on
-- level ground: after COAST_SETTLE s released, each COAST_WIN s span's mean
-- deceleration (less gravity's pull uphill) moves the running mean by
-- COAST_GAIN, clamped to COAST_MIN .. COAST_MAX.
function VEH.coastStep(k, dt, ok)
  local a = st.aCoast or VEH.COAST0
  st.aCoast = a
  local u = num(k.u) and k.u or 0
  local fx, fy, dz = vec("getDirectionVector")
  local n3 = fx and sqrt(fx * fx + fy * fy + dz * dz) or 0
  local grade = n3 > 1e-6 and dz / n3 or nil
  if not ok or u < VEH.COAST_SPEED or not grade or abs(grade) > VEH.COAST_GRADE then
    st.coastW = nil
    return a
  end
  local w = st.coastW
  if not w then
    w = {rel = 0}
    st.coastW = w
  end
  w.rel = w.rel + dt
  if w.rel < VEH.COAST_SETTLE then return a end
  if not w.t then
    w.t, w.u0, w.gs = 0, u, 0
    return a
  end
  w.t, w.gs = w.t + dt, w.gs + GRAVITY * grade * dt
  if w.t >= VEH.COAST_WIN then
    local m = (w.u0 - u) / w.t - w.gs / w.t
    a = a + (clamp(m, VEH.COAST_MIN, VEH.COAST_MAX) - a) * VEH.COAST_GAIN
    st.aCoast = clamp(a, VEH.COAST_MIN, VEH.COAST_MAX)
    w.t, w.u0, w.gs = 0, u, 0
  end
  return st.aCoast
end

-- The speed loop's feed-forward at s (speed v, the plan's vPlan and point
-- aPlan there; hint: a path index at or before s): just below a static
-- limit (aPlan > 0, the plan within FF_NEAR of the profile's static limit
-- at the span's end, VEH.staticCapAt: the speed cap st.profVMax, a bend's,
-- a crest's, a lane cap: a curve-limited roundabout's throttle came in
-- jerks of 0 -> 0.5 at the engine's full ramp, 0.4.2 play test, log 223149
-- ~635 s) the plan's mean acceleration over the next
-- FF_TAU s of travel, so a profile rebuilt from the car's speed just under
-- the cap (rising at the engine's limit for a few metres) asks for a little
-- throttle, not all of it; a climb to a cap still far above keeps the point
-- sample (the acceleration is not held back). Never more than the point
-- sample (a braking ahead starts earlier); a planned braking (aPlan <= 0)
-- stays the point sample's, so the feed-forward never brakes less than the
-- plan. The span
-- ends where the braking towards the profile's end begins (an obstacle's,
-- the car ahead's moving stopping point, a crossing car's: those stay the
-- point sample's, as does the car on such a ramp or past the end and a hard
-- stop).
-- The profile's static speed limit at s (fearless/speed profile vLimit: the
-- speed cap, a bend's, a crest's, a lane cap), linear between the samples
-- as SP.at; nil without a profile.
function VEH.staticCapAt(s)
  local prof, path = st.prof, st.path
  local lim, pts = prof and prof.vLimit, path and path.pts
  if not (lim and pts and num(s)) then return st.profVMax end
  local n = path.n or #pts
  local cap
  if s <= pts[1].s then
    cap = lim[1]
  else
    local lo, hi = 1, n
    while hi - lo > 1 do
      local mid = math.floor((lo + hi) / 2)
      if pts[mid].s <= s then lo = mid else hi = mid end
    end
    local span = pts[hi].s - pts[lo].s
    local t = span > 1e-9 and clamp((s - pts[lo].s) / span, 0, 1) or 0
    cap = num(lim[lo]) and num(lim[hi]) and lim[lo] + (lim[hi] - lim[lo]) * t or nil
  end
  if num(st.profVMax) and (not num(cap) or cap > st.profVMax) then cap = st.profVMax end
  return cap
end

function VEH.feedForward(s, v, vPlan, aPlan, hint)
  local prof, path = st.prof, st.path
  if not (num(aPlan) and aPlan > 0 and num(vPlan) and prof and path) or st.obsHard then return aPlan end
  -- (a moving soft end, VEH.endV: its ramp is not a stop the car must reach)
  local moving = VEH.endV() > 0
  if not moving and SP.limAt(path, prof, s) == "end" then return aPlan end
  local s2 = min(s + max(v, 1) * VEH.FF_TAU, prof.endS)
  local pts = path.pts
  for i = max(num(hint) and hint or 1, 1), path.n or #pts do
    local p = pts[i]
    if not moving and p.s > s and prof.lim[i] == "end" then
      s2 = min(s2, pts[i - 1] and max(pts[i - 1].s, s) or s)
      break
    end
    if p.s >= s2 then break end
  end
  local L = s2 - s
  if L < 1 then return aPlan end
  local v2 = SP.at(path, prof, s2)
  local cap = VEH.staticCapAt(s2)
  -- A moving end's ramp: read where the end is now (moved on by vEnd since
  -- its window landed, so the mean does not fall over a window's period and
  -- jump back at the next: a 0 <-> 0.4 throttle at 2 Hz), and its speed is
  -- the cap the plan rises to.
  if moving then
    local sQ = max(s2 - VEH.endV() * (st.t - st.endM.t), s)
    if SP.limAt(path, prof, sQ) == "end" then v2 = SP.at(path, prof, sQ) cap = v2 end
  end
  if not (num(cap) and v2 >= cap - VEH.FF_NEAR) then return aPlan end
  return min(aPlan, (v2 * v2 - vPlan * vPlan) / (2 * L))
end

-- A soft end's speed (0.4.3 P): the route window's end and a goal on it
-- that is Earth's local route end move ahead with the car as new windows
-- land (fearless/window: every WINDOW_PERIOD_S), so the profile's ramp
-- towards it is no stop. Cruising on that ramp sawed the pedals: the ramp
-- frames planned the normal braking (-1.7 m/s^2), the rebuilds the forward
-- pass's rise from the car's speed (+4.4), 11-25 throttle <-> brake
-- switches in 4 s (play test 26.11., log 195647 ge 1164-1208). At each new
-- driving path (setDrive: st.endNew) the end's place on the odometer is
-- taken; its speed between samples END_MIN_DT s or more apart: a fall
-- passes at once, a rise is low-passed over END_RISE s. An end that stays
-- put measures 0: the full planned braking as before. END_HOLD s without a
-- sample restarts the measurement.
VEH.END_RISE, VEH.END_MIN_DT, VEH.END_HOLD, VEH.END_DEAD = 1, 0.3, 1.5, 0.5
-- s since the last window (m.seen): the speed is kept in full up to
-- END_KEEP, then faded linearly to 0 by END_FADE (0.4.3 review: windows that
-- stop arriving leave the end still; END_HOLD's 1.5 s delayed the braking
-- by 1.08 s). A window period is ~0.5 s (WINDOW_PERIOD_S, +- the game's
-- frame jitter).
VEH.END_KEEP, VEH.END_FADE = 0.6, 0.9
function VEH.endStep(pr)
  st.endNew = nil
  local path = st.path
  if not (path and pr and num(pr.s)) then return end
  local odo = (st.odo or 0) + min(st.goalS or math.huge, path.length) - pr.s
  local m = st.endM
  if not m or st.t - m.t > VEH.END_HOLD then
    st.endM = {odo = odo, t = st.t, v = 0, seen = st.t}
    return
  end
  m.seen = st.t
  local dt = st.t - m.t
  if dt < VEH.END_MIN_DT then return end
  local r = clamp((odo - m.odo) / dt, 0, V_MAX)
  m.v = r < m.v and r or m.v + (r - m.v) * (1 - math.exp(-dt / VEH.END_RISE))
  m.odo, m.t = odo, st.t
end

-- The soft end's speed (m/s) when the profile's end is one (limEnd window
-- or end, not a stop_follow stop, not a hard stop): in full up to END_KEEP
-- s after the last window, faded to 0 by END_FADE (no new window since: the
-- end no longer moves), else 0.
function VEH.endV()
  local m, nm = st.endM, st.limName and st.limName["end"]
  if not m or m.v < VEH.END_DEAD or st.obsHard or st.mode == "stop_follow"
    or (nm ~= "window" and nm ~= "end") then return 0 end
  local age = st.t - (m.seen or m.t)
  if age >= VEH.END_FADE then return 0 end
  if age <= VEH.END_KEEP then return m.v end
  return m.v * (VEH.END_FADE - age) / (VEH.END_FADE - VEH.END_KEEP)
end

-- The accelerating feed-forward low-passed over FF_SMOOTH s (state st.ffF;
-- the factor from dt, so the same in time at any frame rate). The profile
-- is rebuilt nearly every frame from the car's speed, and the point sample
-- between two path samples is (1 - f + f^2) of the ramp at the car's place f
-- in the gap: on a climb the feed-forward sawed with a period of a few
-- frames and the throttle with it (+-0.1, about 200 reversals a minute,
-- 0.4.2 play test). A first-order low-pass keeps the mean (the level the
-- tunings were made with) and damps the saw. A planned braking or lift
-- (a <= 0), a hard stop and the ramp towards the profile's end (lim
-- "end") pass at once and clear the state: braking is never delayed, and
-- the smoothed value never stays above a feed-forward that turned negative.
function VEH.smoothFF(a, dt, lim)
  if not (num(a) and a > 0 and num(dt) and dt > 0) or st.obsHard or lim == "end" then
    st.ffF = nil
    return a
  end
  local y = st.ffF or a
  y = min(y + (a - y) * (1 - math.exp(-dt / VEH.FF_SMOOTH)), VEH.FF_OVER * a)
  st.ffF = y
  return y
end

-- The departure profile (fearless/cross decide's tOf, 10.6 decision 3): the
-- driving profile's build from s at v without the crossing car's stop. The
-- driving profile and its state stay as they were. The same s and v on the
-- same driving profile (not rebuilt since, nothing dirty: standing while
-- yielding) reuse the last one (veh_ms, 10.6 decision 5).
-- (cw: the corner wait's clearing, VEH.waitClearTime: without the corner
-- wait's own stop instead, the crossing car's kept)
-- (0.4.8 fix F3) The live comfort entry around a speculative rebuild:
-- rebuildProfile re-bases its ramp (ce.v, ce.t) on the speculative speed
-- and may end it (obsHard). entrySave -> {e, v, t}; entryRestore puts the
-- table and its ramp back.
function VEH.entrySave()
  local e = st.comfortIn
  return {e = e, v = e and e.v, t = e and e.t}
end
function VEH.entryRestore(sv)
  st.comfortIn = sv.e
  if sv.e then sv.e.v, sv.e.t = sv.v, sv.t end
end
-- (q103 re-review) paceCeil too: a departure build's calm ceiling is not the driven plan's (VEH.paceStep compares with it)
VEH.DEPART_KEYS = {"prof", "profG", "profDirty", "obsHard", "limName", "crossStop", "cornerWaitS", "paceCeil"}
function VEH.departProf(s, v, cw)
  local key = cw and "departCacheCw" or "departCache"
  local dc = st[key]
  if dc and not st.profDirty and dc.prof == st.prof and dc.s == s and dc.v == v and dc.lc == st.laneCaps
    and dc.pc == st.passCaps then
    return dc.out
  end
  local saved = {}
  for i, k in ipairs(VEH.DEPART_KEYS) do saved[i] = st[k] end
  if cw then st.cornerWaitS = nil else st.crossStop = nil end
  local ce = VEH.entrySave()
  rebuildProfile(st.profG or frozenCtx(gripCtx(st.profile)), s, v)
  VEH.entryRestore(ce)
  local prof = st.prof
  for i, k in ipairs(VEH.DEPART_KEYS) do st[k] = saved[i] end
  st[key] = {prof = st.prof, s = s, v = v, lc = st.laneCaps, pc = st.passCaps, out = prof}
  return prof
end

-- At each new observation (after leadStep): the plan for the cars crossing
-- the path (fearless/cross plan) on the departure profile (st.prof unless
-- the crossing stop binds it). The least "yield" stop becomes st.crossStop
-- {stopS, id} (a hard "vehicle" stop in rebuildProfile; a move beyond
-- OBSTACLE_MOVE rebuilds it); st.crossPrev keeps the decisions for the next
-- round. The "cross" log only on a change of a car's action or why.
function VEH.crossStep(c, k, pr)
  if not (st.prof and st.dims) then return end
  local timer = VEH.timer()
  local v = max(k.u, 0)
  local prof = st.prof
  if st.limName and st.limName.cross then prof = VEH.departProf(pr.s, v) end
  -- (0.4.12 re-review 5) the previous decisions of a track's current
  -- generation only (a vanished track's kept for its release): an old
  -- generation's yield became a release under the new one, stamped with
  -- it, and labelled a car respawned under the same id "crossing"
  local prev = {}
  for id, d in pairs(st.crossPrev or {}) do
    local gen = VEH.trackGen(id)
    if gen == nil or d.gen == gen then prev[id] = d end
  end
  local res = VEH.CR.plan(st.traffic, {path = st.path, prof = prof, s = pr.s, v = v, dims = st.dims,
    stopA = stopCap()}, VEH.style(), prev, {t = st.t})
  local seen = st.crossSeen or {}
  st.crossSeen = seen
  for id, d in pairs(res.byId) do
    -- (0.4.12 game test 5.12.: keyed by the track's generation, so a car
    -- respawned under the same id is no "crossing" car of an old round)
    -- (0.4.12 review 6: none kept while the generation is unknown; the
    -- decision itself stamped with it for VEH.waitReason)
    -- (re-review 5: crossSeen from this observation's crossing cars only,
    -- not from a kept yield's release record, which has no zone: no sIn)
    local gen = VEH.trackGen(id)
    d.gen = gen
    if d.sIn ~= nil then seen[id] = gen end
    local p = prev[id]
    if not p or p.action ~= d.action or p.why ~= d.why then
      local n2 = VEH.n2
      c.send("cross", st.runId, {phase = d.why == "release" and "release" or d.action, id = id, why = d.why,
        sIn = n2(d.sIn), tIn = n2(d.tIn), tOut = n2(d.tOut), tAin = n2(d.tAin), tAout = n2(d.tAout), v = n2(v)})
    end
  end
  st.crossPrev = res.byId
  local cs, stopS = st.crossStop, res.stopS
  local old = cs and cs.stopS
  if (stopS == nil) ~= (old == nil) or (stopS and abs(stopS - old) > OBSTACLE_MOVE) then
    st.crossStop, st.profDirty = stopS and {stopS = stopS, id = res.id} or nil, true
  elseif cs then
    cs.id = res.id
  end
  st.vehMs = (st.vehMs or 0) + VEH.stopTimer(timer)
end

-- (q157 review) A new driving path: the crossing plan's stops (st.crossStop and the yields kept
-- in st.crossPrev, which fearless/cross plan may hold through a slow car's lost zone) move onto it.
function VEH.crossRemap(old, path)
  if st.crossStop and num(st.crossStop.stopS) then st.crossStop.stopS = VEH.remapS(old, path, st.crossStop.stopS) end
  for _, d in pairs(st.crossPrev or {}) do
    if d.action == "yield" and num(d.stopS) then d.stopS = VEH.remapS(old, path, d.stopS) end
  end
end

-- The vehicle guard (fearless/guard check) on the profile just built: a
-- conflict the curtain no longer avoids brakes fully at once (st.vehBrake,
-- driveStep; no run-level stop, the run goes on). Standing still a conflict
-- holds the car (a wait). Released after GUARD_CLEAR rounds without one.
function VEH.guardStep(c, k, pr)
  st.vehDue = false
  local timer = VEH.timer()
  local v = max(k.u, 0)
  VEH.guardStandStep(c, pr, v)
  -- (0.4.4 P6: while the picture fails, the last tracks at their real age)
  -- (q103: the guard's plan of the car is the unscaled one: a bend overshoot is the learning's experiment only)
  local ego = {path = st.path, prof = st.prof, s = pr.s, v = v, dims = st.dims, stopA = stopCap()}
  if st.laneMode == "lane" and st.dims then
    ego.oncomingOffset = function(tr, age)
      if not (num(tr.ds) and num(tr.speed) and num(tr.cosPsi)) then return nil end
      local vO = max(0, -tr.speed * tr.cosPsi)
      if vO < VEH.ONC_MOVING_V then return nil end
      local half = ((st.dims.front + st.dims.rear) + (tr.len or 4.5)) / 2
      return VEH.meetEntryOffset(k, pr, tr.ds - vO * age, vO, half)
    end
  end
  local ageMax = st.picBadT and VEH.PIC.AGE_MAX or nil
  local past = VEH.nearGuardSkip(VEH.laneGuardSkip(v))
  local res = VEH.GD.check(st.traffic, ego, VEH.style(), {ageMax = ageMax, skip = past, passing = VEH.guardPassing(pr)})
  local vb = st.vehBrake
  local ps = st.pass
  -- (0.4.4 P2: a fresh oncoming track's conflict held until its d settles;
  -- logged once per held car)
  if res.settle ~= st.guardSettle then
    st.guardSettle = res.settle
    if res.settle ~= nil then
      c.send("veh_guard", st.runId, {action = "settle", id = res.settle, tc = round2(res.settleTc), v = round2(v)})
    end
  end
  if res.action == "brake" and ps and ps.noneWay == "a" and res.id == ps.noneCar then
    -- a pass out in the oncoming lane with neither (a) nor (b): its stop
    -- there only waits for this car (fearless/pass noneWay), (a) goes on
    if ps.held ~= res.id then
      ps.held = res.id
      c.send("veh_guard", st.runId, {action = "hold", id = res.id, tc = round2(res.tc), v = round2(v)})
    end
    res = {action = "none"}
  end
  -- (0.4.10 39c, the 4.12. 24 s face-off) the narrow meeting's standing
  -- counterpart (VEH.guardStanding) is no conflict the guard waits out: the
  -- narrow meeting's handling of a standing car decides (its room: drive /
  -- squeeze past along the own edge, else the back-off). Only that car's
  -- conflict goes (Codex re-review 2): the decision again without it, the
  -- other cars' conflicts brake or wait as before. The latch st.guardStand
  -- {id, gen, t} lets the own car drive on; VEH.guardStandStep ends it.
  if (res.action == "brake" or res.action == "wait") and VEH.guardStanding(res.id, pr) then
    local id = res.id
    local tr = st.traffic.tracks[id]
    local g = st.guardStand
    if not (g and g.id == id and g.gen == tr.gen) then
      g = {id = id, gen = tr.gen}
      st.guardStand = g
      c.send("veh_guard", st.runId, {action = "standing", id = id, v = round2(v)})
    end
    g.t = st.t
    res = VEH.GD.check(st.traffic, ego, VEH.style(), {ageMax = ageMax, skip = {[id] = true}})
  elseif st.guardStand and (res.action == "brake" or res.action == "wait") and res.id == st.guardStand.id then
    VEH.guardStandEnd(c, "refused", v)
  end
  if res.action == "brake" or res.action == "wait" then
    if res.action == "brake" and not (vb and vb.action == "brake") then
      -- (0.4.7) the own car's lateral state: d its offset from the raw
      -- route, blo / bhi the line's bounds there, line the line state
      local q = st.path and st.path.pts and st.path.pts[pr.i]
      c.send("veh_guard", st.runId, {action = "brake", id = res.id, tc = round2(res.tc), best = res.best and 1 or 0,
        v = round2(v), d = num(pr.lat) and round2(pr.lat + devAt(st.path, pr)) or nil, line = st.lineNow,
        blo = q and num(q.blo) and round2(q.blo) or nil, bhi = q and num(q.bhi) and round2(q.bhi) or nil})
    end
    if vb then
      vb.id, vb.tc, vb.clear = res.id, res.tc, 0
      if res.action == "brake" then vb.action, vb.best = "brake", res.best end
    else
      st.vehBrake = {id = res.id, tc = res.tc, t0 = st.t, best = res.best, action = res.action, clear = 0}
    end
  elseif vb then
    vb.clear = vb.clear + 1
    if vb.clear >= VEH.CLEAR then
      st.vehBrake = nil
      c.send("veh_guard", st.runId, {action = "release", id = vb.id, v = round2(v)})
    end
  end
  st.vehMs = (st.vehMs or 0) + VEH.stopTimer(timer)
end

-- 0.4.4 P6: a stale or failing traffic picture is never driven as an
-- empty road (with getObjects failing for good the forward drive went on
-- into an oncoming car). The picture is bad while VEH.picOk fails: the last
-- sample's read failed (readBad) or no faultless sample for PIC_AGE
-- ("stale"); a run whose samples never found a map object (T.noMap and no
-- faultless sample yet: a level or test without traffic) is not judged.
-- Bad for BAD_S (a single missed 10 Hz sample changes nothing): a speed
-- cap from the car's speed down at A_SLOW (st.pic, VEH.picCap); bad for
-- STOP_S: down to a stop at A_STOP, held standing. Released once the
-- picture has been good for GOOD_S. Meanwhile the guard runs every
-- GUARD_S on the last tracks, each predicted at its real age (at most
-- AGE_MAX; fearless/guard opts.ageMax): missing never means clear. Both
-- rates are at most STOP_SHARE of stopCap (a slippery road). Log "pic_bad"
-- {phase = start | stop | over | side | end, why = readBad | stale, age (s
-- since the last faultless sample, nil: none yet), cap (m/s), v, dur (end:
-- s capped)} once per change (over / side: the own body over the centre
-- line, the cap holding the speed, and back on its own side, 0.4.4 P6b 1).
VEH.PIC = {BAD_S = 0.4, STOP_S = 2, GOOD_S = 0.5, A_SLOW = 2.5, A_STOP = 3, STOP_SHARE = 0.8, GUARD_S = 0.1,
  AGE_MAX = 10, HOLD_V = 0.5, OVER_DV = 0.3, OVER_LINE = 0.5}

-- Why the picture is bad now ("readBad" | "stale") and its age, or nil.
function VEH.picBadNow()
  local T = st.traffic
  if not T or (T.noMap and T.okT == nil) or VEH.picOk() then return nil end
  local age = type(T.clock) == "number" and type(T.okT) == "number" and T.clock - T.okT or nil
  return T.readBad and "readBad" or "stale", age
end

-- Every tick after the traffic sample (M.tick): the bad picture's timers,
-- its cap (st.pic) and log, and the guard's rounds on the last tracks.
function VEH.picStep(c, k, fresh)
  local P = VEH.PIC
  local why, age = VEH.picBadNow()
  local p = st.pic
  local function rec(phase, extra)
    local o = {phase = phase, why = p and p.why or why, age = num(age) and round2(age) or nil,
      cap = p and round2(p.v) or nil, v = round2(max(k.u, 0))}
    for kk, vv in pairs(extra or {}) do o[kk] = vv end
    c.send("pic_bad", st.runId, o)
  end
  if not why then
    st.picBadT = nil
    if p then
      st.picGoodT = st.picGoodT or st.t
      if st.t - st.picGoodT >= P.GOOD_S - 1e-9 then
        rec("end", {dur = round2(st.t - p.t0)})
        st.pic, st.picGoodT = nil, nil
      end
    end
    return
  end
  st.picBadT, st.picGoodT = st.picBadT or st.t, nil
  local bad = st.t - st.picBadT
  if not p and bad >= P.BAD_S - 1e-9 then
    p = {t0 = st.t, v = max(k.u, 0), why = why}
    st.pic = p
    rec("start")
  end
  if p and not p.stop and bad >= P.STOP_S - 1e-9 then
    p.stop = true
    rec("stop")
  end
  -- (the body over the centre line: the cap holds the speed, VEH.picCap;
  -- "over" when it starts, "side" once the body is back on its own side)
  if p and (p.over == true) ~= (p.overLog == true) then
    p.overLog = p.over == true
    rec(p.overLog and "over" or "side")
  end
  -- (the guard: at each observation it runs from leadStep; none comes)
  if not fresh and (st.picGuardT == nil or st.t - st.picGuardT >= P.GUARD_S - 1e-9) then
    st.picGuardT, st.vehDue = st.t, true
  end
end

-- The bad picture's cap on the speed loop's target (driveStep): vPlan and
-- aFF under it, and whether the car is held standing.
-- 0.4.4 P6b 1 (Codex review A of c8f9311: past the centre line the pass's
-- line held but the cap braked; the car stayed on the oncoming lane and a
-- truck from 430 m hit it): while the own body is over the centre line on
-- a way over (VEH.picOver, k: kinematics) the cap never slows the car, it
-- holds the speed it had (p.vOver: never raised, following any fall) until
-- the line puts the body back on its own side; the cap applies from there.
function VEH.picCap(vPlan, aFF, v, dt, k)
  local p, P = st.pic, VEH.PIC
  if not p then return vPlan, aFF, false end
  local a = min(p.stop and P.A_STOP or P.A_SLOW, P.STOP_SHARE * stopCap())
  if k and VEH.picOver(p, k) then
    p.vOver = min(p.vOver or math.huge, max(v, 0) + P.OVER_DV)
    p.v, p.over = min(p.vOver, max(v, 0)), true
    if not num(vPlan) or vPlan > p.vOver then
      vPlan = p.vOver
      if num(aFF) and aFF < 0 then aFF = 0 end
    end
    return vPlan, aFF, false
  end
  p.vOver, p.over = nil, nil
  p.v = max(0, min(p.v, v + a * 0.5) - a * (dt or 0))
  if not num(vPlan) or vPlan > p.v then
    vPlan = p.v
    aFF = (p.v > 0 or v > P.HOLD_V) and -a or 0
  end
  return vPlan, aFF, p.stop and p.v <= 0 and v < P.HOLD_V
end

-- Whether bad picture p's cap holds the speed (VEH.picCap): a committed
-- pass past its crossing until its body has been over the centre line and
-- back (p.home), or a corner over it (VEH.acrossDiv) with the driving line
-- at the car itself PIC.OVER_LINE past the divider (an evasion's or a
-- pass's line on the oncoming lane: not the full road's line along the
-- centre of an empty road, the stop there stays), held while a corner
-- is over (p.vOver).
function VEH.picOver(p, k)
  local ps = st.pass
  local passing = ps and ps.crossed and not ps.done and not p.home
  local across = VEH.acrossDiv(k)
  local over
  if across then
    over = passing or p.vOver ~= nil or VEH.picLineOver(k)
    if over then p.wasOver = true end
  else
    over = passing and not p.wasOver
  end
  if not over and p.wasOver then p.home, p.wasOver = true, nil end
  return over == true
end

-- Whether the driving line at the car (its rear axle) lies PIC.OVER_LINE
-- past the divider on the oncoming side (the divider as VEH.acrossDiv's).
function VEH.picLineOver(k)
  local path = st.path
  if not (path and path.pts) then return false end
  local rhd = st.rhd == true
  local pq = P.project(path, k.rx, k.ry, nil, k.z)
  local q = path.pts[pq.i]
  if not q then return false end
  local div = 0
  if q.narrow then
    div = rhd and LN.LANE_NARROW_CROSS or -LN.LANE_NARROW_CROSS
  elseif num(q.hw) and q.hw > 0 then
    div = LN.divider(q.lf, q.lb, min(q.hw, LN.hwMax(q)), rhd) or 0
  end
  local o, m = devAt(path, pq), VEH.PIC.OVER_LINE
  return (rhd and o > div + m) or (not rhd and o < div - m)
end

-- No new pass, meeting strip or shoulder commitment and no back-off start
-- on a bad picture (P6 item 2): true while VEH.picOk fails, a run without
-- any map object aside (VEH.picBadNow).
function VEH.picHold()
  return VEH.picBadNow() ~= nil
end

-- 0.4.4 P1i 1 (Codex review 3 of 041e65b: a settle committed an evade into
-- the car it backed away from while the picture failed): whether a forward
-- plan may commit now (an evade, a pass, a meeting strip): not on a bad
-- picture (VEH.picHold), and after a back-off only on a faultless sample
-- newer than the back-off's standstill (bo.picT, kept in st.boPicT after
-- the settle until such a sample came: the faced car may have moved).
function VEH.planPic()
  if VEH.picHold() then return false end
  local need = st.bo and st.bo.picT or st.boPicT
  if need == nil then return true end
  local T = st.traffic
  if not (T and num(T.okT) and T.okT > need) then return false end
  if not st.bo then st.boPicT = nil end
  return true
end

-- TRAFFIC_WAIT (10.12): standing still because of a car (the profile ends
-- at the car ahead's stopping point, its comfort target is a stop, or the
-- guard holds) never parks; the wait ends by itself once the car moves.
-- true while waiting.
function VEH.waitStep(c, k, pr)
  local why = nil
  local w = st.trafficWait
  if k.speed < PARK_SPEED then
    if st.vehBrake then
      why = st.vehBrake.id
    elseif st.prof then
      -- the profile's binding end is the car's stopping point (as built: when
      -- the car has just moved on, the profile is rebuilt after this tick)
      local le = st.limName and st.limName["end"]
      -- (0.4.8 fix G2: the standing escape's hold, a wait for the follower, VEH.passStandRecheck)
      local atEnd = (le == "vehicle" or le == "corner_wait" or le == "stand_hold") and pr.s >= st.prof.endS - END_REACH
      if atEnd or (st.lead and st.comfortV and st.comfortV < PARK_SPEED) then
        local ns, cs = st.narrowStop, atEnd and st.limName.cross and st.crossStop
        -- (a closed corner's wait, VEH.cornerWaitStep: the car it waits for)
        local cw = atEnd and le == "corner_wait" and st.cornerWait
        why = cs and cs.id or cw and (cw.id or "corner") or atEnd and le == "stand_hold" and "stand_hold"
          or ns and ns.bind and ns.id or st.lateMeet and st.lateMeet.id or st.lead and st.lead.id
          or w and (w.by or w.id) or "vehicle"
      end
    end
  end
  if why ~= nil then
    if not w then
      st.trafficWait = {t0 = st.t, id = why, by = why, byT0 = st.t}
      c.send("veh_guard", st.runId, {action = "wait", id = why, v = round2(k.speed), reason = VEH.waitReason(why)})
    elseif w.by ~= why then
      -- the cause changed within the wait (0.4.1 review 4): id stays the
      -- wait's (its go message), by/byT0 are the car holding it now and
      -- since when (VEH.recBlocked). A change between two cars of the
      -- committed record's own group keeps byT0: the group holds the car
      -- all along (0.4.1 re-review)
      local rec = st.ev and st.ev.rec
      local same = rec and VEH.recOwns(rec, w.by) and VEH.recOwns(rec, why)
      w.by = why
      if not same then w.byT0 = st.t end
    end
    return true
  end
  if w then
    st.trafficWait = nil
    c.send("veh_guard", st.runId, {action = "go", id = w.id, waited = round2(st.t - w.t0), v = round2(k.speed)})
  end
  return false
end

-- The lane mode (fearless/lanemode, 0.4.0 10.3) -------------------------------------------------

-- Whether window points pts carry two-way lane counts somewhere (a road
-- without them, or a one-way one, drives the line mode's bounds: the lane
-- bounds would be the full road's there, line.bounds "lane").
function VEH.hasLanes(pts)
  if type(pts) ~= "table" then return false end
  for _, p in ipairs(pts) do
    if num(p.lf) and num(p.lb) and p.lb >= 1 then return true end
  end
  return false
end

-- Whether window points pts may drive the lane bounds (0.4.2 9b, docs/
-- v0.4.2-meet-plan.md 4.1, 8.5): two-way lane counts somewhere, or the
-- road assumed two-way (st.twoWay: an oncoming car proved it, VEH.twoWayStep;
-- line.bounds opts.assumeTwoWay gives its samples one lane each way).
function VEH.laneEligible(pts)
  return st.twoWay ~= nil or VEH.hasLanes(pts) or VEH.oneWayLanes(pts)
end

-- One-way lane driving (q115) --------------------------------------------------------------------
-- A known one-way carriageway with two lanes or more, traffic in range (the
-- lane mode): the car drives in one lane (st.lanePick, fearless/lanepick's
-- choice; line.bounds opts.lane) and changes it without a pass. st.laneRoad,
-- st.laneCars: the road at the car and the cars of the last choice.

function VEH.oneWayLanes(pts)
  if type(pts) ~= "table" then return false end
  for _, p in ipairs(pts) do
    if num(p.lf) and p.lf >= 2 and p.lb == 0 then return true end
  end
  return false
end

-- The choice in force (not while an evasion, a pass or a profiling move owns the line), or nil.
function VEH.lanePickOn()
  local L = st.lanePick
  if not (L and L.i and st.laneMode == "lane" and not st.man and not st.pass and not active()) then return nil end
  return num(L.t) and st.t - L.t <= VEH.LP.STALE and L or nil
end

-- lanepick's road at the car (T.ego), or nil. A shoulder unknown from the window's last point with extents on
-- (beyond the extents' range, fearless/matext wayRange) counts as going on: the owner takes it 110-150 m before the
-- cars. A gap within the range (a bridge, a cut budget, a fade) ends it there.
function VEH.lanePickRoad(v)
  local T, d = st.traffic, st.dims
  local e = T and T.ego
  if not (e and d and num(e.d)) then return nil end
  local n, w = LN.laneWidth(e, d.halfWidth)
  if not n then return nil end
  local road = {n = n, w = w, hw = e.hw, reach = LN.hwMax(e) - d.halfWidth - LN.TRACK_LOW - LN.LANE_KEEP}
  -- the paved outer shoulder from the car on: the innermost centre over the stretch it lasts
  local pts, rhd = st.win and st.win.pts, st.rhd == true
  local k = pts and kinematics()
  local pr = k and P.project(st.win, k.rx, k.ry, st.winHint, k.z)
  if pr then
    local c, s = nil, 0
    local last = #pts -- (the last point with extents: the range's end)
    while last > pr.i and not (pts[last].mxL or pts[last].mxR) do last = last - 1 end
    for i = pr.i, #pts do
      local p = pts[i]
      local x = p.lf == n and LN.shoulderC(p, d.halfWidth, rhd) or nil
      if not x then
        if c and i > last and p.lf == n and (rhd and p.wl or not rhd and p.wr or nil) == nil then s = math.huge end
        break
      end
      if not c or abs(x) < abs(c) then c = x end
      s = p.s - pr.s
      if s > v * VEH.LP.HORIZON + 200 then break end
    end
    if c then road.sh = {i = rhd and 0 or n + 1, c = c, s = s} end
  end
  return road
end

-- (q158) A slow car's sideways drift: its right-positive sideways speed (m/s) when it is slower than DRIFT_V and
-- drifts at least DRIFT_MIN, else nil. The lane pick and the guard's skip widen such a car by the drift over
-- DRIFT_T (a creeping car's d judged by its present value only was "beside" no lane until it was in the own one).
VEH.DRIFT_V = 3 -- m/s: a car slower than this
VEH.DRIFT_MIN = 0.2 -- m/s: its sideways speed at least this
VEH.DRIFT_T = 3 -- s: the horizon its sideways travel is counted over (a lane change's)
VEH.DRIFT_MAX = 2 -- m/s: the sideways speed counted at most
function VEH.trackDrift(tr)
  local pr = tr.pr
  if not (pr and num(tr.vx) and num(tr.vy) and num(pr.tx) and num(pr.ty) and num(tr.speed)) then return nil end
  if tr.velBad or tr.vUnk or tr.speed >= VEH.DRIFT_V then return nil end
  local vd = tr.vx * pr.ty - tr.vy * pr.tx
  if abs(vd) < VEH.DRIFT_MIN then return nil end
  return max(-VEH.DRIFT_MAX, min(VEH.DRIFT_MAX, vd))
end

-- The other cars on the carriageway for lanepick: each one's d on the road's width at the own car, one on a
-- single lane or a car across the road as wide as it is there. A slow car drifting sideways (q158): its body
-- widened towards the drift by its sideways travel over DRIFT_T (drift = true).
function VEH.lanePickCars(road)
  local cc = st.laneCarsC -- (built once per frame and road width: the pick, the leads and the guard share it)
  if cc and cc.t == st.t and cc.hw == road.hw and cc.tr == st.traffic then return cc.cars end
  local out = {}
  for id, tr in pairs(st.traffic.tracks) do
    local pr = tr.pr
    if pr and tr.onRoad and num(tr.ds) and num(tr.d) then
      local cs = num(tr.cosPsi) and tr.cosPsi or 1
      local sn = math.sqrt(max(0, 1 - cs * cs))
      local hl, hw = (tr.len or 4.5) / 2, (tr.wid or 1.9) / 2
      local one = tr.ds > 0 and pr.lf == 1 and pr.lb == 0
      local d = one and 0 or tr.d * (num(pr.hw) and pr.hw > 0 and road.hw / pr.hw or 1)
      local w = one and road.hw or hw * abs(cs) + hl * sn
      local vd = not one and VEH.trackDrift(tr) or nil
      if vd then -- (q158) half the sideways travel widens the body, the other half moves its centre
        local ext = vd * VEH.DRIFT_T / 2
        d, w = d + ext, w + abs(ext)
      end
      out[#out + 1] = {id = id, ds = tr.ds, v = tr.velBad and 0 or (tr.speed or 0) * cs, hl = hl * abs(cs) + hw * sn,
        brake = not tr.velBad and num(tr.accel) and max(0, -tr.accel) or 0, -- (m/s^2: lanepick's lead, the guard's skip)
        d = d, hw = w, drift = vd ~= nil or nil}
    end
  end
  table.sort(out, function(a, b) return a.ds < b.ds end)
  st.laneCarsC = {t = st.t, hw = road.hw, tr = st.traffic, cars = out}
  return out
end

-- The lane switch's style: on such a road traffic counts from as far as it is tracked (at 70 m/s the following
-- bound slows for a car 600 m ahead, the lane must be chosen by then).
VEH.LANE_SIGHT_T = 10 -- s
function VEH.laneSightStyle()
  local sty, e = VEH.style(), st.traffic and st.traffic.ego
  if not (e and st.dims and LN.laneWidth(e, st.dims.halfWidth)) then return sty end
  if not (VEH.laneSty and VEH.laneSty.of == sty) then
    local s = {}
    for key, x in pairs(sty) do s[key] = x end
    s.laneSightT, s.laneSightMax, s.of = VEH.LANE_SIGHT_T, max(sty.laneSightMax or 400, sty.trackRange or 600), sty
    VEH.laneSty = s
  end
  return VEH.laneSty
end

-- The sideways acceleration of a change (m/s^2), from the driving limit: the line's sharpest bend (about 1.4
-- times this) stays under the speed plan's limit in a change (SP.CHANGE_SHARE) while the car speeds up in it.
VEH.LANE_A_K = 0.9
function VEH.laneA(v)
  return min(VEH.LP.ALAT, VEH.LANE_A_K * (st.profG and dirLimit(st.profG, "lat", v) or limit()))
end

function VEH.lanePickEgo(v)
  local d = st.dims
  return {a = VEH.laneA(v), d = st.traffic.ego.d, v = v, hl = (d.front + d.rear) / 2, hw = d.halfWidth,
    calm = VEH.passNoMoving() or nil} -- (q103 phase B review: no lane change past a moving lead)
end

-- Whether the next m metres allow a change: the same lanes, and unless it is urgent no bend that needs the grip.
VEH.LANE_BEND = 0.5 -- of the driving limit
function VEH.laneMay(pr, v, n, m, urgent)
  local pts, lim = st.path and st.path.pts, VEH.LANE_BEND * limit()
  for i = pr.i, pts and #pts or 0 do
    local p = pts[i]
    if p.lf ~= n or p.lb ~= 0 or (not urgent and abs(p.k or 0) * v * v > lim) then return false end
    if p.s > pr.s + m then return true end
  end
  return true
end

-- The "lane" log (q109's training data): phase "go" / "back" (a choice: from, to, why, the lanes' speeds val,
-- their cars' gaps and speeds g, vl, the nearest car behind each rg, rv; -1: none), "done" / "contact" / "end"
-- (its outcome: dur, dv), "stay" every LANE_STAY_T s.
VEH.LANE_STAY_T = 5
function VEH.lanePickLog(c, phase, ego, f)
  local L, road, cars = st.lanePick, st.laneRoad, st.laneCars
  f.phase, f.to, f.n, f.v, f.d = phase, L.i, L.n, round2(ego.v), round2(ego.d)
  f.clear, f.sh = L.clear and 1 or 0, road.sh and round2(min(road.sh.s, 999)) or nil
  f.val, f.g, f.vl, f.rg, f.rv = {}, {}, {}, {}, {}
  for i = 1, road.n do
    local val, q, g = VEH.LP.value(ego, road, cars, i)
    local x, r = VEH.LP.centre(road, i), nil
    for _, b in ipairs(cars) do -- (sorted by ds: the last one behind is the nearest)
      if b.ds <= 0 and abs(b.d - x) < road.w / 2 then r = b end
    end
    f.val[i], f.g[i], f.vl[i] = round2(val), q and round2(g) or -1, q and round2(q.v) or -1
    f.rg[i], f.rv[i] = r and round2(-r.ds - r.hl - ego.hl) or -1, r and round2(r.v) or -1
  end
  c.send("lane", st.runId, f)
end

-- At each observation in the lane mode (VEH.laneStep): the lane.
function VEH.lanePickStep(c, k, pr)
  local v = max(k.u, 0)
  local road = st.laneMode == "lane" and not st.pass and VEH.lanePickRoad(v) or nil
  local L = st.lanePick
  -- (a window's first points can lack their counts for a moment: the lane goes on)
  local e = st.traffic and st.traffic.ego
  if not road and L and L.i and st.laneMode == "lane" and e and e.lf == nil and st.t - L.t <= VEH.LP.STALE then return end
  if not road then
    if L and L.open then c.send("lane", st.runId, {phase = "end", to = L.i, dur = round2(st.t - L.t0), v = round2(v)}) end
    st.lanePick, st.laneRoad, st.laneCars = nil, nil, nil
    return
  end
  L = L or VEH.LP.new()
  st.lanePick = L
  local ego, cars = VEH.lanePickEgo(v), VEH.lanePickCars(road)
  st.laneRoad, st.laneCars = road, cars
  ego.may = function(m, urgent) return VEH.laneMay(pr, v, road.n, m, urgent) end
  local out = VEH.LP.step(L, ego, road, cars, st.t)
  local dmg = VEH.damageNow()
  if L.open and dmg and L.dmg and dmg > L.dmg + 1 then
    L.open = nil
    VEH.lanePickLog(c, "contact", ego, {dur = round2(st.t - L.t0)})
  end
  if out == "go" or out == "back" then
    L.open, L.dmg = true, dmg
    VEH.lanePickLog(c, out, ego, {from = L.from, why = L.why})
    L.stayT = st.t
  elseif L.done and L.open then
    L.open = nil
    VEH.lanePickLog(c, "done", ego, {from = L.done, why = L.why, dur = round2(st.t - L.t0), dv = round2(v - L.v0)})
  elseif #cars > 0 and st.t - (L.stayT or -100) >= VEH.LANE_STAY_T then
    L.stayT = st.t
    VEH.lanePickLog(c, "stay", ego, {why = L.later and "later" or L.wish and "wish" or nil})
  end
end

-- (q158) Whether a slow drifting car (lanePickCars: drift, its body widened by the drift) reaches the corridor
-- of the lane centre c: never skipped as a lead or hidden from the guard.
function VEH.driftsIn(q, ego, c)
  return q.drift == true and q.ds > 0 and abs(c - q.d) < ego.hw + q.hw + VEH.LP.PAD
end

-- leadStop's skip and hold (VEH.leadStep) in one-way lane driving: the cars the way through goes past and the
-- left lane's car once the bodies part in time are no leads, the target lane's car is one from the start.
function VEH.laneLeads(v, skip, hold)
  local L = VEH.lanePickOn()
  local road = L and st.laneRoad
  if not (road and st.traffic and st.traffic.ego and VEH.laneBuiltFor(L)) then return skip, hold end
  local ego, sk, ho = VEH.lanePickEgo(v), {}, {}
  for id, x in pairs(skip or {}) do sk[id] = x end
  local near
  for _, q in ipairs(VEH.lanePickCars(road)) do
    local a = VEH.LP.lead(L, ego, road, q)
    if a == "skip" and VEH.driftsIn(q, ego, VEH.LP.centre(road, L.i)) then a = "hold" end -- (q158)
    if a == "skip" then sk[q.id] = "pass" elseif a == "hold" and not near then near = q.id end
  end
  if near then ho[near] = true end
  return sk, ho
end

-- The guard's skip: while there is a way through, its cars more than LANE_GUARD_T s away, the car's braking
-- counted (the next change is not in the line yet; nearer ones the guard sweeps on the real line).
VEH.LANE_GUARD_T = 1.2
function VEH.laneGuardSkip(v)
  local L = VEH.lanePickOn()
  if not (L and L.clear and st.laneRoad and VEH.laneBuiltFor(L)) then return nil end
  local ego, out = VEH.lanePickEgo(v), {}
  local c = VEH.LP.centre(st.laneRoad, L.i)
  for _, q in ipairs(VEH.lanePickCars(st.laneRoad)) do
    local T = VEH.LANE_GUARD_T
    if q.ds > 0 and not VEH.driftsIn(q, ego, c) and q.ds - ego.hl - q.hl > T * max(v - q.v, 0) + 0.5 * (q.brake or 0) * T * T + 2 then out[q.id] = true end
  end
  return out
end

-- Whether the line is the choice's, or the choice so new that its window comes with the next rounds.
VEH.LANE_BUILD_T = 0.5 -- s
function VEH.laneBuiltFor(L)
  return st.win and (st.win.laneTag == VEH.laneTag() or (num(L.t0) and st.t - L.t0 < VEH.LANE_BUILD_T))
end

function VEH.laneTag()
  local L = VEH.lanePickOn() -- (a lane line only from a pick in force: not stale, no evasion or pass owns the line)
  return L and L.i and L.i .. "/" .. L.n or nil
end

-- Whether a window of pts drives the own lane: the switch says "lane" (also
-- with the menu's centre line, 10.8), not a profiling move, lane-eligible.
function VEH.laneOn(pts)
  return st.laneMode == "lane" and not st.man and not st.consFull and VEH.laneEligible(pts)
end

-- The two-way assumption (st.twoWay = {id, t}): set by a meeting of class
-- oncoming, kept while that car is tracked and not passed (also stopped or
-- parked: the road stays two-way), and for style.laneHold s after.
-- onc (0.4.7, d2 fix 2): lanemode's nearest oncoming meeting within
-- laneSight (or the moving one behind a stopped one, onc.next) sets it as
-- well. Behind a lead the lead's meeting is the nearest one: a road without
-- lane counts stayed "full" (over the centre) until the oncoming car was
-- nearer than the lead, 0.66 s before the meeting (the log's 165.9 s: the
-- guard's full brake).
function VEH.twoWayStep(meet, onc)
  -- (a moving one only: a car standing in the other lane facing us, still,
  -- proves no oncoming traffic; the 68 fps stopped-car wait went parked)
  local o = (meet and meet.class == "oncoming" and meet) or (onc and onc.class == "oncoming" and not onc.still and onc)
    or (onc and onc.next and onc.next.class == "oncoming" and onc.next) or nil
  if o then
    st.twoWay = {id = o.id, t = st.t}
    return
  end
  local tw = st.twoWay
  if not tw then return end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[tw.id]
  if tr and tr.class ~= "behind" and tr.class ~= "off" then
    tw.t = st.t
  elseif st.t - tw.t >= (VEH.style().laneHold or 3) then
    st.twoWay = nil
  end
end

-- Whether the lane's narrow samples keep the car at its edge (line.bounds
-- opts.narrowHug, plan 1): a meeting with an oncoming car on a narrow road,
-- or the stop made for one (VEH.narrowStop: the oncoming car passes the
-- standing car on the rest of the road), or the slow pass decided instead of
-- a stop (st.narrowSlow, VEH.narrowSlowStep: the car at its edge through it).
function VEH.narrowHug()
  local m = st.laneMeet
  return st.narrowStop ~= nil or st.narrowSqueeze ~= nil or st.narrowSlow ~= nil
    or (m ~= nil and m.narrow == true and VEH.meetOnc(m))
end

-- What the lane bounds of a window of pts are built with: "off" (not the
-- lane), "lane" or "hug" (VEH.narrowHug), with "|m<sig>" while a moving
-- meeting's record exists (st.meetLane: its inner bound or strip changed,
-- VEH.meetStep) and "|o<tag>" while an oncoming car is in range
-- (VEH.oncTag); a change rebuilds the window (VEH.laneStep).
function VEH.laneKey(pts)
  if not VEH.laneOn(pts) then return "off" end
  local key = VEH.narrowHug() and "hug" or "lane"
  if st.meetLane then key = key .. "|m" .. st.meetLane.sig end
  if st.swerve then key = key .. "|w" .. st.swerve.sig end
  local ot = VEH.oncTag()
  if ot then key = key .. "|o" .. ot end
  if VEH.laneTag() then key = key .. "|l" .. VEH.laneTag() end -- (q115)
  if VEH.edgeFloor() then
    key = key .. "|f" .. VEH.zoneSig()
  else
    st.zoneB = nil -- (the meeting over: no stale zone keeps the own side's extra off)
  end
  return key
end

-- An oncoming car in range (lanemode's meetOnc, within laneSight): a
-- moving one's meeting stretch {sA, sZ} on the window's s (a: the anchor;
-- as VEH.meetCtx: between the meeting at the car's speed and at
-- style.narrowMeet, the cars' half lengths and CAP_PAST beyond) and a
-- stopped one's facing us (class "stopped" facing us or "oncoming" under
-- ONC_MOVING_V: Codex review B of 0.4.4, P1k item 5), each or nil (a
-- stopped one nearest: its onc.next the moving one); without a: the tag of
-- which there are ("m", "s", "ms") or nil. The lane bounds' opts.oncoming
-- (0.4.4 P3e: there the narrow test takes the bounds' own allowance and no
-- sample has the body over the divider) and opts.oncStopped (only the
-- line capped: no sample made narrow by it, no needless narrow stop);
-- laneKey's "|o" rebuilds the window when one comes into range or leaves.
VEH.ONC_MOVING_V = 0.5
function VEH.oncNear(a)
  local L = st.laneL
  local m = L and L.meetOnc
  if not (m and num(m.ds) and (m.class == "oncoming" or m.class == "stopped")) then return nil end
  local moving = m.class == "oncoming" and num(m.vO) and m.vO >= VEH.ONC_MOVING_V
  local nx = m.next
  local mov = moving and m or (nx and nx.class == "oncoming" and num(nx.ds) and nx) or nil
  local stp = not moving and m or nil
  if not a then return (mov and "m" or "") .. (stp and "s" or "") end
  if not num(a.fromS) then return nil end
  return VEH.oncSpan(a, mov), VEH.oncSpan(a, stp)
end

-- The meeting stretch of lanemode's meeting record m on the window's s (a:
-- the anchor), or nil without m (VEH.oncNear).
function VEH.oncSpan(a, m)
  if not m then return nil end
  local nm = VEH.style().narrowMeet or 8
  local y = max(num(m.gap) and m.gap or m.ds, 0) * nm / max(nm + (num(m.vO) and m.vO or 0), VEH.LM.CLOSE_MIN)
  local half = ((st.dims and st.dims.front + st.dims.rear) or 4.5) / 2 + (m.len or 4.5) / 2
  return {sA = a.fromS + min(y, m.ds) - half - VEH.CAP_PAST, sZ = a.fromS + max(y, m.ds) + half + VEH.CAP_PAST}
end

-- laneKey's "|o" tag (VEH.oncNear without an anchor): a new tag at once
-- (st.oncKey = {tag, t}), the last one kept ONC_KEY_HOLD s after the cars
-- left the range (a car at the sight's edge rebuilds no window per round).
VEH.ONC_KEY_HOLD = 1.0
function VEH.oncTag()
  local tag, ok = VEH.oncNear(), st.oncKey
  if tag then
    st.oncKey = {tag = tag, t = st.t}
    return tag
  end
  if ok and num(ok.t) and num(st.t) and st.t - ok.t < VEH.ONC_KEY_HOLD then return ok.tag end
  st.oncKey = nil
  return nil
end

-- The meeting zone the driving window is built with (Codex 5e/5f #5):
-- st.zoneB = {id (the met car's track), a, z (its ends on the odometer:
-- bound to the route, not to a window's s), n}, set by VEH.zoneSig (from
-- VEH.laneKey: at every build and every observation's key check) while the
-- own side has a run extra and a zone is live. A zone from the car on (a
-- narrow meeting's or stop's, VEH.meetZone) keeps that start bound to the
-- car (a = nil: no renewal as the car drives). The zone is renewed (n,
-- laneKey's "|z<n>": the window rebuilds) when its car changes, when it
-- reaches more than ZONE_GROW beyond the built one at either end (the line
-- must open it), or when it has shrunk more than ZONE_SHRINK inside it (a
-- longer opened zone is read the same by every user: the far end follows
-- the oncoming car in, at its speed, without a rebuild at every step); the
-- zone gone drops it ("|z" gone: rebuilt). The edge extra's opening (edgeOpts), the
-- room test (VEH.roomZone), the verge test (VEH.meetVerge) and the verge
-- cap's far end (laneCapsStep) read this same stretch (VEH.zoneAt). The
-- same car's zone renews at most every ZONE_RENEW_T s: its far end follows
-- a braking oncoming car or the own acceleration at several m/s, and a
-- renewal at every observation rebuilt the window at 10 Hz (re-review of
-- the 5e/5f fixes). (A zone built with headroom instead changed C's line:
-- its meeting went from 0.73 m to 0.19 m between the bodies.)
VEH.ZONE_GROW, VEH.ZONE_SHRINK, VEH.ZONE_RENEW_T = 1, 25, 0.5
function VEH.zoneCarA() return -(st.dims and st.dims.rear or 2) - VEH.CAP_PAST end
function VEH.zoneSig()
  local run = st.edgeRun
  local e = run and run.extra and run.extra[st.rhd == true and "left" or "right"]
  local zA, zZ = nil, nil
  if num(e) and e > 0 then zA, zZ = VEH.meetZone({carS = 0}) end
  if not zA then
    st.zoneB = nil
    return ""
  end
  local m, ns, sq = st.laneMeet, st.narrowStop, st.narrowSqueeze
  local id = (m and num(m.ds) and m.id) or (ns and ns.id) or (sq and sq.id)
  local odo = st.odo or 0
  local a = zA > VEH.zoneCarA() + 1e-6 and odo + zA or nil
  local z, zb = odo + zZ, st.zoneB
  local G, S = VEH.ZONE_GROW, VEH.ZONE_SHRINK
  local keep = zb and zb.id == id and (a == nil) == (zb.a == nil) and z <= zb.z + G and z >= zb.z - S
    and (a == nil or (a >= zb.a - G and a <= zb.a + S))
  if not keep and zb and zb.id == id and (a == nil) == (zb.a == nil) and num(zb.t) and num(st.t)
    and st.t - zb.t < VEH.ZONE_RENEW_T then
    keep = true
  end
  if not keep then
    st.zoneN = (st.zoneN or 0) + 1
    zb = {id = id, a = a, z = z, n = st.zoneN, t = st.t}
    st.zoneB = zb
  end
  return "|z" .. zb.n
end

-- The built zone's ends on a path where the car's rear axle is at base
-- (VEH.zoneSig's st.zoneB), nil without one.
function VEH.zoneAt(base)
  local zb = st.zoneB
  if not (zb and num(base)) then return nil end
  local odo = st.odo or 0
  return base + (zb.a and zb.a - odo or VEH.zoneCarA()), base + zb.z - odo
end

-- The zone a built line opened (path.zone, VEH.zoneLine) on that line's own
-- s, where the car's rear axle is at base: its built ends (a car-bound
-- start follows the car, as VEH.zoneAt), nil without one. A path built
-- with another zone (or none) reads VEH.zoneAt, as does an end the line
-- could not convert (zl.z nil, VEH.zoneLine). The room test, the verge
-- test and the verge cap read this one stretch (re-review of 5e/5f #5).
function VEH.zoneOn(path, base)
  local zb, zl = st.zoneB, path and path.zone
  if not (zb and zl and zl.n == zb.n and num(base)) then return VEH.zoneAt(base) end
  local _, fz = VEH.zoneAt(base)
  return zb.a and zl.a or base + VEH.zoneCarA(), zl.z or fz
end

-- The zone o (edgeOpts' o.zone: its ends on the samples' s before the
-- line's solve, sample.zs) on the built path's s: each end interpolated
-- between the two samples around it (converted once per build). Each end
-- on its own: a start before the tagged samples is the line's first s, an
-- end beyond them nil (VEH.zoneOn reads it from the odometer, VEH.zoneAt),
-- the other end still converted (re-review 3 of 5e/5f #5: an end beyond the
-- window dropped the converted start too); nil when neither converts.
function VEH.zoneLine(path, o)
  if not (o and num(o.a) and num(o.z) and path and path.pts) then return nil end
  local pts = path.pts
  local function at(x)
    for i = 2, #pts do
      local p0, p1 = pts[i - 1], pts[i]
      if num(p0.zs) and num(p1.zs) and p1.zs > p0.zs and x >= p0.zs and x <= p1.zs then
        return p0.s + (p1.s - p0.s) * (x - p0.zs) / (p1.zs - p0.zs)
      end
    end
    return nil
  end
  local a, z = at(o.a), at(o.z)
  if not (a or z) then return nil end
  return {a = a or pts[1].s, z = z, n = o.n}
end

-- The lane-mode edge caps' floor (fearless/edge sideLimits floor, 0.4.3 L1
-- item 4) while an oncoming car is met or a narrow road's stop is made for
-- one: the own side keeps at least its lane's centre where the edge is
-- untested (a bad record within the body's reach still limits it); nil
-- otherwise (today's caps).
function VEH.edgeFloor()
  local m = st.laneMeet
  if not (VEH.meetOnc(m) or st.narrowStop or st.narrowSqueeze) then return nil end
  return {rhd = st.rhd == true, halfWidth = halfWidth()}
end

-- The meeting zone (0.4.3 5e item 1) ahead of the car: from, to (m from the
-- rear axle) around the meeting with m (lanemode's record) at the car's
-- speed and at vr (the cap speed, at least narrowMeet and at most the
-- current speed when it exceeds narrowMeet), both half lengths and CAP_PAST beyond. Used by the meeting cap
-- and by the run extra's opening (VEH.meetZone).
function VEH.meetRange(m, vr, v)
  local nm = VEH.style().narrowMeet or 8
  vr = num(vr) and max(nm, min(vr, v or vr)) or nm
  local vO = m.class == "oncoming" and num(m.vO) and m.vO or 0
  local half = ((st.dims and st.dims.front + st.dims.rear) or 4.5) / 2 + (m.len or 4.5) / 2
  local a, z = max(m.gap or 0, 0) * vr / max(vr + vO, VEH.LM.CLOSE_MIN), m.ds
  return min(a, z) - half - VEH.CAP_PAST, max(a, z) + half + VEH.CAP_PAST
end

-- Whether the driving path predates the meeting zone (0.4.3 5e): a run
-- extra on the own side, a meeting or a narrow stop live (VEH.edgeFloor)
-- and the path's lane bounds built without them (laneKey "|f"; the rebuild
-- follows in VEH.laneStep): its own side lies at the extra's bound, which
-- the zone takes off, so no meeting decision (narrowStop's stop, meetStep's
-- strip record) is made on it; at most ZONE_WAIT_S (a build that does not
-- come: decided on what is there).
VEH.ZONE_WAIT_S = 0.5
function VEH.zonePending()
  local run, key = st.edgeRun, st.path and st.path.laneKey
  local e = run and run.extra and run.extra[st.rhd == true and "left" or "right"]
  if not (num(e) and e > 0 and type(key) == "string" and VEH.edgeFloor()) or key:find("|f", 1, true) then
    st.zoneWaitT = nil
    return false
  end
  st.zoneWaitT = st.zoneWaitT or st.t
  return st.t - st.zoneWaitT < VEH.ZONE_WAIT_S
end

-- The samples (s on st.path, pr: the car's place there) a narrow meeting's
-- room is read on while the meeting zone opens the run's extra (0.4.3 5e,
-- VEH.meetZone): the zone; nil otherwise (the whole narrow stretch to the
-- meeting, as before). Before the zone the car meets nobody, and there the
-- bound keeps the extra (CENTRE floor: a room never fitting).
function VEH.roomZone(pr)
  local run = st.edgeRun
  local e = run and run.extra and run.extra[st.rhd == true and "left" or "right"]
  if not (num(e) and e > 0 and pr and num(pr.s)) then return nil end
  return VEH.zoneOn(st.path, pr.s)
end

-- The speed the meeting zone is driven at (laneCapsStep's cap for the met
-- car: st.meetCap, or squeezeV under a squeeze), nil without one.
function VEH.meetZoneV()
  local m, mc, sq = st.laneMeet, st.meetCap, st.narrowSqueeze
  local v = mc and m and mc.id == m.id and num(mc.v) and mc.v or nil
  if sq and m and sq.id == m.id then v = min(v or math.huge, VEH.style().squeezeV or 3) end
  local sl = st.narrowSlow
  if sl and m and sl.id == m.id then v = min(v or math.huge, VEH.narrowSlowV()) end
  return v
end

-- The meeting zone on a window anchored by a (anchorFor; its carS, or
-- fromS: the rear axle's s there): sA, sZ on the window's own s while
-- VEH.edgeFloor() holds, else nil. A meeting live (lanemode's record): its
-- VEH.meetRange at the zone's speed, moved by the car since it was seen; a
-- narrow stop or squeeze without one (lanemode's hold): from the car to
-- the track's far end. A narrow stop's zone reaches back to the car (it
-- waits at its edge, the oncoming car passes on the rest of the road).
function VEH.meetZone(a)
  local base = a and (num(a.carS) and a.carS or a.fromS)
  if not (num(base) and VEH.edgeFloor()) then return nil end
  local m, ns, sq = st.laneMeet, st.narrowStop, st.narrowSqueeze
  local rear = st.dims and st.dims.rear or 2
  local sA, sZ = nil, nil
  if m and num(m.ds) then
    local k = kinematics()
    local v = k and num(k.u) and max(k.u, 0) or 0
    local moved = v * (st.t - (m.t or st.t))
    sA, sZ = VEH.meetRange(m, VEH.meetZoneV(), v)
    sA, sZ = sA - moved, sZ - moved
  else
    local id = (ns and ns.id) or (sq and sq.id)
    local tr = id ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[id]
    if not (tr and num(tr.ds)) then return nil end
    local half = (num(tr.len) and tr.len or 4.5) / 2
    sA, sZ = -rear - VEH.CAP_PAST, max(tr.ds, 0) + half + VEH.CAP_PAST
  end
  -- (a narrow stop waits at its edge, the oncoming car passes on the rest
  -- of the road; a narrow meeting's line moves to its edge from the car on,
  -- 0.4.3 5e case D: from the extra's CENTRE floor up to a zone that comes
  -- closer as the speeds change, the line no longer reached the strip)
  if ns or (m and m.narrow) then sA = min(sA, -rear - VEH.CAP_PAST) end
  return base + sA, base + sZ
end

-- path's offset from its raw route (fearless/path dev) at arc length s;
-- nil beyond its ends.
function VEH.devAtS(path, s)
  local pts = path and path.pts
  local n = pts and #pts or 0
  if n < 2 or not num(s) or s < pts[1].s or s > pts[n].s then return nil end
  local lo, hi = 1, n
  while hi - lo > 1 do
    local mid = math.floor((lo + hi) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid end
  end
  return devAt(path, {i = lo, s = s})
end

-- During lane entry, hold the measured road offset for the meeting check
-- unless the remaining shift fits before the fronts can touch.
function VEH.meetEntryOffset(k, pr, gap, vO, half)
  -- (a running pass owns its return's line: the pass logic checks the gap)
  if not st.laneEntry or st.pass then return nil end
  if gap < -half then return nil end
  local v = max(k.u, 0)
  local t = max(gap - half, 0) / max(v + vO, VEH.LM.CLOSE_MIN)
  local d = st.dims
  local off = (d.front - d.rear) / 2
  local body = P.project(st.path, k.rx + k.fx * off, k.ry + k.fy * off, pr.i, k.z)
  local current = devAt(st.path, body) + body.lat
  local target = VEH.devAtS(st.path, body.s + v * t)
  local style = VEH.style()
  if not target or (st.laneBuild and st.laneBuild.fail) or t < VEH.LM.returnTime(target - current, style) then
    return current
  end
end

-- line.bounds' opts.entry for a window anchored by a (anchorFor): from the
-- car's place on the anchor's path into the lane, reached ENTRY_T s of
-- travel before the predicted meeting (at least the reaction distance
-- after the car; without a meeting this step: laneSight ahead). While the
-- car is on its way in (st.laneEntry) the anchor is cut to the reaction
-- distance: the window cadence's 30+ m would eat the way in. hold = the
-- anchor's end (beyond it the anchor's line must lie within the bounds).
function VEH.laneEntry(a)
  local k = kinematics()
  local path = a and a.path
  if not (k and path and path.pts and num(a.fromS) and num(a.untilS)) then return nil end
  local v = max(num(k.u) and k.u or 0, 0)
  local pr = P.project(path, k.rx, k.ry, nil, k.z)
  -- (q115) a lane change under way keeps its line to its end: started anew at each window it never came in
  local tag = VEH.laneTag()
  local rest = tag and path.laneTag == tag and path.laneEndS and path.laneEndS - pr.s or 0
  if rest > 0 then
    a.untilS = max(a.untilS, a.fromS + rest)
  elseif st.laneEntry then a.untilS = min(a.untilS, a.fromS + max(ANCHOR_STILL, v * CN.REACT))
  end
  local m, LM = st.laneMeet, VEH.LM
  local ds = m and m.ds - v * (st.t - m.t) or st.lineGate and 0
    or (st.laneL and st.laneL.sight) or LM.sight(v, VEH.style())
  local sCar = a.fromS
  -- the meeting's stretch (line: the way in never loosens its narrow
  -- samples' inner bound): from both halves and CAP_PAST before the meeting
  local half = ((st.dims and st.dims.front + st.dims.rear) or 4.5) / 2 + (m and m.len or 4.5) / 2
  local meetS = m and sCar + max(0, ds - half - VEH.CAP_PAST) or nil
  return {sCar = sCar, s = sCar + max(v * CN.REACT, ds - LM.ENTRY_T * v), v = v, hold = a.untilS, meetS = meetS,
    -- (q115) a one-way road's lane: the change's own length, whatever the distance to the cars
    change = tag and function(h) return VEH.LP.changeLength(h, v, VEH.laneA(v)) end or nil,
    cont = rest > 0, d0 = devAt(path, pr) + pr.lat, prev = function(s) return VEH.devAtS(path, pr.s + (s - sCar)) end}
end

-- After a window's build (opts: windowOpts'; why: buildWindow's failure):
-- what the lane build needs for the speed caps (st.laneBuild: h, the shift
-- into the lane; late, the way in does not fit before the meeting; short,
-- it was built with the cut anchor (st.laneEntry: else the anchor's own
-- reach, not the meeting, may be what is late); fail, the lane solve
-- failed and the centre line drives). The car is on its way in while a
-- build still needs a shift (st.laneEntry). nil for a build without the lane.
function VEH.laneBuilt(opts, why)
  if opts.lineMode ~= "lane" then
    st.laneBuild = nil
    return
  end
  local e = opts.entry
  local h = e and num(e.h) and e.h or 0
  st.laneBuild = {h = h, late = e and e.late == true, short = st.laneEntry == true, fail = why ~= nil}
  st.laneEntry = why ~= nil or h > VEH.ENTRY_DONE
  -- (q156o, Codex) the return from a pass is over once a build needs no shift: VEH.swerveStep's wait ends with it
  if not st.laneEntry then st.passOutT = nil end
end

-- Whether a corner of the own body (k: kinematics) is on the oncoming side
-- of the own lane (0.4.2 9e), measured as the lane mode measures it
-- (fearless/line laneBounds): the divider of the driving path's sample
-- (fearless/lanes divider; the centre without lane counts), on a narrow
-- sample LANE_NARROW_CROSS over the centre.
-- (all: every corner there, the body wholly past the divider; 0.4.8 fix E's recheck)
-- One point (x, y; z: the car's height) against the divider of path's
-- sample nearest it (VEH.acrossDiv's test): over (on the oncoming side) and
-- has (that sample has a real divider: narrow, or the lane counts give one;
-- false where the centre stands in for a missing divider, VEH.oppAcross),
-- the sample's index (hint: P.project's, nil: the whole path).
function VEH.divOver(path, x, y, z, rhd, hint)
  local pq = P.project(path, x, y, hint, z)
  local p = path.pts[pq.i]
  if not p then return false, false, pq.i end
  local div, has = 0, false
  if p.narrow then
    div, has = rhd and LN.LANE_NARROW_CROSS or -LN.LANE_NARROW_CROSS, true
  elseif num(p.hw) and p.hw > 0 then
    local dv = LN.divider(p.lf, p.lb, min(p.hw, LN.hwMax(p)), rhd)
    div, has = dv or 0, dv ~= nil
  end
  local o = pq.lat + devAt(path, pq)
  return (rhd and o > div) or (not rhd and o < div), has, pq.i
end

function VEH.acrossDiv(k, all)
  local d, path = st.dims, st.path
  if not (d and path and path.pts) then return false end
  local rhd = st.rhd == true
  for _, q in ipairs(EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)) do
    local o = VEH.divOver(path, q.x, q.y, k.z, rhd)
    if o and not all then return true end
    if all and not o then return false end
  end
  return all == true
end

-- The sample of path nearest world (x, y), or nil (the logs: the lane
-- bounds at the car, lane_slow's blo / bhi).
function VEH.sampleNear(path, x, y)
  local best, bd = nil, math.huge
  for _, p in ipairs(path and path.pts or {}) do
    local dd = (p.x - x) ^ 2 + (p.y - y) ^ 2
    if dd < bd then best, bd = p, dd end
  end
  return best
end

-- (0.4.7 int M4, Codex) The car a done gap pass returned behind
-- (st.laneGapBack, set by VEH.gapEaseOn; dropped by VEH.laneCapsStep with
-- another meeting, a new live pass or the build in the lane) while it
-- brakes less than GAP_BACK_LEAD_A, or nil. The ease's slot model
-- (VEH.gapLead) and then the ordinary following handle that car: the lane
-- mode's "late" slow cap for it is off (in the 60 m X-M1 queue at 15.7 m/s
-- its ~7-10 m/s cap, below that car's own speed, braked the car at
-- -9.3 m/s^2 after the done). Not while the pass is live: the slot model
-- lets the return close at ~12 m/s on the front car, and a front car
-- braking at 10 m/s^2 there is beyond any reaction (the PD "802 brakes to
-- a stop" platoon touched 802 without the cap even with a full stop wall
-- at once, tried); the cap's earlier braking is what keeps it clear.
VEH.GAP_BACK_LEAD_A = 1
function VEH.gapBackId()
  if st.pass and not st.pass.done then return nil end
  local id = st.laneGapBack
  -- (0.4.8 fix D, m1) bound to the track's generation at the done: a pooled id reappearing inherits nothing
  local tr = id ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if id ~= nil and not (tr and tr.gen == st.laneGapGen) then
    st.laneGapBack, id = nil, nil
  end
  if id ~= nil and VEH.leadBraking(id) >= VEH.GAP_BACK_LEAD_A then return nil end
  return id
end

-- (0.4.8 N2b) The late slow cap's floor on the way back behind a moving
-- lead after a pass's "back" (st.passBack, set by VEH.passEnd): the lead's
-- speed less RET_LEAD_DV, or nil (the cap as before). The slow cap reads a
-- lead as a standing car (vO 0): drive 3, 18:50:01-07, back at 22.46 m/s
-- behind 25788 at 22.26 m/s 18 m ahead, it capped 4.9 m/s with the body over
-- the divider and braked 22 -> 11.9 m/s out in the oncoming lane, no
-- oncoming car within 150 m. Only for that meeting (m: the lane meeting,
-- the lead the pass gave up), no live pass, the lead moving (RET_LEAD_V and
-- more) and braking less than GAP_BACK_LEAD_A, the own body across the
-- divider when the floor starts (slow.ret: then kept for the same slow
-- record, until the build is in the lane), and no oncoming car (or a
-- stopped one facing the car) tracked within the return's reach, max(
-- RET_ONC_MIN, RET_ONC_T at the closing speed). The following keeps the
-- car behind the lead; every other late cap (a standing car, an abort, a
-- crawling or braking lead, an oncoming car near) is as before.
VEH.RET_LEAD_DV = 1.5 -- m/s under the lead's speed
VEH.RET_LEAD_V = 5    -- m/s: a slower lead is crawling (no floor)
VEH.RET_ONC_T = 5     -- s
VEH.RET_ONC_MIN = 60  -- m
VEH.MATCH_OBS_DT = 0.5 -- s: (q132c) the longest observation interval the way back's achieved deceleration is read over
function VEH.retFloor(m, k, v, slow)
  if not VEH.retLead(m) then return nil end
  if not (slow and slow.ret and slow.id == m.id) and not VEH.acrossDiv(k) then return nil end
  if VEH.retOncNear(v) then return nil end
  return max(m.vO - VEH.RET_LEAD_DV, 0)
end

-- (q132c) The lead a pass's "back" returned behind (st.passBack), still a moving, not braking lead and no live pass: the
-- return behind it is accepted. The late slow cap reads it as a standing car (vO 0, VEH.laneCapsStep), which it is not.
function VEH.retLead(m)
  local pb = st.passBack
  if not (pb and m and pb.id == m.id and m.class == "lead" and num(m.vO)) then return false end
  if st.pass and not st.pass.done then return false end
  return m.vO >= VEH.RET_LEAD_V and VEH.leadBraking(m.id) < VEH.GAP_BACK_LEAD_A
end

-- An oncoming car (or a stopped one facing the own car) tracked within the return's reach (VEH.retFloor).
function VEH.retOncNear(v)
  local tracks = st.traffic and st.traffic.tracks or {}
  for _, tr in pairs(tracks) do
    local ds, vO = VEH.oncFacing(tr)
    if ds and ds < max(VEH.RET_ONC_MIN, (v + vO) * VEH.RET_ONC_T) then return true end
  end
  return false
end

-- A tracked car facing the own car (class "oncoming", or "stopped" facing
-- us) not yet behind the own centre by its length (VEH.retFloor's return
-- reach, VEH.oppOnc): its ds (m, centre to centre along the route) and its
-- speed towards the own car vO (m/s, >= 0), or nil.
function VEH.oncFacing(tr)
  local cs = num(tr.cosPsi) and tr.cosPsi or nil
  local facing = tr.class == "oncoming" or (tr.class == "stopped" and cs and cs < 0)
  if not (facing and num(tr.ds) and tr.ds > -(num(tr.len) and tr.len or 4.5)) then return nil end
  return tr.ds, max(-(num(tr.speed) and tr.speed or 0) * (cs or -1), 0)
end

-- (L1 measurement, docs/learning-plan.md 3 L1: no behaviour) The "opp" log:
-- the own body entering the opposing lane (any corner over the divider, as
-- VEH.acrossDiv) and leaving it (every corner back), each transition logged
-- once its new state held OPP_DEBOUNCE_T s of sim time (a corner's flick
-- logs nothing). enter {why ("pass": a committed pass not done, id its
-- plan's; "evade": an evasion, st.ev; "other"), id}, leave {why, id as at
-- the enter, dur (s from the logged enter), the nearest oncoming car then
-- (VEH.oppOnc), end (true: the run ended while in, VEH.oppEnd), nodiv (true:
-- the leave was the divider's loss, below)}. (Codex L1 review B) A logged
-- transition describes its candidate's first frame, not the debounce's
-- confirmation: the enter's t0 and the leave's sim time (dur = the leave
-- candidate's first frame - t0) and its oncoming car (VEH.oppOnc, snapshot
-- then) are that frame's (a 1.1 s return read onc_t 0.9 at the confirmation).
-- Only where a real divider is (VEH.divOver's has at some corner) does an
-- enter count: out, a stretch without one (one-way, no lane counts) logs
-- nothing. (Codex L1 review C) In, losing the divider for the debounce time
-- logs the leave with nodiv = true (an "in" held over a one-way stretch
-- summed its whole length): the leave's candidate is any frame not in
-- (back over the divider, or no divider), nodiv its first frame's (no
-- divider then). The run's end while in logs the leave at the end's own
-- frame (end = true). st.opp = {t0, why, id} while in; st.oppCand = {t, snap,
-- nodiv} of the other state's first frame (snap: the leave's onc_* fields).
VEH.OPP_DEBOUNCE_T = 0.2 -- s
function VEH.oppAcross(k)
  local d, path = st.dims, st.path
  if not (d and path and path.pts) then return false, false end
  local rhd = st.rhd == true
  local across, has = false, false
  -- (the last frame's sample as the projections' hint on the same path: a
  -- window search per corner, not the whole path's)
  local hint = st.oppHint and st.oppHint.path == path and st.oppHint.i or nil
  for _, q in ipairs(EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)) do
    local o, h, i = VEH.divOver(path, q.x, q.y, k.z, rhd, hint)
    across, has = across or o, has or h
    hint = i or hint
  end
  st.oppHint = hint and {path = path, i = hint} or nil
  return across, has
end

function VEH.oppWhy()
  local ps = st.pass
  if ps and not ps.done then return "pass", ps.plan and ps.plan.id or ps.id end
  if st.ev then return "evade", nil end
  return "other", nil
end

-- The nearest oncoming car (VEH.oncFacing, the return's measurement) at the
-- own speed v into f: onc_id, onc_d (m, the bodies' front-to-front gap along
-- the route: ds less both half lengths; negative = alongside), onc_v
-- (closing, m/s), onc_t (s, over OPP_ONC_T_V closing). No car: f as it is.
VEH.OPP_ONC_T_V = 0.5
function VEH.oppOnc(f, v)
  local best, bds, bvO, blen = nil, nil, nil, nil
  for id, tr in pairs(st.traffic and st.traffic.tracks or {}) do
    local ds, vO = VEH.oncFacing(tr)
    if ds and (not bds or ds < bds) then best, bds, bvO, blen = id, ds, vO, num(tr.len) and tr.len or 4.5 end
  end
  if best == nil then return f end
  local d = st.dims
  local gap = bds - (d and (d.front + d.rear) / 2 or 2.25) - blen / 2
  local cl = max(num(v) and v or 0, 0) + bvO
  f.onc_id, f.onc_d, f.onc_v = best, round2(gap), round2(cl)
  if cl > VEH.OPP_ONC_T_V then f.onc_t = round2(max(gap, 0) / cl) end
  return f
end

-- The leave: cand's first frame's time and oncoming car (a confirmed
-- candidate, VEH.oppStep), or now's (the run's end, cand nil).
function VEH.oppLeave(c, v, ended, cand)
  local o = st.opp
  st.opp, st.oppCand = nil, nil
  if not o then return end
  local f = {phase = "leave", why = o.why, id = o.id, dur = round2((cand and cand.t or st.t) - o.t0),
    ["end"] = ended or nil, nodiv = cand and cand.nodiv or nil}
  if not cand then return c.send("opp", st.runId, VEH.oppOnc(f, v)) end
  for key, x in pairs(cand.snap) do f[key] = x end
  c.send("opp", st.runId, f)
  local dec = st.passDecisionReturn
  if not dec or cand.t > dec.ended then dec = st.passDecision end
  if dec and dec.started and cand.t >= dec.started then
    dec.oncT = f.onc_t
  end
end

-- Once per frame from M.tick (k: the kinematics; one corner projection
-- round, as one VEH.acrossDiv).
function VEH.oppStep(c, k)
  if not (c and c.send and k) then return end
  st.oppV = k.u
  local across, has = VEH.oppAcross(k)
  local inside = st.opp ~= nil
  -- the other state: out -> in over a real divider; in -> back over it or no divider
  local other
  if inside then other = not (has and across) else other = has and across end
  if not other then
    st.oppCand = nil
    return
  end
  local cand = st.oppCand
  if not cand then
    cand = {t = st.t, snap = inside and VEH.oppOnc({}, k.u) or nil, nodiv = inside and not has or nil}
    st.oppCand = cand
  end
  if st.t - cand.t < VEH.OPP_DEBOUNCE_T - 1e-9 then return end
  if inside then return VEH.oppLeave(c, k.u, nil, cand) end
  st.oppCand = nil
  local why, id = VEH.oppWhy()
  st.opp = {t0 = cand.t, why = why, id = id}
  c.send("opp", st.runId, {phase = "enter", why = why, id = id})
end

-- The run's end while in: the leave with end = true (M.stopped).
function VEH.oppEnd(c)
  if st.opp and c and c.send then VEH.oppLeave(c, st.oppV, true) end
end

-- (L4a measurement, docs/learning-plan.md 3 L4) The "bend" log compares
-- the entry profile's contiguous curve limit with the observed arc.
-- The segment starts on the braking approach; arc measurements use frames
-- where the curve limit binds at the car. A change to another limiter
-- ("crest", "vehicle", "cap", etc.) for at least 0.3 s splits a bend.
-- Traffic-limited bends are not marked. The debounce also watches for
-- crests and learning loss notifications.
-- ay_max uses |yaw rate * forward speed| (k.r * k.u), as in driveStep.
-- All accumulation is private to st.bend and only feeds the event.
VEH.BEND_DEBOUNCE_T = 0.3 -- s
VEH.BEND_MIN_LEN = 5 -- m

function VEH.bendSample(pts, pr)
  if not pts then return nil end
  for i = pr.i or 1, #pts do
    local s = pts[i].s
    if not num(s) then return nil end
    -- As in SP.limAt, the first knot uses sample 1; other knots use the next sample.
    if s > pr.s or (i == 1 and s == pr.s) then return i end
  end
end

function VEH.bendPrediction(pts, prof, pr)
  if not (pts and prof and prof.lim and prof.v and num(prof.endS)) then return nil, nil end
  local first = VEH.bendSample(pts, pr)
  if not first then return nil, nil end
  local v, lastS
  for i = first, #pts do
    local s = pts[i].s
    if not num(s) or s > prof.endS or prof.lim[i] ~= "curve" then break end
    if num(prof.v[i]) then v = min(v or prof.v[i], prof.v[i]) end
    lastS = s
  end
  return v, lastS and lastS - pr.s or nil
end

function VEH.bendHeight(pts, pr)
  local a = pts and pr.i and pts[pr.i]
  local b = a and pts[pr.i + 1]
  if not (b and num(a.z) and num(b.z) and num(a.s) and num(b.s)) then return nil end
  local t = b.s > a.s and clamp((pr.s - a.s) / (b.s - a.s), 0, 1) or 0
  return a.z + (b.z - a.z) * t
end

function VEH.bendClose(c, ended)
  local b = st and st.bend
  if not b then return end
  st.bend = nil
  local f = b.fields
  if not f.s_arc then return end
  local len = b.lastS - f.s_arc
  if len < VEH.BEND_MIN_LEN or not (c and c.send) then return end
  f.brake_len = f.s_arc - f.s
  f.len, f.dur = len, b.lastT - b.t0
  f.peak_at = b.peakS and clamp((b.peakS - f.s_arc) / len, 0, 1) or nil
  f.dz = b.z0 and b.lastZ and b.lastZ - b.z0 or nil
  f.surf_n = b.surfN > 1 and b.surfN or nil
  f.slid = f.loss_n > 0 or (f.slide_max or 0) > 0
  local env = VEH.powerEnv or st.power
  if env and f.v_min and b.accel then
    f.pw = VEH.PW.accel(env, f.v_min, b.accel, b.accel / EST_SHARE, b.powerSurf or VEH.powerSurf())
  end
  f["end"] = ended
  for key, value in pairs(f) do
    if type(value) == "number" then f[key] = VEH.n2(value) end
  end
  c.send("bend", st.runId, f)
end

-- (q103 phase 2) The bend overshoot (docs/briefs/q103_level.md, "Above 100 %"). Above 100 % a drawn share of bends
-- (explore.p) asks the lateral limit's (1 + f) in the plan's bend speed (f = level's bendOver: +2 / +6 / +10 %).
-- One bend = one episode: it starts when the plan's binding limit at the car turns "curve" (the braking for a bend
-- ahead too) and ends when it has not been "curve" for BEND_OVER_END_S. The draw is once per bend (st.bendEp is the
-- bend, st.bendOver the drawn episode: {f, t0, level, id, n}). The scale lives in rebuildProfile's lateral limit only
-- (the real limit, brake, accel, the obstacle stop and every slide reaction keep the unscaled values); vlearn gets
-- `over` and drops the lateral losses of the episode before GRIP.apply (fearless_vlearn). A loss in the episode
-- (or within BEND_OVER_GRACE_S after it) pauses the draws for BEND_PAUSE_S.
VEH.BEND_OVER_END_S = 1.0
VEH.BEND_OVER_GRACE_S = 2.0
VEH.BEND_PAUSE_S = 30

-- The loss count of the run's learning (0 before the first).
function VEH.bendOverLoss()
  local lrn = LRN()
  local n, kind = 0, nil
  if lrn and lrn.lastLoss then n, kind = lrn.lastLoss(st.runId) end
  return num(n) and n or 0, kind
end

-- Whether a bend may be drawn now: the level has an overshoot, the own AI's learning can take the result, and
-- no other experiment, manoeuvre or pause is running.
function VEH.bendOverOk()
  local e = st.explore
  if not (e and num(e.p) and e.rng and VEH.LV.of(st.level).bendOver) then return false end
  if not (LRN() and st.profile and not st.frozen and (st.cap or CAP_MAX) >= CAP_MAX - 1e-9) then return false end
  if st.mode ~= "drive" or st.man or active() or st.pass then return false end
  return st.t >= (st.bendPauseT or 0)
end

function VEH.bendOverEnd(c, why)
  local o = st.bendOver
  if not o then return end
  local n = VEH.bendOverLoss()
  if n > o.n then -- (a loss this frame, not seen by the step yet)
    o.lost = true
    st.bendPauseT = max(st.bendPauseT or 0, st.t + VEH.BEND_PAUSE_S)
  end
  local lost = o.lost
  st.bendOver, st.profDirty, st.rebWhy = nil, true, "bend_over"
  st.bendLate = {n = n, t1 = st.t, id = o.id, f = o.f, level = o.level}
  if c and c.send then
    c.send("bend_over", st.runId, {f = o.f, level = o.level, phase = "end", result = lost and "loss" or "clean",
      dur = round2(st.t - o.t0), why = why})
  end
end

-- The path s of the bend the plan's speed at the car is bound by: the first sample ahead (inside the run of "curve"
-- samples at the car, the braking ramps for a bend ahead included) that the bend limit itself binds. nil: unknown.
function VEH.bendBind(pr)
  local path, prof = st.path, st.prof
  if not (path and prof and prof.lim and prof.vLimit and pr and num(pr.i)) then return nil end
  local pts = path.pts
  for i = min(max(pr.i + 1, 1), path.n), path.n do -- (SP.limAt reads the sample ahead of the car)
    if prof.lim[i] ~= "curve" then return nil end
    local vl = prof.vLimit[i]
    if num(vl) and num(prof.v[i]) and prof.v[i] >= vl - 1e-6 * max(vl, 1) then return pts[i].s end
  end
  return nil
end

-- A jump of the binding bend's s over this is another bend (inside one bend it moves by about the car's travel).
VEH.BEND_OVER_NEXT_M = 15

-- One frame: lim = what binds the plan at the car, v its speed, sB the binding bend's s (VEH.bendBind; nil unknown).
function VEH.bendOverStep(c, lim, v, sB)
  local ep, o = st.bendEp, st.bendOver
  local n = VEH.bendOverLoss()
  if o and n > o.n then
    o.lost, o.n = true, n
    st.bendPauseT = max(st.bendPauseT or 0, st.t + VEH.BEND_PAUSE_S)
  end
  local late = st.bendLate
  if late then
    if st.t - late.t1 > VEH.BEND_OVER_GRACE_S then
      st.bendLate = nil
    elseif n > late.n then
      -- a slide_lost that arrives after the bend: the episode counts as a loss for the pause
      late.n = n
      st.bendPauseT = max(st.bendPauseT or 0, st.t + VEH.BEND_PAUSE_S)
      if c and c.send then c.send("bend_over", st.runId, {f = late.f, level = late.level, phase = "late_loss"}) end
    end
  end
  if o and (st.mode ~= "drive" or st.man or active() or st.pass) then
    VEH.bendOverEnd(c, "mode")
    o = nil
  end
  if lim == "curve" and st.mode == "drive" and not st.man then
    -- the braking for the next bend keeps lim == "curve" on the straight between: a new binding bend is a new bend,
    -- with its own draw (the episode of the old one ends here)
    if ep and sB and ep.sB and sB > ep.sB + VEH.BEND_OVER_NEXT_M then
      if o then VEH.bendOverEnd(c, "next_bend") o = nil end
      st.bendEp, ep = nil, nil
    end
    if ep then
      ep.offT = nil
      if sB then ep.sB = sB end
    else
      st.bendEp = {t0 = st.t, sB = sB}
      if VEH.bendOverOk() and st.explore.rng() < st.explore.p then
        st.bendOverN = (st.bendOverN or 0) + 1
        o = {f = VEH.LV.of(st.level).bendOver, t0 = st.t, level = st.level, id = st.bendOverN, n = n}
        st.bendOver, st.profDirty, st.rebWhy = o, true, "bend_over"
        if c and c.send then
          c.send("bend_over", st.runId, {f = o.f, level = o.level, v = round2(v or 0), phase = "start"})
        end
      end
    end
  elseif ep then
    ep.offT = ep.offT or st.t
    if st.t - ep.offT >= VEH.BEND_OVER_END_S - 1e-9 then
      st.bendEp = nil
      VEH.bendOverEnd(c, "bend_end")
    end
  end
end

function VEH.bendStep(c, k, dt, pr, now)
  if not (st and st.mode == "drive" and not st.man and num(dt) and dt > 0 and c and c.send) then return end
  local p, b = st.plan or {}, st.bend
  local curved = p.lim == "curve"
  local s = pr and num(pr.s) and pr.s or nil
  if not b and not (curved and s) then return end
  local pts = st.path and st.path.pts
  local lrn = LRN()
  local count, kind, why
  if lrn and lrn.lastLoss then count, kind, why = lrn.lastLoss(st.runId) end
  if not b then
    local vPred, lenPred = VEH.bendPrediction(pts, st.prof, pr)
    b = {lossCount = num(count) and count or 0, surfaces = {}, surfN = 0, path = st.path, offset = 0,
      accel = now and num(now.accel) and now.accel or nil,
      fields = {s = s, surf = p.surf, v_pred = vPred, s_pred_len = lenPred, crest = false, loss_n = 0, probe_n = 0,
        loss_why = {}, kl = p.kl, conf = p.c, lat_lim = now and now.lat or nil}}
    st.bend = b
  end
  local f = b.fields
  if p.lim == "crest" then f.crest = true end
  if num(count) and count > b.lossCount then
    -- Only the latest kind and reason are available. Attribute the whole
    -- increase to that kind and record the reason once for a loss.
    local increase = count - b.lossCount
    if kind == "loss" then
      f.loss_n = f.loss_n + increase
      if type(why) == "string" then f.loss_why[#f.loss_why + 1] = why end
    elseif kind == "probe_abort" then
      f.probe_n = f.probe_n + increase
    end
    b.lossCount = count
  end
  if not curved then
    b.offT = b.offT or st.t
    if st.t - b.offT >= VEH.BEND_DEBOUNCE_T - 1e-9 then VEH.bendClose(c) end
    return
  end
  b.offT = nil
  if not s then return end
  if type(p.surf) == "string" and not b.surfaces[p.surf] then
    b.surfaces[p.surf], b.surfN = true, b.surfN + 1
  end
  -- A rebuilt route window can reset s. Map this frame onto the old
  -- window before measuring further along the new one.
  if b.path ~= st.path and b.path and b.path.pts and b.path.n and k and num(k.rx) and num(k.ry) then
    local old = P.project(b.path, k.rx, k.ry, b.hint, k.z)
    b.offset = b.offset + old.s - s
  end
  b.path, b.hint = st.path, pr.i
  if num(p.v) then f.v_plan_min = min(f.v_plan_min or p.v, p.v) end
  if num(p.slide) then f.slide_max = max(f.slide_max or p.slide, p.slide) end
  local j = VEH.bendSample(pts, pr)
  local prof = st.prof
  local v = j and prof and prof.v and prof.v[j]
  local limit = j and prof and prof.vLimit and prof.vLimit[j]
  local u = k and num(k.u) and k.u or nil
  if not (num(v) and num(limit)) then return end
  -- (only before the first arc frame: a tightening arc's own ramp to its
  -- tighter part stays in the arc)
  if not f.s_arc and v < limit - 0.05 then
    if u then f.v_app_max = max(f.v_app_max or u, u) end
    return
  end
  local curvature = VEH.lineK(st.path, pr)
  if curvature then curvature = abs(curvature) end
  b.lastS, b.lastT, b.lastZ = s + b.offset, st.t, VEH.bendHeight(pts, pr)
  if not f.s_arc then
    f.s_arc, f.v_entry, f.k_in = b.lastS, u, curvature
    b.t0, b.z0 = b.lastT, b.lastZ
  end
  f.k_out = curvature
  if curvature and (not f.k_max or curvature > f.k_max) then
    f.k_max, b.peakS = curvature, b.lastS
  end
  if u then
    f.v_min, f.v_max = min(f.v_min or u, u), max(f.v_max or u, u)
    if num(k.r) then f.ay_max = max(f.ay_max or 0, abs(k.r * u)) end
  end
  if num(st.betaR) then f.beta_max = max(f.beta_max or 0, math.deg(abs(st.betaR))) end
end

function VEH.bendEnd(c)
  VEH.bendClose(c, true)
end

-- The lane mode's speed caps for the profile (decisions 3, 4): a slow cap
-- (fearless/lanemode slowCap) up to CAP_PAST beyond the meeting when the
-- way into the lane is late or its solve failed (never the old line across
-- the oncoming car at full speed), kept at its lowest for the same meeting;
-- style.narrowMeet about meeting an oncoming car on a narrow two-way road
-- (no other class: a lead or a stopped car gets no meeting cap). A meeting with
-- a car holding its lane (0.4.3 L1, VEH.meetBodyGap: the bodies' gap at t
-- 0 beside it), narrow or not: the gap grades the cap from narrowMeet to
-- meetFastV at meetFreeGap, then toward meetFreeV until the meeting is free
-- at meetFreeGapHi. On a narrow road no late slow cap with enough room:
-- the car meets it in its own lane. A failed solve keeps its cap.
-- Logs meet_cap (VEH.meetCapLog). Stored as
-- ranges ahead of the car (st.laneCaps: {list, t, v}); rebuildProfile
-- places them on the profile's path (st.laneCapsAt). Logs lane_slow.
VEH.LANE_AFTER_PASS = 6 -- s
function VEH.laneCapsStep(c, k)
  local m, b, LM = st.laneMeet, st.laneBuild, VEH.LM
  local v = max(k.u, 0)
  local list = {}
  if st.pass and not st.pass.done then st.passLastT = st.t end
  local after = not (st.pass and not st.pass.done) and num(st.passLastT) and st.t - st.passLastT < VEH.LANE_AFTER_PASS -- (q126)
  -- (0.4.8 fix D, m1, Codex) its meeting gone: the done gap's exemption goes with it
  if st.laneGapBack ~= nil and not m then st.laneGapBack = nil end
  -- (0.4.8 N2b) the way back's lead (VEH.retFloor): gone with its meeting, a live pass or the build in the lane
  local pb = st.passBack
  if pb and (not m or m.id ~= pb.id or (st.pass and not st.pass.done)
    or (st.laneBuild and not st.laneBuild.fail and st.laneBuild.h <= VEH.ENTRY_DONE)) then
    st.passBack = nil
  end
  if m and st.laneMode == "lane" and not st.man then
    local vO = m.class == "oncoming" and m.vO or 0
    local half = ((st.dims and st.dims.front + st.dims.rear) or 4.5) / 2 + (m.len or 4.5) / 2
    local sty = VEH.style()
    local nm = sty.narrowMeet or 8
    -- (also for a moving meeting over the shoulder, st.meetLane: the gap is
    -- measured on the driving path, the strip's line once accepted; the
    -- record withheld it, 0.4.10 game log 4.12 and meet10 (1): an accepted
    -- strip, or a record started and dropped as the meeting turned narrow
    -- and wide, held a holding car's 0.84-1.1 m gap at narrowMeet's 12 m/s,
    -- the cap flapping with it. The driving path never leaves the road
    -- onto unprobed shoulder: a sample needing it, fearless/meet mneed
    -- without an accepted strip, is held on the road's own bound, so the
    -- gap there is the road line's, under 2 narrowSpare until the strip
    -- is accepted)
    local gapB = m.class == "oncoming" and VEH.meetGapFor(m, k, half, sty, nm, v) or nil
    local heldGap = VEH.meetGapHeld(m, gapB, sty)
    local gapCap = m.narrow and not gapB and nm or VEH.meetCapV(heldGap, sty, nm)
    local free = gapCap == nil
    -- (the late slow cap's room: a narrow road's meeting only)
    -- (q126: on any road after a pass. Coming back from a pass the line is in the lane well before the car is met; the cap fell
    -- with the distance, 40 -> 23 m/s for a car 157 m away, PC log 7.12. 22:26)
    local roomy = (m.narrow or after) and gapB and num(sty.narrowSpare) and gapB >= 2 * sty.narrowSpare
    -- (0.4.7 int M4, Codex: no "late" slow cap for a done gap pass's front
    -- car, VEH.gapBackId; a failed solve keeps its cap)
    local ps = st.pass
    if st.laneGapBack ~= nil and (st.laneGapBack ~= m.id or (ps and not ps.done)
      or (b and not b.fail and b.h <= VEH.ENTRY_DONE)) then
      st.laneGapBack = nil
    end
    local back = m.id ~= nil and m.id == VEH.gapBackId() and not (b and b.fail)
    -- (q132c) the way back behind a moving lead with an oncoming car near: no stopped-obstacle cap for that car (the
    -- body is out in the oncoming lane, braking under the lead's speed only lengthens the stay; the return's gap is the
    -- following limit's, leadStop's and the guard's). Under VEH.retFloor's own reach the cap is floored as before.
    if not back and not (b and b.fail) and VEH.retLead(m) and VEH.acrossDiv(k) and VEH.retOncNear(v) then back = true end
    local slow = st.laneSlow
    if slow and (slow.id ~= m.id or not b or (not b.fail and b.h <= VEH.ENTRY_DONE) or (roomy and not b.fail)
      or back) then
      slow, st.laneSlow = nil, nil -- another meeting, or in the lane: the cap has done its work
    end
    local want = b and (b.fail or (not back and not roomy and b.late and b.short and b.h > VEH.ENTRY_DONE))
    if want or slow then
      -- the fastest speed the way in fits at (searched from the top speed:
      -- the car's own speed would ratchet the cap down as it slows), kept
      -- for the meeting until a build is in the lane
      local h = b and (b.fail and max(b.h, 1) or b.h) or slow.h
      local vc, ok = LM.slowCap(h, m.gap, vO, V_MAX)
      -- none past a held parked car's crossing, nor with a corner over the
      -- divider when even the floor does not fit the way in (0.4.2 9e):
      -- braking there only lengthens the stay on the oncoming lane, the way
      -- back into the lane is the escape. A cap that fits applies, across
      -- or not (e.g. a full-road line on a bend's inside).
      local R = st.reserve
      if (R and R.held and (R.crossed or R.late)) or (not ok and VEH.acrossDiv(k)) then
        if st.laneSlowSkip ~= m.id then
          st.laneSlowSkip = m.id
          c.send("lane_slow", st.runId, {id = m.id, skip = "across", meetS = round2(m.ds), v = round2(v)})
        end
        slow, st.laneSlow = nil, nil
      else
        -- (0.4.8 N2b) back behind a moving lead after a pass's "back": not under its speed (VEH.retFloor)
        local fl = VEH.retFloor(m, k, v, slow)
        -- (q126) nor, after a pass, under the speed of any lead that drives on ahead (3.5 m/s behind one at 20, 22:28)
        if after and not b.fail and m.class == "lead" and num(m.vO) and m.vO >= VEH.RET_LEAD_V and VEH.leadBraking(m.id) < VEH.GAP_BACK_LEAD_A then
          fl = max(fl or 0, m.vO - VEH.RET_LEAD_DV)
        end
        local vc0 = vc
        if fl and fl > vc then vc = fl end
        if not slow or (fl and not slow.ret) then
          local q = VEH.sampleNear(st.path, k.rx, k.ry)
          c.send("lane_slow", st.runId, {id = m.id, vcap = round2(vc), meetS = round2(m.ds), h = round2(h),
            why = b.fail and "solve_fail" or "late", v = round2(v), blo = q and num(q.blo) and round2(q.blo) or nil,
            bhi = q and num(q.bhi) and round2(q.bhi) or nil, vRet = fl and round2(fl) or nil,
            vSlow = fl and round2(vc0) or nil})
        end
        slow = {id = m.id, vc = vc, h = h, ok = ok, ret = fl ~= nil or nil}
        st.laneSlow = slow
      end
    end
    if slow then list[#list + 1] = {-1, m.ds + VEH.CAP_PAST, slow.vc, slow = m.id} end
    -- (an oncoming car's only, 0.4.3 L3: the lane mode's meeting with a lead
    -- on a narrow road put narrowMeet around it, following and the pass's
    -- gain test then read 12 m/s)
    local vm = nil
    local graded = m.class == "oncoming" and (m.narrow or heldGap) and gapCap ~= nil
    -- (0.4.3 5e item 2: the meeting's line on the verge the run extra kept it
    -- off, VEH.meetVerge: at most narrowMeet until the gap frees the cap;
    -- item 4: the squeeze beside a car standing still, VEH.narrowStill:
    -- squeezeV over the same range)
    local verge = m.class == "oncoming" and not free and VEH.meetVerge(k)
    local sq = st.narrowSqueeze
    local sqV = ((sq and sq.id == m.id) or (VEH.meetOnc(m) and not (m.class == "oncoming" and num(m.vO)
      and m.vO >= VEH.MEET_MOVE_V) and VEH.meetStripKeep(m))) and (sty.squeezeV or 3) or nil
    local sl = st.narrowSlow
    local slV = sl and sl.id == m.id and VEH.narrowSlowV() or nil
    local src = nil
    -- (q109) data mode's meeting draw (VEH.exploreDraw): "go" drops the graded cap and keeps the
    -- verge, squeeze and slow pass caps; the rule's own view (graded: "slow") goes to the meeting log
    local explore = m.class == "oncoming" and (graded or verge or sqV or slV)
      and VEH.meetExplore(m.id, VEH.trackGen(m.id)) or nil
    if st.explore and m.class == "oncoming" then VEH.meetRuleNote(m.id, VEH.trackGen(m.id), "graded", graded and true or false) end
    local gradedOn = graded and not (explore and explore.act == "go")
    if gradedOn or verge or sqV or slV then
      vm = gradedOn and gapCap or nm
      -- (self-tune (a)) the cap's source for meet_sample's bind (VEH.meetBind):
      -- gap (the free-gap curve above narrowMeet), gap_lo (a holding car's gap
      -- under 2 narrowSpare: narrowMeet), narrow (no holding car: narrowMeet),
      -- verge or squeeze (their own caps lower)
      src = gradedOn and ((gapB or not m.narrow) and (vm > nm and "gap" or "gap_lo") or "narrow")
        or (verge and "verge") or "squeeze"
      if verge and vm > nm then src = "verge" end
      if verge then vm = min(vm, nm) end
      if sqV and sqV < vm then src = "squeeze" end
      if sqV then vm = min(vm, sqV) end
      -- (q78: a slow pass instead of a narrow stop, st.narrowSlow, over the same range)
      if slV and slV < vm then src, vm = "squeeze", slV end
      local a, z = VEH.meetRange(m, vm, v)
      -- (the verge cap covers the opened zone to its end, and from its start
      -- when that start is bound to the route (from the car: the meeting's
      -- range, a cap from the car changed case D to a contact), on the
      -- driving line's s: the line keeps the built zone until it is
      -- renewed, VEH.zoneSig / VEH.zoneOn; Codex 5e/5f #5 and its re-review)
      local pc = verge and st.path and P.project(st.path, k.rx, k.ry, nil, k.z)
      local za, zz = VEH.zoneOn(st.path, pc and pc.s)
      if verge and za and st.zoneB.a then a = min(a, za - pc.s) end
      if verge and zz then z = max(z, zz - pc.s) end
      list[#list + 1] = {a, z, vm, sq = sqV and m.id or nil}
    end
    VEH.meetCapLog(c, m, vm, free and gapB or heldGap, free and not sqV, src)
    -- (q140a) a swerve whose shift cannot be made at the speed before the bodies meet
    local sc = st.swerve and st.swerve.id == m.id and VEH.swerveCap(k) or nil
    if sc then
      local sm = st.swerve.m
      local vmv = max(v, 0)
      list[#list + 1] = {-1, max(sm.gap * vmv / max(vmv + (sm.vO or 0), VEH.LM.CLOSE_MIN), sm.ds) + half + VEH.CAP_PAST, sc, sw = m.id}
    end
  else
    st.laneSlow, st.meetGapHold = nil, nil
    VEH.meetCapLog(c, nil)
  end
  -- (q86) Keep a cap beside the car being passed when the meeting pick moves on.
  if st.laneMode == "lane" and not st.man then
    if st.narrowSqueeze then VEH.addKeptMeetCap(list, st.narrowSqueeze, m, k, VEH.style().squeezeV or 3, true) end
    if st.narrowSlow then VEH.addKeptMeetCap(list, st.narrowSlow, m, k, VEH.narrowSlowV()) end
  end
  local old = st.laneCaps and st.laneCaps.list or {}
  local same = #old == #list
  for i = 1, same and #list or 0 do
    local o, n = old[i], list[i]
    -- the ranges are ahead of the car: compare them where the car is now
    local moved = (st.t - st.laneCaps.t) * st.laneCaps.v
    -- (and the car a squeeze range is for, cp.sq: one re-tagged to another
    -- car replaces the list, VEH.committed drops only its own car's)
    if abs(o[1] - moved - n[1]) > VEH.CAP_MOVE or abs(o[2] - moved - n[2]) > VEH.CAP_MOVE or abs(o[3] - n[3]) > 0.1
      or o.sq ~= n.sq then
      same = false
    end
  end
  if same then return end
  st.laneCaps = #list > 0 and {list = list, t = st.t, v = v} or nil
  st.profDirty = true
end

function VEH.addKeptMeetCap(list, kept, m, k, v, squeeze)
  if (m and kept.id == m.id) or not st.path then return end
  local tracks = st.traffic and st.traffic.tracks
  local tr = tracks and tracks[kept.id]
  if not (tr and (kept.gen == nil or kept.gen == tr.gen) and num(tr.x) and num(tr.y)) then return end
  local pr = P.project(st.path, k.rx, k.ry, nil, k.z)
  if not (pr and num(pr.s)) or VEH.meetPassed(tr, pr, true) then return end
  local car = P.project(st.path, tr.x, tr.y, nil, tr.z)
  if not (car and num(car.s)) then return end
  local ds = car.s - pr.s
  local half = (num(tr.len) and tr.len or 4.5) / 2
  list[#list + 1] = {ds - half, ds + half + VEH.CAP_PAST, v, sq = squeeze and kept.id or nil}
end

-- Whether the live meeting's own line uses the verge the run's mixed-
-- contact extra kept it off (0.4.3 5e item 2; VEH.meetZone opened it): on
-- the driving path within the meeting zone a sample's line (p.dev) lies
-- beyond the own bound the extra would have given (its magnitude less the
-- extra, at least line.CENTRE) by more than VERGE_TOL. false without a run
-- extra on the own side (the common case: today's meeting, no cap).
VEH.VERGE_TOL = 0.05
function VEH.meetVerge(k)
  local run, path = st.edgeRun, st.path
  local own = st.rhd == true and "left" or "right"
  local e = run and run.extra and run.extra[own]
  if not (num(e) and e > 0 and path and path.pts and k) then return false end
  local pr = P.project(path, k.rx, k.ry, nil, k.z)
  local zA, zZ = VEH.zoneOn(path, pr and pr.s)
  if not zA then return false end
  for _, p in ipairs(path.pts) do
    if p.s > zZ then break end
    local b = own == "left" and p.blo or p.bhi
    if p.s >= zA and num(b) and num(p.dev) then
      local would = max(abs(b) - e, LN.CENTRE)
      if (own == "left" and p.dev < -would - VEH.VERGE_TOL) or (own == "right" and p.dev > would + VEH.VERGE_TOL) then
        return true, p.s
      end
    end
  end
  return false
end

-- The meeting cap rises in two linear ramps as the body gap widens.
function VEH.meetCapV(g, sty, nm)
  if not num(g) then return nm end
  local lo, mid, vf = num(sty.narrowSpare) and 2 * sty.narrowSpare, sty.meetFreeGap, sty.meetFastV
  local hi = sty.meetFreeGapHi or mid
  if num(hi) and g >= hi then return nil end
  if not (lo and num(mid) and num(vf) and mid > lo and g >= lo) then return nm end
  if g < mid then return nm + (g - lo) / (mid - lo) * (vf - nm) end
  local freeV = num(sty.meetFreeV) and sty.meetFreeV or vf
  return vf + (g - mid) / (hi - mid) * (freeV - vf)
end

-- Use the applied cap's range as the starting point. A tighter cap can
-- move the meeting closer, so check the newly included path before using
-- it. The narrowMeet range covers any remaining closer meeting points.
VEH.MEET_GAP_CHECKS = 3
function VEH.meetGapFor(m, k, half, sty, nm, v)
  local cap = st.meetCap
  local vr = cap and cap.id == m.id and cap.gen == VEH.trackGen(m.id) and cap.v or v
  vr = max(nm, min(vr, v))
  for _ = 1, VEH.MEET_GAP_CHECKS do
    local gap = VEH.meetBodyGap(m, k, vr, half)
    if not gap then return nil end
    local nextV = VEH.meetCapV(gap, sty, nm)
    if not nextV or nextV >= vr then return gap end
    vr = nextV
  end
  return VEH.meetBodyGap(m, k, nm, half)
end

-- Tighten immediately and relax only after a sustained improvement. Keep
-- the smallest gap observed during the wait. Start a fresh wait when the
-- gap crosses the free threshold, which must hold for the full interval.
VEH.MEET_GAP_HOLD_S = 0.3
function VEH.meetGapHeld(m, gap, sty)
  local hi = sty.meetFreeGapHi or sty.meetFreeGap or math.huge
  local hold, gen = st.meetGapHold, VEH.trackGen(m.id)
  local same = hold and hold.id == m.id and hold.gen == gen
  if not num(gap) then
    if same and m.class == "oncoming" and hold.gap < hi then
      hold.raiseGap, hold.raiseT = nil, nil
      return hold.gap
    end
    st.meetGapHold = nil
    return nil
  end
  local g = min(gap, hi)
  if not same then
    st.meetGapHold = {id = m.id, gen = gen, gap = g}
    return g
  end
  if g <= hold.gap then
    hold.gap, hold.raiseGap, hold.raiseT = g, nil, nil
  else
    if not hold.raiseT or (g == hi) ~= (hold.raiseGap == hi) then
      hold.raiseGap, hold.raiseT = g, st.t
    else
      hold.raiseGap = min(hold.raiseGap, g)
    end
    if st.t - hold.raiseT >= VEH.MEET_GAP_HOLD_S - 1e-9 then
      hold.gap, hold.raiseGap, hold.raiseT = hold.raiseGap, nil, nil
    end
  end
  return hold.gap
end

-- The meeting cap's log (laneCapsStep): a meet_cap event when the cap of a
-- meeting starts, changes by more than MEET_CAP_LOG_DV or ends (free: the
-- gap held at meetFreeGapHi), and st.meetCap = {id, v, gap, src} for st.plan's
-- mcap / mgap (nil without a capped meeting) and meet_sample's bind (src:
-- laneCapsStep's cap source). m nil: no meeting.
VEH.MEET_CAP_LOG_DV = 1
function VEH.meetCapLog(c, m, vm, gapB, free, src)
  local old = st.meetCap
  local id = m and m.id
  local gen = VEH.trackGen(id)
  local explore = VEH.meetExploreLog(id, gen)
  if vm then
    if not (old and old.id == id and old.gen == gen and abs(old.logV - vm) <= VEH.MEET_CAP_LOG_DV) then
      c.send("meet_cap", st.runId, {id = id, gap = num(gapB) and round2(gapB) or nil, cap = round2(vm),
        narrow = m.narrow and true or false, meetS = round2(m.ds), explore = explore})
      st.meetCap = {id = id, gen = gen, v = vm, gap = gapB, logV = vm, src = src}
    else
      old.v, old.gap, old.src = vm, gapB, src
    end
    return
  end
  if old and old.id == id and old.gen == gen and free then
    c.send("meet_cap", st.runId, {id = id, gap = num(gapB) and round2(gapB) or nil, free = true, explore = explore})
  end
  st.meetCap = nil
end

-- The least gap (m) between the own body on the path (its dev, the own
-- half-width) and the near side of an oncoming car holding its lane
-- (VEH.meetHolds; its corners, no pads, no uncertainty) over meeting m's
-- range (the meeting at the car's speed and at vr, +- half); nil for any
-- other car, without the path there or without a lane build (st.laneBuild,
-- 0.4.3 L3: the driving path is still the full
-- road's line, e.g. its dev -0.82 on a 6.6 m road, ~0.1 m between the
-- bodies at the frame the meeting appears, although the car meets it in
-- its lane: narrowMeet braked it from 36 m/s at once). Also on an
-- accepted shoulder strip (4.12 fix) unless the line puts the own body more
-- than MEET_STRIP_OVER over the road's edge there (a 3.2 m road's strip
-- meeting at 20 m/s ended in contact when its line broke off the strip).
VEH.MEET_STRIP_OVER = 0.5 -- m -- learnable (L2b)
function VEH.meetBodyGap(m, k, vr, half)
  local tracks = st.traffic and st.traffic.tracks
  local tr = tracks and tracks[m.id]
  if not (st.laneBuild and tr and num(tr.d) and num(tr.wid) and st.path and st.dims and VEH.meetHolds(tr)) then return nil end
  local pr = P.project(st.path, k.rx, k.ry, nil, k.z)
  if not (pr and num(pr.s)) then return nil end
  local dpsi = tr.dpsi
  if num(tr.byaw) and tr.pr and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  local rhd = st.rhd == true
  local near = VEH.MT.nearSide(tr.d, num(tr.len) and tr.len or m.len or 4.5, tr.wid, dpsi, rhd)
  local a, z = VEH.meetRange(m, vr, max(k.u, 0))
  local s0, s1 = pr.s + a + VEH.CAP_PAST, pr.s + z - VEH.CAP_PAST
  local hw, gap = st.dims.halfWidth, nil
  local current = VEH.meetEntryOffset(k, pr, m.gap, m.vO or 0, half)
  local function atOffset(d)
    return rhd and near - (d + hw) or (d - hw) - near
  end
  local currentGap = current and atOffset(current) or nil
  local function at(s)
    local dev = VEH.devAtS(st.path, s)
    if not num(dev) then return end
    local g = atOffset(dev)
    gap = gap and min(gap, g) or g
  end
  at(s0)
  at(s1)
  for _, p in ipairs(st.path.pts) do
    if p.s > s1 then break end
    if p.s > s0 then
      -- (the line widened onto the accepted strip, fearless/meet mwide: the
      -- own body more than MEET_STRIP_OVER over the road's edge is a
      -- genuinely narrow road's shoulder meeting, planned at narrowMeet)
      if p.mwide and num(p.dev) and num(p.hw)
        and (rhd and -p.dev or p.dev) + hw - p.hw > VEH.MEET_STRIP_OVER then
        return currentGap
      end
      at(p.s)
    end
  end
  if currentGap then return gap and min(gap, currentGap) or currentGap end
  return gap
end

-- (0.4.19) The steering-demand cap. The speed plan reads the path ahead, the
-- steering the pursuit aim (and the tracking correction): when they disagree
-- (a window change that restarts the route at the car in a new direction, case
-- 75b: full lock for 0.8 s with the plan seeing a straight, 5.8 -> 12 m/s, a
-- demand of 27 m/s^2 against a limit of 10) the throttle must not drive the
-- car faster than its steering can use. The cap latches when the steer is at
-- full lock with the lateral demand |kCmd| v^2 near the limit (the lock
-- condition: a planned bend runs at 1.0 of the limit without lock, so a demand
-- ratio alone would shave every bend, and a yaw disturbance's transient
-- demand is the slide logic's), and releases once the demand has been under
-- SCAP.OFF of the limit for SCAP.OFF_S. It is
-- independent of the search bend's recovery (probing). It stands aside in a
-- slide (slide > 0: the countersteer's and the slide throttle's own).
VEH.SCAP = {
  LOCK = 0.95,         -- |steer| of full lock
  LOCK_DEMAND = 0.9,   -- demand / limit with a full-lock steer
  OFF = 0.7, OFF_S = 0.3, -- release: demand / limit for s
  SHARE = 0.8,         -- the capped speed's lateral demand / limit
  MIN_V = 2,           -- m/s: the creep it never goes under
  DECEL = 2,           -- m/s^2: the gentle braking above the cap (more by the excess speed, at most half the brake limit)
  AIR_LOAD_SHARE = 0.1, AIR_WHEELS = 2,
  AIR_TOTAL_SHARE = 0.25, -- (0.4.19 review) airborne: the wheels' total load under this share of the car's weight (mass * g)
}
-- Returns the capped speed while the cap holds, else nil.
function VEH.SCAP.step(dt, kCmd, steer, v, latLimit, slide)
  -- a slide is the countersteer's and the slide throttle's (SLIDE_THROTTLE: a
  -- cut worsens it): the cap neither latches nor applies, and holds its state
  if slide > 0 then return nil end
  local ak = abs(kCmd)
  if not (latLimit > 0) or ak < 1e-3 then
    st.steerCap = nil
    return nil
  end
  local ratio = ak * v * v / latLimit
  local sc = st.steerCap
  if abs(steer) >= VEH.SCAP.LOCK and ratio >= VEH.SCAP.LOCK_DEMAND then
    st.steerCap = {off = 0}
  elseif sc then
    if ratio < VEH.SCAP.OFF then
      sc.off = sc.off + dt
      if sc.off >= VEH.SCAP.OFF_S - 1e-9 then st.steerCap = nil end
    else
      sc.off = 0
    end
  end
  if not st.steerCap then return nil end
  return max(VEH.SCAP.MIN_V, sqrt(VEH.SCAP.SHARE * latLimit / ak))
end

-- The car's mass (kg) for the airborne test: the game's beam statistics, read
-- once per run (st.carMass; false = unreadable); nil when unknown.
function VEH.SCAP.mass()
  if st.carMass == nil then
    st.carMass = false
    pcall(function()
      local o = G("obj")
      local m = o:calcBeamStats().total_weight
      if num(m) and m > 0 then st.carMass = m end
    end)
  end
  return st.carMass or nil
end

-- Whether the car is in the air (0.4.19 review): the wheels' total load under
-- AIR_TOTAL_SHARE of the car's weight (mass * g) when the mass is known - a
-- crest that unloads one axle is no flight, four equally light wheels are -
-- else (no mass) all but one wheel under a tenth of the mean wheel load
-- (fearless/learn LOAD_MIN_SHARE; one wheel over a bump is no flight). The
-- wheels carrying nothing is flight either way. No wheels to read: not.
function VEH.SCAP.airborne()
  local air = false
  pcall(function()
    local loads, total = {}, 0
    for _, wd in pairs(G("wheels").wheels) do
      local l = num(wd.downForceRaw) and max(wd.downForceRaw, 0) or 0
      loads[#loads + 1], total = l, total + l
    end
    if #loads == 0 then return end
    if total <= 0 then air = true return end
    local mass = VEH.SCAP.mass()
    if mass then
      air = total < VEH.SCAP.AIR_TOTAL_SHARE * mass * GRAVITY
      return
    end
    local light = 0
    for _, l in ipairs(loads) do
      if l <= VEH.SCAP.AIR_LOAD_SHARE * total / #loads then light = light + 1 end
    end
    air = light >= max(VEH.SCAP.AIR_WHEELS, #loads - 1)
  end)
  return air
end

-- (q107) Keep the small-angle fit and measure each lock after the input settles.
VEH.CALIB_LOCK_INPUT, VEH.CALIB_LOCK_MAX_S = 0.97, 1.5
VEH.LOCK_SWEEP = true -- (off in the tests that do not ask for it: their reference times, tests/lua/env.lua)
VEH.CALIB_LOCK_PHASES = {CALIB_PHASES[1], CALIB_PHASES[2],
  {s = 1, t = VEH.CALIB_LOCK_MAX_S, lock = "lockR"}, {s = -1, t = VEH.CALIB_LOCK_MAX_S, lock = "lockL"},
  CALIB_PHASES[3]}

function VEH.lockK()
  local k = st.kLock or st.G0
  return num(k) and k > 0 and k or nil
end

function VEH.calibStep(c, dt)
  local cal = st.calib
  -- (q107) once per car: not with a known lock, nor without a profile to keep it in (every start would sweep again)
  local phases = (st.kLock or not st.profile or not VEH.LOCK_SWEEP) and CALIB_PHASES or VEH.CALIB_LOCK_PHASES
  local ph = phases[cal.i]
  cal.t = cal.t + dt
  local done = cal.t >= ph.t
  if ph.lock then
    local s = electric("steering_input")
    local d = num(s) and s * ph.s >= VEH.CALIB_LOCK_INPUT and frontAngle(st.geo)
    if d then
      cal.lockSince = cal.lockSince or cal.t
      local held = cal.t - cal.lockSince
      -- (q107) The wheels can lag behind the filtered input.
      if held >= CALIB_SAMPLE_S * 2 / 3 then
        cal.lockSum, cal.lockN = (cal.lockSum or 0) + tan(d) / st.geo.wheelbase, (cal.lockN or 0) + 1
      end
      if held >= CALIB_SAMPLE_S then cal[ph.lock], done = cal.lockSum / cal.lockN, true end
    else
      cal.lockSince, cal.lockSum, cal.lockN = nil, nil, nil
    end
  elseif ph.s ~= 0 and cal.t >= ph.t - CALIB_SAMPLE_S then
    local s, d = electric("steering_input"), frontAngle(st.geo)
    if num(s) and d then cal.samples[#cal.samples + 1] = {s = s, delta = s >= 0 and d or -d} end
  elseif ph.s == 0 and done and phases == VEH.CALIB_LOCK_PHASES and cal.t < VEH.CALIB_LOCK_MAX_S then
    local s = electric("steering_input")
    done = not num(s) or abs(s) <= 1 - VEH.CALIB_LOCK_INPUT
  end
  if done then
    cal.i, cal.t = cal.i + 1, 0
    cal.lockSince, cal.lockSum, cal.lockN = nil, nil, nil
  end
  if not phases[cal.i] then
    local g0 = C.calibrateG0(cal.samples, st.geo.wheelbase)
    st.G0 = g0 or st.G0
    st.g0Measured = g0 ~= nil
    local lock = cal.lockL and cal.lockR and min(cal.lockL, cal.lockR)
    if PR.validSteerLock(lock, st.G0) then
      st.kLock, st.lockRebuild = lock, true
      -- (q107) Profiling manoeuvres validate and record their own results.
      if not st.man and not st.frozen then PR.steerRecordG0(st.profile, st.G0, lock) end
    end
    st.mode = "drive"
    c.send("calibrated", st.runId, {g0 = st.G0, measured = g0 ~= nil, samples = #cal.samples,
      wheelbase = st.geo.wheelbase, lock = st.kLock, lockL = cal.lockL, lockR = cal.lockR})
  end
  write({steering = ph.s, throttle = 0, brake = 0, parkingbrake = 1})
end

local function driveStep(c, k, dt, r)
  if r then st.profile = type(r.profile) == "table" and r.profile or nil end
  local v = max(k.u, 0)
  -- a fall of the stopping capability re-sizes the radar's speed at once
  if stopCapStep(c, k, dt) and st.prof then st.radarV = nil end
  local g = gripCtx(st.profile)
  local now = limitsAt(g, v)
  st.lim = now
  local slide, betaR = slideWeight(k, dt)
  st.betaR = betaR
  -- a profiling move's target (fearless_vprofile) drives only while driving
  local man = st.man and st.mode == "drive" and st.man or nil
  local pr = st.mode ~= "stop_straight" and project(k) or nil
  if pr and st.endNew then VEH.endStep(pr) end
  -- what rebuilds the profile (plan.reb, 0.4.3 P): a new driving path,
  -- another dirty mark, the radar's speed re-sized, the limits moved
  local reb = pr and (not st.prof and "new" or st.profDirty and (st.rebWhy or "dirty")
    or not st.radarV and st.scanOn and "radar" or limitsMoved(g, now, v) and "limits"
    or VEH.passPower() ~= st.profPow and "power") or nil
  st.rebWhy = nil
  if reb then
    VEH.measure(c.cost, "drive_rebuild", rebuildProfile, VEH.powerCtx(frozenCtx(g)), pr.s,
      st.mode == "calib" and 0 or EDGE.rebuildV0(st.profV0, v))
  end
  st.profV0 = nil
  if st.mode == "calib" then return VEH.calibStep(c, dt) end
  if st.vehDue and pr and st.prof and st.traffic then VEH.guardStep(c, k, pr) end
  if st.aimBlend and (VEH.aimBlendBlocked() or st.t - st.aimBlend.t0 >= st.aimBlend.T
    or (st.aimBlend.curvatureLimit == "pass_back" and VEH.passBackLimitBlocked(v))) then
    st.aimBlend = nil
  end
  local steer, kCmd, vPlan, thr, brk, lim, aPlan, ff, aFF = 0, 0, 0, 0, 1, nil, nil, nil, nil
  local steerPath = 0
  if not pr then st.kCmdPrev = nil end -- (q165b) no stale request after a gap
  if pr then
    -- a manoeuvre keeps the 40 m look-ahead it was planned with (fearless/evade)
    -- (on a wide turn's band its short look-ahead, VEH.TURN_LOOK)
    local tp = VEH.blendAim(VEH.aimPoint(st.path, pr, v, active()), st.aimBlend)
    -- (q160: betaR faded out below 6 m/s, C.betaFade, in all three uses here)
    -- from the rear axle's travel direction (fearless/control pursuit beta), as
    -- the tracking correction faded out towards the top speed
    kCmd = C.pursuit({x = k.rx, y = k.ry, fx = k.fx, fy = k.fy, beta = betaR * C.trackFade(v) * C.betaFade(v)}, tp.x, tp.y)
    -- the tracking correction (fearless/control, 0.3.6 8.2): zero on the path.
    -- The course error against the tangent interpolated at pr.s (path
    -- pointAt), not project's segment direction: that one steps by ds / R at
    -- every sample, and the damping term turned the steps into a kCmd ripple
    -- of +-3 % at 38 m/s in an R 170 m bend (the recovery's demand share
    -- flickered across RECOVER_DEMAND and ended the lift after 0.07 s)
    local tg = P.pointAt(st.path, pr.s)
    kCmd = kCmd + C.trackCorrection(pr.lat, C.courseError(k.fx, k.fy, tg.tx, tg.ty, betaR * C.betaFade(v)), v)
    if VEH.crawlOn() then kCmd = VEH.crawlK(pr, v, C.courseError(k.fx, k.fy, tg.tx, tg.ty, betaR * C.betaFade(v))) end -- (q107)
    -- Limit the whole request so the tracking correction cannot catch up abruptly.
    if st.aimBlend and st.aimBlend.curvatureLimit and v > 0 then
      local cap = (st.aimBlend.lat or VEH.LANE_ENTRY_LAT) / (v * v)
      kCmd = clamp(kCmd, -cap, cap)
      -- (q165b) and its change per frame, against the request the car was already following
      -- (Codex review) measured from the previous request inside the cap, so the cap keeps priority
      kCmd = VEH.kCmdJerkLimit(kCmd, num(st.kCmdPrev) and clamp(st.kCmdPrev, -cap, cap) or nil, st.aimBlend.jerk, v, dt)
    end
    steer = C.steer(kCmd, v, k.r, {G0 = st.G0, K = st.K})
    -- M1's open steering step (the realised input still passes the rate limit)
    if man and num(man.steer) then steer = clamp(man.steer, -1, 1); kCmd = st.G0 * steer end
    st.kCmdPrev = kCmd -- (q165b) every frame, so the first limited frame is measured against what the car did
    steerPath = steer -- the path's own steer, before a slide's countersteer (the speed cap)
    if slide > 0 then
      local cs = C.counterSteer(k.u, st.slide.wf, k.r, kCmd * k.u, st.G0 * st.geo.wheelbase, st.slide.rate)
      steer = C.blendSteer(steer, cs, slide)
    end
    vPlan, aPlan = SP.at(st.path, st.prof, pr.s)
    -- past the end: keep braking firmly (an obstacle stop that had to brake hard: emergency)
    if pr.s >= st.prof.endS then aPlan = st.obsHard and -now.stop or -max(now.brake, min(st.stopA or 0, now.stop)) end
    lim = limAt(pr.s)
    if dt > 0 then VEH.bendOverStep(c, lim, v, lim == "curve" and VEH.bendBind(pr) or nil) end
    aFF = VEH.smoothFF(VEH.feedForward(pr.s, v, vPlan, aPlan, pr.i), dt, lim)
    -- Behind a moving car its stopping point moves on at about its speed vL:
    -- the planned braking towards it (a stop at a fixed point) changes the
    -- plan's speed at the car only by (1 - vL / v) of it, so the feed-forward
    -- does not brake against the following steady state (the stop stays hard).
    -- (0.4.8 fix C: not the comfort entry's ramp, rebuildProfile entry: a
    -- fixed ramp from the car's speed, braking its whole rate)
    if lim == "vehicle" and st.lead and num(aPlan) and aPlan < 0 and pr.s < st.prof.endS
      and SP.limAt(st.path, st.prof, pr.s) ~= "entry" then
      local scale = clamp(1 - st.lead.vL / max(v, 0.1), 0, 1)
      aPlan = aPlan * scale
      if num(aFF) and aFF < 0 then aFF = aFF * scale end
    end
    -- Towards a soft end moving on at vEnd (VEH.endV) the same: the ramp
    -- brakes only (1 - vEnd / v) of the plan, the plan's speed stays. Also
    -- at the profile's speed cap where the cap or the forward pass labels
    -- the car's sample: neither brakes, so a planned braking there is the
    -- soft end's ramp meeting the cap (0.4.5 PF fix 1b: radarMax with
    -- OBS_STOP_SHARE put the cap at ~62 m/s on the window's ramp, 30
    -- throttle <-> brake switches in 40 s at 30 fps, test_vown_traffic
    -- window-end cruise; below the cap a "none" sample may sit between a
    -- bend's ramps, R 25 m roundabout).
    if (lim == "window" or lim == "end" or (lim == "reach" or lim == "none") and num(st.profVMax)
      and vPlan >= st.profVMax - VEH.FF_NEAR) and num(aFF) and aFF < 0 and pr.s < st.prof.endS then
      aFF = aFF * clamp(1 - VEH.endV() / max(v, 0.1), 0, 1)
    end
  end
  -- (0.4.10 E) a confirmed obstacle's approach limit, whatever the profile's
  -- label (VEH.obsApproach): the target capped, braked along the limit's own
  -- slope, and the limit drives the obstacle pedal and the full brake below
  -- (E3 fix 1: once the car's speed or the plan's comes within OBS_BAND of
  -- the limit, the limit binds until both are OBS_BAND_OUT below it - the
  -- feed-forward at most the limit's descent as the car meets it, dv/ds * v:
  -- a plan dipping a few cm/s below the limit flipped the feed-forward from
  -- -5.5 to +2 m/s^2, 13 pedal switches in 10 s)
  st.obsV = pr and not man and st.obsStopS ~= nil and not active() and VEH.obsApproach(st.obsStopS - pr.s, now.stop)
    or nil
  if not st.obsV then
    st.obsBind = nil
  elseif vPlan > st.obsV - VEH.OBS_BAND or v > st.obsV - VEH.OBS_BAND then
    st.obsBind = true
  elseif vPlan < st.obsV - VEH.OBS_BAND_OUT and v < st.obsV - VEH.OBS_BAND_OUT then
    st.obsBind = nil
  end
  if st.obsBind then
    -- (E4) the curve the car follows (VEH.obsTarget): the limit, or above it
    -- (a late confirmation) the ramp this stop needs from the car's speed, as
    -- the profile's own late ramp (rebuildProfile) - forcing the car down to
    -- the limit braked harder than needed: a 250 m appearance at 61 m/s
    -- stopped 4 m short and stood there, a 60 m stop at 25 m/s braked near
    -- full (6.1 m/s^2) where the profile's ramp needed 5.8
    local vT, slope = VEH.obsTarget(st.obsStopS - pr.s, now.stop, v, st.obsV)
    -- its own slope with the profile above it, not the profile's ramp of a
    -- higher curve; blended over OBS_BAND below it into the profile's own
    -- feed-forward, at most the slope (no step as the plan crosses it)
    local w = clamp((vPlan - (vT - VEH.OBS_BAND)) / VEH.OBS_BAND, 0, 1)
    local below = min(num(aFF) and aFF or 0, slope)
    aFF = below + w * (slope - below)
    vPlan, lim = min(vPlan, vT), "obstacle"
  end
  -- (a stale or failing traffic picture slows the car and stops it, 0.4.4 P6)
  local picHeld = false
  if pr and not man then vPlan, aFF, picHeld = VEH.picCap(vPlan, aFF, v, dt, k) end
  if st.widenVeto then vPlan, aFF = 0, min(aFF or 0, 0) end
  -- the steering-demand cap (above): the target at most the capped speed,
  -- braking gently above it; the pedal cut below, after every full-throttle path
  local capV = pr and not man and st.mode == "drive" and VEH.SCAP.step(dt, kCmd, steerPath, v, now.lat, slide) or nil
  if not (pr and not man and st.mode == "drive") then st.steerCap = nil end
  local capCut = false
  if capV then
    if vPlan > capV then vPlan, lim = capV, "steer_cap" end
    capCut = v > capV
    if capCut then aFF = min(num(aFF) and aFF or 0, -min(max(VEH.SCAP.DECEL, v - capV), 0.5 * now.brake)) end
    if v >= capV - 0.3 then aFF = min(num(aFF) and aFF or 0, 0) end
  end
  local air = VEH.SCAP.airborne()
  local pedals
  if pr and man then vPlan, aPlan, pedals = manTarget(man, vPlan, aPlan, v) aFF = aPlan st.ffF = nil end
  local lift, liftBrake = recoverStep(dt, pr and abs(pr.lat), abs(kCmd) * v * v, now.lat, slide)
  local vg = VG()
  local shifting = vg and vg.shifting(st.runId) or false
  if pedals then
    thr, brk = pedals.thr, pedals.brk
    if lift then thr = 0 end
    if liftBrake then brk = max(brk, RECOVER_BRAKE) end
  elseif pr then
    local aReq
    -- the lift's deceleration, measured over the frames both pedals were released
    local aCoast = VEH.coastStep(k, dt, (st.lastThr or 1) <= 0 and (st.lastBrk or 1) <= 0 and slide <= 0
      and st.tcs.v >= TCS_HOLD and not lift and not liftBrake and not shifting and st.mode == "drive"
      and not st.bo)
    -- (full: the speed loop's request; a TCS cut of it counts, the car's
    -- traction-limited acceleration is its envelope, VEH.powerFull)
    VEH.measure(c.cost, "drive_power", VEH.powerStep, c, k, dt, VEH.powerFull(TCS_HOLD) and (st.lastBrk or 1) <= 0 and slide <= 0
      and not lift and not liftBrake and not shifting and st.mode == "drive" and not st.man
      and not st.vehBrake and not st.bo and abs(k.r * k.u) <= VEH.POWER_LAT)
    -- (a confirmed obstacle's stop: the pedal scaled to the stopping
    -- capability, at most BRAKE_FULL - a weak car's pedal from BRAKE_FULL
    -- lagged its plan by ~1 m/s^2 for 8 s, 0.4.5 PF fix 1b). For every car,
    -- also with ABS: scaled to the friction base (stopCap / EMERGENCY_SHARE)
    -- a car whose brakes are weaker than its friction hit the box (PF fix 6).
    -- The known cost: an ABS car brakes ~25 % above the plan and stops a few
    -- metres short of its planned gap, a close follower may not.
    local obsPedal = lim == "obstacle" and st.obsStopS ~= nil and not active() and not man
    local hold = st.tcs.v < TCS_HOLD or slide > SLIDE_HOLD or lift or shifting
    thr, brk, aReq = C.longitudinal(st.long, vPlan, aFF, v, dt,
      {aAccel = VEH.passPedal(v) or ACCEL_FULL, aBrake = obsPedal and min(BRAKE_FULL, now.stop) or BRAKE_FULL,
        aCoast = aCoast, hold = hold, -- (0.4.19 review: the vehicle guard's braking after the loop holds it too, no unwind to 0 and a surge on release)
        unwind = VEH.iUnwind(lim, aFF, hold or liftBrake or man or st.vehBrake ~= nil)})
    -- the shadow pedal model's comparison (fearless_vlearn), read only; I and a: the speed loop's (plan.ffI / ffA)
    ff = {a = aReq, thr = thr, brk = brk, I = st.long.I}
    -- (full throttle out, VEH.passFull: the integrator does not wind down
    -- while the car runs ahead of the plan)
    if not man and VEH.passFull(pr, v, vPlan, lim, aFF, abs(k.r * k.u)) then
      thr, brk = 1, 0
      st.long.I = max(st.long.I or 0, 0)
    end
    if lift then thr = 0 end
    if liftBrake then brk = max(brk, RECOVER_BRAKE) end
  end
  -- the vehicle guard's emergency braking (10.3): full brake now, the
  -- steering on the path, slipLimit's lock guard below; TRAFFIC_WAIT
  -- (10.12) holds the car where it stopped (no creeping to the profile end)
  -- (0.4.10 E) no throttle above a confirmed obstacle's approach limit,
  -- back only OBS_THR_HYST below it (E3 fix 1)
  if not st.obsV then st.obsCut = nil
  elseif v > st.obsV then st.obsCut = true
  elseif v < st.obsV - VEH.OBS_THR_HYST then st.obsCut = nil end
  if st.obsCut then thr = 0 end
  -- (0.4.19) no throttle above the steering-demand cap, nor in the air (no brake: nothing to brake on)
  if capCut or air then thr = 0 end
  if v > VEH.CRAWL_V and VEH.crawlOn() then thr = 0 end -- (q107: the loop's integral ran 0.8 m/s over after a hold)
  if st.vehBrake or st.trafficWait or picHeld or st.widenVeto then thr, brk = 0, 1 end
  -- A confirmed obstacle's stop that no longer fits with the stopping
  -- capability (a lower capability learned on the way, a late
  -- confirmation): full brake, ABS or slipLimit below keep the wheels
  -- turning (0.4.5 PF 2; an active evasion keeps its own plan).
  -- (0.4.10 E: from the real stopping distance with the reaction allowance,
  -- not tied to the profile's label - the forward pass relabelled the car's
  -- sample "none" and the full brake let go at 36 m, finding 39d). E3 fix 2:
  -- the stop point's own room (no reaction allowance: the approach limit
  -- holds that), and only for an obstacle the scan still sees - a removed
  -- one, kept confirmed ~1 s, braked fully at 31 m/s.
  st.obsFull = pr ~= nil and not man and st.obsStopS ~= nil and not active() and v > 1 and st.obsSeen ~= false
    and VEH.obsFullDue(v, st.obsStopS - pr.s, now.stop)
  if st.obsFull then thr, brk = 0, 1 end
  VEH.obsSampleStep(c, v)
  -- a shift's cut drive is no wheelspin: the coefficient holds
  local tcs = shifting and st.tcs.v or tractionCoef(k.speed, dt, thr > 0 and brk <= 0)
  st.lastReq = thr -- (the request before the TCS cut: VEH.powerFull)
  thr = thr * tcs * (1 - SLIDE_THROTTLE * slide) -- the brake is never touched
  brk = slipLimit(brk, v, dt)
  local pb
  thr, brk, pb = C.gate(thr, brk, electric("smoothShiftLogicAV") or 0, k.speed)
  -- the face-off's slow reverse back-off (0.4.4 P1b) writes the car instead
  local bSteer, bThr, bBrk, bPb = VEH.backoffStep(c, k, pr, dt, aPlan)
  if bSteer then
    steer, thr, brk, pb = bSteer, bThr, bBrk, bPb
    -- (the forward speed loop does not wind up meanwhile: it restarts clean, Codex P1b review minor)
    st.long = C.newLong()
  end
  learnSteer(k, dt, slide, betaR)
  -- the run's tracking on its own line (fearless/line trackP95): not while a
  -- manoeuvre or a countersteered slide leaves the line on purpose. The
  -- record lasts until the driving path at the car is back within the line
  -- mode's bounds (a passed constraint keeps its corridor until then,
  -- evader.prune), so the car is on its own line again when sampling
  -- resumes (0.3.6 8.4 #11: the return taken as tracking error, a p95 of
  -- 2.3 m, made every later pass "empty")
  -- (with the car's speed: a sample planned at v takes the losses measured
  -- up to about v, 0.4.3 C2). Not in VEH.trackHeld's hold after a line
  -- jump or a line-state change either.
  -- (the hold checked every frame: its burst starts when it does)
  -- (0.4.7) Nor while the car stands or crawls, the vehicle guard holds it
  -- or a junction turn record is at the car, nor for TRACK_HOLD_S after the
  -- last slow or guard frame (VEH.trackSkip): their slots are counted by
  -- reason (plan trk_skip).
  local held = VEH.trackHeld()
  local skip = VEH.trackSkip(k, pr, lim, vPlan)
  if pr and st.lineNow ~= "centre" then
    skip = (active() and "man") or (slide > 0 and "slide") or (held and "line") or skip
    if skip then LN.trackSkip(st.trackWin, dt, skip) else LN.trackSample(st.trackWin, dt, pr.lat, k.speed) end
  else
    -- (0.4.12 review 5) no sample on the centre line or without a
    -- projection, but the window's clock runs on: the kept samples age (a
    -- 70 s centre drive froze them)
    LN.trackSkip(st.trackWin, dt, skip or (pr and "centre") or "no_pr")
  end
  write({steering = steer, throttle = thr, brake = brk, parkingbrake = pb})
  st.maneuverEvading = active() ~= nil
  VEH.measure(c.cost, "drive_maneuver", VEH.maneuverSample, c, k)
  st.lastBrk, st.lastThr, st.aPlanPrev, st.aFF = brk, thr, aPlan, aFF
  -- v: the planned speed at the car, ap: the acceleration the speed loop was fed (aFF)
  st.plan = {v = vPlan, ap = num(aFF) and round2(aFF) or nil, k = kCmd, f = now.f, stopA = round2(now.stop), bte = round2(st.bte), lat_err = pr and pr.lat or nil, mode = st.mode,
    obs = st.obstacle and st.obstacle.d or nil, obs_full = st.obsFull and 1 or nil,
    obs_v = st.obsV and round2(st.obsV) or nil, tcs = math.floor(tcs * 100 + 0.5) / 100,
    slide = math.floor(slide * 100 + 0.5) / 100, beta_r = math.floor(math.deg(betaR) * 10 + 0.5) / 10, lim = lim,
    recover = lift and 1 or 0, air = air and 1 or nil, coast = st.aCoast and round2(st.aCoast) or nil, reb = reb,
    v_end = st.endM and VEH.endV() > 0 and round2(VEH.endV()) or nil,
    -- the learned steering gain: real cars' understeer K (s^2/m^2) and G0 (1/m)
    steer_k = math.floor(st.K * 1e5 + 0.5) / 1e5, g0 = math.floor(st.G0 * 1e4 + 0.5) / 1e4}
  VEH.measure(c.cost, "drive_plan_log", planLine, st.plan, pr)
  VEH.trackLog(st.plan, skip)
  -- a narrow road's passage cap and its gap (VEH.passageLog)
  VEH.passageLog(c, pr, v, now.stop)
  local pc = st.passCap
  st.plan.pcap, st.plan.pgap = pc and round2(pc.v), pc and round2(pc.gap)
  local kPath, kAt = nil, nil
  if pr then kPath, kAt = VEH.measure(c.cost, "drive_path_k", VEH.pathK, st.path, pr, v) end
  st.plan.k_path = kPath and math.floor(kPath * 1e4 + 0.5) / 1e4 or nil
  VEH.pathKLog(st.plan, kPath, kAt, pr)
  if st.traffic then
    -- the car ahead and the guard (0.4.0 10.2), only with traffic observation
    local p, ld = st.plan, st.lead
    p.veh_id, p.veh_gap, p.veh_vl = ld and ld.id, ld and round2(ld.gap), ld and round2(ld.vL)
    p.veh_wait = st.trafficWait and 1 or 0
    -- the meeting's speed cap and its bodies' gap (VEH.meetCapLog)
    local mc = st.meetCap
    p.mcap, p.mgap = mc and round2(mc.v), mc and num(mc.gap) and round2(mc.gap) or nil
    p.veh_brake = st.vehBrake and st.vehBrake.action == "brake" and 1 or 0
    p.veh_ms = math.floor((st.vehMs or 0) * 1000 + 0.5) / 1000
  end
  -- grip-learning observations (docs/v0.3.5-grip-plan.md 8 task 2): read only
  local lrn = LRN()
  if lrn then
    local aP = num(aPlan) and aPlan or 0
    VEH.measure(c.cost, "drive_learn", lrn.step, st.runId, c, {src = st.man and "profile" or "own", dt = dt, beta = betaR, slide = slide, tcs = tcs,
      latErr = pr and pr.lat or nil, latLimited = lim == "curve", rNeed = kCmd * k.u, locking = st.locking,
      jumpAge = st.jumpT and st.t - st.jumpT or nil, vPlan = vPlan, lim = lim, stop = st.stopReason,
      pathLat = kPath and kPath * v * v or nil, lineK = pr and VEH.lineK(st.path, pr) or nil,
      probeOk = probeOk(lim, v, pr, g, abs(kCmd) * v * v, now.lat),
      over = st.profOver, overId = st.profOverId, -- (the plan's own scale: also on the frame the episode ended)
      demand = {lat = abs(kCmd) * v * v, brake = max(-aP, 0), accel = max(aP, 0)},
      limit = {lat = now.lat, brake = now.brake, accel = now.accel}, profile = r and r.profile,
      frozen = r and r.profileFrozen, cap = st.cap,
      steer = {g0 = st.G0, k = st.K, kStep = st.kStep, g0Step = st.g0Step, g0Measured = st.g0Measured}, ff = ff})
    lrn.addPlan(st.plan)
  end
  -- the gears (fearless_vgear) after the learning step: its contact surface is this frame's
  if vg then
    local aP = num(aPlan) and aPlan or 0
    VEH.measure(c.cost, "drive_gear", vg.step, st.runId, c, {dt = dt, v = v, speed = k.speed, aPlan = aP, thr = bSteer and 0 or thr,
      reverse = VEH.boReverse(),
      lat = now.lat > 0 and abs(kCmd) * v * v / now.lat or 0,
      emergency = st.mode == "stop_straight" or st.obsHard or (st.obsStopS ~= nil and aP < 0)
        or (st.vehBrake ~= nil and st.vehBrake.action == "brake"), tcs = tcs < TCS_HOLD,
      -- (the back-off's R yields to an emergency, its first ask too)
      revStop = VEH.boEmerg(aP, k.u) or st.crossStop ~= nil,
      brake = now.brake, path = st.path, prof = st.prof, s = pr and pr.s, profile = st.profile, frozen = r and r.profileFrozen})
    vg.addPlan(st.plan)
  end
  if dt > 0 and st.mode == "drive" and not st.man then VEH.measure(c.cost, "drive_bend", pcall, VEH.bendStep, c, k, dt, pr, now) end
end

-- Back-end contract (vgame.lua header) ----------------------------------------------

local function window(opts)
  local w = type(opts) == "table" and opts.path
  if type(w) ~= "table" then return nil end
  w.pts = WIN.unpack(w.pts) -- the car command's flat array (fearless/window)
  WIN.unpackLanes(w.pts, w.lanes)
  WIN.unpackJunctions(w.pts, w.junctions)
  MX.unpack(w.pts, w.mats) -- (L3a-2) material extents (nil: none)
  MX.unpackShoulder(w.pts, w.smats) -- (q136) shoulder extents (nil: none: as without)
  if type(w.pts) == "table" and #w.pts >= 2 then return w end
  return nil
end

function M.check(_, opts)
  if not window(opts) then return "no_route" end
  return nil
end

-- A new driving path: the goal mapped onto it from the window, the radar
-- looks along it.
local function setDrive(path, c, why, kind, target, dist, urgent)
  VEH.jumpCheck(st.path, path, c, why, kind, target, dist, urgent)
  st.drivenLine, st.maneuverEvading = st.lineNow, active() ~= nil
  -- (E3 fix 3) a confirmed obstacle's stop point, set on the old path by
  -- obstacleStep this frame, moves onto the new one (a lane change's rebuild
  -- in the same frame: driveStep measured it from the new path's pr.s)
  local old = st.path
  if st.obsStopS and old and path and path ~= old then st.obsStopS = VEH.remapS(old, path, st.obsStopS) end
  if old and path and path ~= old then VEH.crossRemap(old, path) end
  st.path, st.hint, st.profDirty = path, nil, true
  -- the soft end's place is taken at the next drive step (VEH.endStep);
  -- the rebuild's reason for the log (plan.reb)
  st.endNew, st.rebWhy = true, "path"
  local g, win = st.goalW, st.win
  if g and win and path ~= win then
    if g >= win.length then
      g = g - win.length + path.length -- beyond the window: beyond the driving path too
    else
      local p = P.pointAt(win, g)
      g = P.project(path, p.x, p.y, nil, p.z).s
    end
  end
  st.goalS = g
  if OB() then OB().setPath(st.runId, path) end
end

-- The start anchor: the run's centre path (prev: the start's stage-1 path,
-- smooth) shifted sideways so it passes through the rear axle, the shift
-- fading out over the `ahead` m the anchor holds (a half cosine: at most
-- ~0.004 1/m for 0.76 m over 30 m); beyond it the anchor is the centre
-- path, the 0.3.6 8.1 start. Not the raw route shifted: through a noisy
-- route's nodes it zigzags, and the free line beyond the anchor carries on
-- along its last chord (on a 6 km straight at 111 m/s it ran 1.9 m to the
-- side). k: the kinematics, sRaw: the rear axle's s on the new raw window.
-- fromS = untilS: a held sample beyond the bounds (a car standing by the
-- road's edge) is left free instead of failing the line choice; carS =
-- sRaw: only behind the car is the previous line held beyond them.
local function startAnchor(prev, k, sRaw, ahead)
  if type(prev) ~= "table" or type(prev.pts) ~= "table" then return nil end
  local pr = P.project(prev, k.rx, k.ry, nil, k.z)
  local s0, lat, out = pr.s, pr.lat, {}
  for _, p in ipairs(prev.pts) do
    local t = clamp((p.s - s0) / ahead, 0, 1)
    local d = lat * 0.5 * (1 + math.cos(math.pi * t))
    out[#out + 1] = {x = p.x + d * p.ty, y = p.y - d * p.tx, z = p.z, hw = p.hw}
  end
  local path = #out >= 2 and P.build(out, {hw = PATH_HW, smoothIter = 0, smoothZIter = 0}) or nil
  return path and {path = path, untilS = sRaw + ahead, fromS = sRaw + ahead, carS = sRaw} or nil
end

-- The continuity anchor for a new window: the driving path st.path (the
-- validated path, 0.3.6 8.4 decision 2; = st.win outside an evasion) up to
-- max(ANCHOR_MIN, look-ahead + v * ANCHOR_TIME_S) beyond the rear axle's
-- place on the new (raw) window, fromS = carS = that place (fearless/path:
-- the line's anchor behind it may give way, or hold beyond the bounds);
-- nil without a window or a car position. atCar: the start anchor instead (startAnchor).
local function anchorFor(pts, atCar, reframe)
  if reframe or (not st.win and not atCar) then return nil end
  local k = kinematics()
  local raw = k and P.build(pts, {hw = PATH_HW, smoothIter = 0, smoothZIter = 0})
  if not raw then return nil end
  local pr = P.project(raw, k.rx, k.ry, nil, k.z)
  local v = max(num(k.u) and k.u or 0, 0)
  local ahead = max(ANCHOR_MIN, C.lookahead(v) + v * ANCHOR_TIME_S)
  if atCar then return startAnchor(st.win, k, pr.s, ahead) end
  if st.turnRetry and st.laneMode ~= "lane" and not VEH.turnHeld() and k.speed < PARK_SPEED then
    local a = startAnchor(st.path or st.win, k, pr.s, VEH.turnBlend())
    if a then
      a.fromS, a.untilS = a.carS, a.carS + ANCHOR_STILL
      return a
    end
  end
  return {path = st.path or st.win, untilS = pr.s + ahead, fromS = pr.s, carS = pr.s}
end

-- The line a new window's path drives and why (c: the back-end context for
-- the "line" event when that changes): "centre" in the centre mode, after a
-- failed line choice ("solve_fail") or where the road's width at the car is
-- not given ("hw_missing": fearless/line keeps the centre there), "lane"
-- for a window built in the own lane (0.4.0 10.3, path.lineMode), else "full".
local function lineState(path, why, c)
  local now = path and path.lineMode == "lane" and "lane" or st.line == "full" and "full" or "centre"
  if now ~= "centre" and why then
    now = "centre"
  elseif now == "full" and VEH.hwMissingAt(path) then
    now, why = "centre", "hw_missing"
  end
  if now ~= st.lineNow then
    -- no st.jumpT here: a new state's path is anchored at the car and moves
    -- nothing under it; a hold from the name alone hid the next 2 s of real
    -- slides, lost too (0.4.2 review 3). Learn's hold comes from the measured
    -- jump only (VEH.jumpCheck in setDrive).
    if st.lineNow and c then
      -- the lane mode (0.4.0 10.3): "traffic" with the meeting that set it,
      -- "clear" when it ends
      local m = now == "lane" and st.laneMeet or nil
      local gate = now == "lane" and st.lineGate or nil
      why = why or (gate and "sight_gate") or (now == "lane" and "traffic") or (st.lineNow == "lane" and "clear")
        or (now == "centre" and st.lineWhy) or (now == "full" and st.lineWhy == "edge_clean" and "edge_clean")
        or "restored"
      c.send("line", st.runId, {value = now, why = why, mode = st.line, win = st.seq, id = m and m.id,
        meet = m and round2(m.ds) or nil, two_way = st.twoWay and st.twoWay.id or nil,
        gate = gate and round2(gate.need), clear = gate and round2(gate.clear)})
    end
    -- (the tracking's hold, VEH.trackHeld: not a run's first state)
    if st.lineNow then st.lineT = st.t end
    st.lineNow, st.maneuverLineWhy = now, why
  end
end

-- The edge check (fearless/edge, 0.3.6 8.3) -----------------------------------

-- Whether the run's limit search may still run (decision 7): the learning
-- is there (fearless_vlearn) with a profile to learn into, the menu cap is 1.00 (probeOk's own rule) and
-- the profile is not frozen. The simplest condition that is never false
-- while a search can start; a converged bin keeps the narrowing (a little
-- room given away, never a search without its margin).
local function searching()
  return LRN() ~= nil and st.profile ~= nil and (st.cap or CAP_MAX) >= CAP_MAX - 1e-9 and not st.frozen
end

-- The probe's accepted coverage on the run's odometer (m): the odometer +
-- the accepted reach ahead of the car (fearless_vobstacle edgeResult; nil
-- before the probe's first frame), and that result.
local function edgeReach()
  local ob = OB()
  local res = ob and ob.edgeResult and ob.edgeResult(st.runId)
  return res and num(res.ahead) and (st.odo or 0) + res.ahead or nil, res
end

-- line.bounds' opts for the full road: the run's tracking (trackMin), the
-- edge map's caps, the run's extra edge margins and, while the search may
-- run, the bends' outside margin. a: the window's anchor (anchorFor), for
-- the meeting zone (VEH.meetZone, 0.4.3 5e): there the own side's run
-- extra is off (a mixed contact's margin, kept for the rest of the run, put
-- the own side of every narrow road at the CENTRE floor and turned every
-- meeting there into a stop: cases B, C, D). The edge map's probed caps
-- stay; the tracking allowance is the plan's there (speedAt: the profile's
-- vLimit carries laneCapsStep's meeting or squeeze cap over the same range).
-- meeting: the lane bounds of a met oncoming car (laneKey "|f": the edge
-- floor), whose narrow samples' own side keeps no search reserve (below).
local function edgeOpts(trackMin, a, meeting)
  local run, map = st.edgeRun, st.edgeMap
  local o = {trackMin = trackMin}
  -- the run's tracking by planned speed (0.4.3 C2)
  o.trackAt, o.speedAt = VEH.trackAtFn(true), VEH.speedAtFn()
  o.trackLocal, o.speedLocal = VEH.trackAtFn(), VEH.speedAtFn(true)
  local zA, zZ = VEH.zoneAt(a and (num(a.carS) and a.carS or a.fromS))
  if not (run and map) then return o end
  o.sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE) end
  o.edgeExtra = {left = run.extra.left, right = run.extra.right}
  local own = st.rhd == true and "left" or "right"
  local back = zA and num(run.extra[own]) and run.extra[own] > 0 and run.extra[own] or nil
  if back then
    o.edgeExtra[own] = 0
    -- (the zone as opened, on the samples' s before the line's solve:
    -- VEH.zoneLine converts it to the built line's s)
    o.zone = {a = zA, z = zZ, n = st.zoneB and st.zoneB.n}
    -- (the bounds widen and narrow at most at line.BOUND_SLOPE: the zone
    -- reaches the extra's ramp beyond both ends, else the bound narrows
    -- back inside it and the meeting's far samples close)
    local ramp = back / LN.BOUND_SLOPE
    zA, zZ = zA - ramp, zZ + ramp
  end
  local outside = nil
  if searching() then
    local kMin = PROBE_DEMAND * limit() / (PROBE_V_MAX * PROBE_V_MAX)
    -- none near a sharp corner (0.4.3 5c-B): the coming turn's apex side
    outside = function(p) return EDGE.outsideExtra(p.k, kMin, SEARCH_EXTRA, p.cnr) end
    if meeting then
      -- (0.4.6) none on the own side of a narrow two-way road's sample
      -- (line.laneBounds' p.narrow: the narrow meeting's room, narrowSpan's
      -- samples; the oncoming car's side keeps it) while an oncoming car is
      -- met: on gravel's grip nearly every bend under R ~400 m qualifies,
      -- and its outside on the own side put the own bound at the CENTRE
      -- floor beside the oncoming car, a stop per meeting (29.11.). The
      -- search stays guarded by probeOk's own room (PROBE_MARGIN to the
      -- road edge), which a car at its narrow lane's edge lacks. A wide
      -- road's meeting (lanes that fit: no narrow sample) keeps the reserve.
      -- (Per sample, not the meeting's own narrow flag: lanemode's narrowAt
      -- reads the oncoming car's place, beyond the window while it is far,
      -- and the narrow stop is made on that "lane" path's samples.)
      local base = outside
      outside = function(p)
        local l, r = base(p)
        if not p.narrow then return l, r end
        if own == "left" then return 0, r end
        return l, 0
      end
    end
    o.extraAt = outside
  end
  if back then
    -- the own side's run extra back on outside the meeting zone
    o.extraAt = function(p, i)
      p.zs = p.s
      local l, r = 0, 0
      if outside then l, r = outside(p, i) end
      l, r = num(l) and l or 0, num(r) and r or 0
      if not (num(p.s) and p.s >= zA and p.s <= zZ) then
        if own == "left" then l = l + back else r = r + back end
      end
      return l, r
    end
  end
  return o
end

-- A window's path (pts: its points; c: the back-end context, for the log):
-- the run's driving line (see the header), anchored to the current window.
-- A failed line choice (0.4.2 9a) keeps the driving path while it still
-- reaches far enough (VEH.keepOk; mayKeep: the caller can keep it, a new
-- window or a rebuild), else drives the centre line shifted to start where
-- the driving path is at the car (VEH.centreAtCar): path.build's stage-1
-- path alone is not anchored sideways, and adopting it moved the line under
-- the car by metres.
-- path.build's opts for pts (the anchor; see buildWindow), the full road's
-- bounds function (nil in centre) and the run's tracking it was given.
local function windowOpts(pts, atCar, reframe)
  local opts = {hw = PATH_HW, corridor = PATH_CORRIDOR, corridorZ = PATH_CORRIDOR_Z, anchor = anchorFor(pts, atCar, reframe)}
  local trackMin, lineFn = nil, nil
  opts.laneKey = VEH.laneKey(pts)
  if opts.laneKey ~= "off" then
    -- the own lane among traffic (0.4.0 10.3), entered from the car's place
    -- (VEH.laneEntry); opts.lineMode, opts.entry for lineState, laneBuilt;
    -- a road without two-way counts assumed two-way (0.4.2 9b), a narrow
    -- meeting's car at its edge (VEH.narrowHug)
    trackMin = LN.trackP95(st.trackWin)
    local meetF = opts.laneKey:find("|f", 1, true) and VEH.edgeFloor() or nil
    local o = edgeOpts(trackMin, opts.anchor, meetF ~= nil)
    local flo = o.sideLimit and meetF
    if flo then
      local map = st.edgeMap
      o.sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, flo) end
    end
    o.rhd, o.entry = st.rhd == true, VEH.laneEntry(opts.anchor)
    if VEH.laneTag() then
      local sh = st.laneRoad and st.laneRoad.sh
      o.lane = {i = st.lanePick.i, n = st.lanePick.n, d = st.lanePick.c, open = sh and sh.s == math.huge}
    end
    o.assumeTwoWay, o.narrowHug = st.twoWay ~= nil, opts.laneKey:sub(1, 3) == "hug"
    -- a moving meeting's corridor beside the oncoming car (VEH.meetCtx)
    o.meet = VEH.meetCtx(opts.anchor)
    o.swerve = VEH.swerveCtx(opts.anchor)
    o.oncoming, o.oncStopped = VEH.oncNear(opts.anchor)
    -- the road's own room, kerbs included, caps every lane bound (0.4.3 5d)
    o.kerbs = VEH.kerbsFn()
    lineFn = LN.bounds("lane", {halfWidth = halfWidth()}, o)
    opts.lineMode, opts.entry, opts.laneO, opts.zoneO = "lane", o.entry, o, o.zone
    -- an empty corner ahead: its span on the whole road (VEH.cornerOpenOpts)
    VEH.cornerOpenOpts(opts, pts, trackMin)
  elseif st.line == "full" then
    -- the run's measured tracking widens the allowance (never below line.TRACK)
    trackMin = LN.trackP95(st.trackWin)
    local o
    lineFn, o = VEH.fullLineFn(trackMin)
    opts.cornerArc, opts.zoneO = VEH.cornerArc(o.trackAt), o.zone
  end
  -- the full road and the centre: stage 1's corridor within a narrow road's
  -- own room (0.4.3 C1; the lane mode's bounds are its own)
  if opts.laneKey == "off" then opts.corridorAt = VEH.corridorFn() end
  return opts, lineFn, trackMin
end

-- The full road's bounds function (and its edgeOpts) for the run's tracking
-- trackMin: the full mode's, and the lane mode's on an empty corner.
-- noFlat: no L3a flat extent (VEH.kerbsFn).
function VEH.fullLineFn(trackMin, noFlat)
  local o = edgeOpts(trackMin)
  o.kerbs = VEH.kerbsFn(noFlat)
  -- An unconstrained line only gains width on the driving side.
  if not st.consFull then o.rhd = st.rhd == true end
  if o.sideLimit then
    -- a bad edge caps its side at its record, not at CENTRE (0.4.3 C2),
    -- a located face by the bound's own tracking allowance
    local map, speedAt, trackAt = st.edgeMap, o.speedAt, o.trackAt
    local car = {halfWidth = halfWidth(), track = function(p) return LN.trackAllowance(speedAt(p), p.k, trackAt) end}
    o.sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, nil, car) end
  end
  return LN.bounds("full", {halfWidth = halfWidth()}, o), o
end

-- An empty corner in the lane mode (0.4.7 d2 fix 7, customer 29.11.: the
-- "tight" junctions must be cut in time): on a corner's span (its arc,
-- tangent to tangent, and the car's length before and after it: path
-- openCorners) the line takes the whole road's bounds when no tracked
-- oncoming or crossing car can reach the span before the car has cleared it
-- + CORNER_CLEAR_T s (VEH.cornerClear); elsewhere the own lane's. The
-- window's corners (path widthMarks, the legs' nodes) are checked first, so
-- a lane window without an empty corner builds as before (no corner arc in
-- its frame). The arc's inset is the full road's (VEH.cornerArc), without
-- the car's turn records (kMax: the lane mode's turns stay as before).
-- The car's time to clear the span (VEH.clearTime, Codex review M2): the
-- planned speeds over it (st.prof on st.path, rising from the car's own
-- speed at most as the plan does), else the car's speed; at most CORNER_V
-- (the corner's speed, the profile slows to it at a sharp corner) and at
-- least CORNER_CLEAR_VMIN (a crawl or a standing car keeps the corner
-- closed: with a 3 m/s floor a car at 2.2 m/s found a span 30 m ahead clear
-- of an oncoming car 210 m away at 12 m/s, which reaches it first).
-- CORNER_CLEAR_T: the margin over that time, the oncoming car's estimate
-- (its speed held) being the riskier side; a crossing car within its
-- travel in that time + CORNER_CROSS_R m of the car's way to the span
-- closes it too.
VEH.CORNER_CLEAR_T = 2 -- s
VEH.CORNER_CLEAR_VMIN = 1 -- m/s
VEH.CORNER_CROSS_R = 20 -- m
VEH.CORNER_PRE = 25 -- m: the precheck's span beyond a corner's nodes (the arc's tangent length)
function VEH.clearTime(dist, v, k)
  local vMin, vC = VEH.CORNER_CLEAR_VMIN, VEH.CORNER_V
  local path, prof = st.path, st.prof
  local t, x = 0, 0
  local pr = path and prof and not st.profDirty and k and P.project(path, k.rx, k.ry, nil, k.z) or nil
  if pr and num(pr.s) and num(prof.endS) then
    local vp0 = SP.at(path, prof, pr.s)
    -- (1e-6: a float step that no longer moves x would loop for good)
    while x < dist - 1e-9 and pr.s + x + 1 < prof.endS - 1e-6 do
      local dx = min(2, dist - x, prof.endS - 1 - pr.s - x)
      local vp = SP.at(path, prof, pr.s + x + dx / 2)
      t = t + dx / max(min(vp, v + max(0, vp - vp0), vC), vMin)
      x = x + dx
    end
  end
  return t + max(dist - x, 0) / max(min(v, vC), vMin)
end
-- (vNow: the car's speed, default its kinematics'; dA: the conflict room's
-- start ahead of the car, the span's sA less the car's length, default 0:
-- a standing car (an oncoming one below CORNER_CLEAR_VMIN) whose body lies
-- wholly behind that start or the car's front, behind or beside it, cannot
-- reach the span from its own direction of travel and does not close it,
-- stop-047 L-M2. While a wait is on
-- the clearing time is the drive profile's from the car's place without
-- the wait's own stop, VEH.waitClearTime, L-M4.) Returns clear, the
-- closing car's id, and the exact clearing time when it was needed.
function VEH.cornerClear(dZ, vNow, dA)
  local T = st.traffic and st.traffic.tracks
  if type(T) ~= "table" then return true end
  local k = kinematics()
  local v = num(vNow) and max(vNow, 0) or k and max(k.u, 0) or 0
  local d = st.dims
  local len = d and d.front + d.rear or 4.5
  local dist = max(dZ + len, 0)
  -- (q90) A car reaching the span even at the earliest clearing time
  -- keeps it closed. Only ambiguous arrivals need the full departure
  -- profile. The launch fallback can start above CORNER_V.
  local tMin = (1 - 1e-9) * dist / max(VEH.CORNER_V, v) + VEH.CORNER_CLEAR_T
  local tC
  local function timeToClear()
    tC = tC or (st.cornerWait and VEH.waitClearTime(dist, v, k) or VEH.clearTime(dist, v, k)) + VEH.CORNER_CLEAR_T
    return tC
  end
  -- (tr.ds: from the body's centre, vtraffic's ego: the room from the
  -- front on. A car still moving keeps it closed while it is oncoming, as
  -- before: one just passing still holds the open line built then in the
  -- own lane, VEH.meetCtx, and the car joined the arc wider from its stand,
  -- corner 5: 1.24 / 1.38 vs 1.12 m when it opened as its rear passed.)
  local lo0 = max(num(dA) and dA or 0, len / 2)
  for id, tr in pairs(T) do
    local cl = tr.class
    local cs = num(tr.cosPsi) and tr.cosPsi or 1
    if (cl == "oncoming" or (cl == "stopped" and cs < 0)) and num(tr.ds) then
      local vO = max(-(num(tr.speed) and tr.speed or 0) * cs, 0)
      -- its front's distance ahead of the car at the time the car has
      -- cleared within the span, its rear not behind the room's start
      local hl = (tr.len or 4.5) / 2
      local lo = vO > VEH.CORNER_CLEAR_VMIN and -math.huge or lo0
      local front = tr.ds - hl
      if tr.ds + hl >= lo and ((vO >= 0 and front - vO * tMin <= dZ) or (vO ~= 0 and front - vO * timeToClear() <= dZ)) then
        return false, id, tC
      end
    elseif cl == "crossing" and k and num(tr.x) and num(tr.y) then
      local dist = math.sqrt((tr.x - k.rx) ^ 2 + (tr.y - k.ry) ^ 2)
      local reach = max(dZ, 0) + VEH.CORNER_CROSS_R
      local speed = num(tr.speed) and tr.speed or 0
      if (speed >= 0 and dist <= reach + speed * tMin) or (speed ~= 0 and dist <= reach + speed * timeToClear()) then
        return false, id, tC
      end
    end
  end
  return true, nil, tC
end

-- The clearing time from the car's place during a corner wait (stop-047
-- L-M4): the drive profile (grade, speed limits, the same grip: VEH.departProf)
-- built from the car's speed without the wait's own stop, its speeds over
-- dist m (at most CORNER_V), beyond the profile's end at its last speed
-- (at least CORNER_CLEAR_VMIN). A flat launch model took 6.65 s where this
-- profile, low grip ~14 % uphill, took 22.72 s. Without a plan: VEH.launchTime.
function VEH.waitClearTime(dist, v, k)
  local path = st.path
  local pr = path and st.prof and k and P.project(path, k.rx, k.ry, nil, k.z) or nil
  local prof = pr and num(pr.s) and VEH.departProf(pr.s, max(v, 0), true) or nil
  if not (prof and num(prof.endS)) then return VEH.launchTime(dist, v) end
  local vC = VEH.CORNER_V
  local t, x = 0, 0
  local u = min(max(v, 0), vC)
  while x < dist - 1e-9 and pr.s + x + 1 < prof.endS - 1e-6 do
    local dx = min(1, dist - x, prof.endS - 1 - pr.s - x)
    local u2 = min(max(SP.at(path, prof, pr.s + x + dx), 0), vC)
    t, x, u = t + 2 * dx / max(u + u2, 0.2), x + dx, u2
  end
  return t + max(dist - x, 0) / max(u, VEH.CORNER_CLEAR_VMIN)
end

-- The window's corners' arc spans (path cornerSpans) for the lane mode's
-- open-corner arc (VEH.cornerArc(trackAt, true); trackAt default the run's
-- current tracking by speed, VEH.trackAtFn(true), as the build's), kept on
-- the window's source points src while the arc's inputs stay the same (its
-- inset, its runs, the edge map and its change serial, EDGE map.ver, the
-- outer survey's too: src.cwKey; P-m1: the record count missed a merge into
-- a record); and the
-- span of widthMarks corner cr (its 2D lam range).
-- The build's open check, the wait's clearing and its opening all time a
-- corner on this one current arc (stop-047 L-M1: a 35.75 m pre-limit kept a
-- corner closed whose arc's 20.01 m limit was clear; N-M1: spans kept from
-- the window's first call ended the room 2.47 m short after the tracking
-- margin dropped, and the wait went while the build kept the corner closed).
function VEH.cornerSpan(src, cr, trackAt)
  if type(src) ~= "table" or not cr then return nil end
  local ca = VEH.cornerArc(trackAt or VEH.trackAtFn(true), true)
  local map = st.edgeMap
  local key = string.format("%.3f|%s|%s|%s|%s|%s|%s", ca.inset, tostring(ca.extIn), tostring(ca.extOut), tostring(map),
    tostring(map and map.n), tostring(map and map.ver), tostring(map and map.outer and map.outer.ver))
  if src.cwSpans == nil or src.cwKey ~= key then src.cwSpans, src.cwKey = P.cornerSpans(src, ca) or false, key end
  local best, bo = nil, 0
  for _, sp in ipairs(src.cwSpans or {}) do
    local o = min(sp.lamB, cr.hi + 1) - max(sp.lamA, cr.lo - 1)
    if num(o) and o > bo then best, bo = sp, o end
  end
  return best
end
-- (dZ, dA of corner cr for VEH.cornerClear from the car's raw s carS: the
-- span's end + the car's length, its start less it; without a span the
-- corner's last node + CORNER_PRE)
function VEH.cornerReach(src, cr, carS, trackAt)
  local sp = VEH.cornerSpan(src, cr, trackAt)
  local ext = st.dims and st.dims.front + st.dims.rear or 4.5
  if sp and num(sp.sA) and num(sp.sB) then return sp.sB + ext - carS, sp.sA - ext - carS, sp end
  return cr.hi + VEH.CORNER_PRE - carS, nil, nil
end

-- path.build's opts for the lane mode's empty corners (see above): set when
-- the window pts has a corner ahead that VEH.cornerClear finds empty.
function VEH.cornerOpenOpts(opts, pts, trackMin)
  local a = opts.anchor
  local carS = a and num(a.carS) and a.carS or 0
  local mk = P.widthMarks(pts)
  if not (mk and #mk.corners > 0) then return end
  -- (fix round A 4: the whole road's room without the L3a flat extent: the
  -- lane mode never widens onto it)
  local lineFn, o = VEH.fullLineFn(trackMin, true)
  local ext = st.dims and st.dims.front + st.dims.rear or 4.5
  local any = false
  for _, cr in ipairs(mk.corners) do
    local dZ, dA = VEH.cornerReach(pts, cr, carS, o.trackAt)
    if dZ > -ext and VEH.cornerClear(dZ, nil, dA) then any = true end
  end
  if not any then return end
  -- (0.4.10 39b) the turn records and, where its swept area is clear, the
  -- probed wide arc (VEH.turnLaneClear)
  -- (D fix 1: the swept area on the route's s from the car, the corner
  -- spans' frame; D fix 3: the window's material proof over the arc's
  -- lateral excursion, VEH.turnMatOk)
  -- (D round 3, senior: VEH.TURN_LANE_WIDE off in 0.4.10) the lane mode's
  -- arc as before 0.4.10 (no kMax, no wide arc); its turn records come from
  -- VEH.lanePlanTurns, the wide arc only in a full window
  if VEH.TURN_LANE_WIDE then
    local ca = VEH.cornerArc(o.trackAt, true, true)
    ca.wide = function(tw) return VEH.turnLaneClear(tw, carS) and VEH.turnMatOk(tw, pts) and VEH.turnWide(tw) end
    opts.cornerArc = ca
  else
    opts.cornerArc = VEH.cornerArc(o.trackAt, true)
  end
  opts.boundsOpen = lineFn
  opts.cornerOpenExt = ext
  opts.cornerOpen = function(sp)
    local dZ = sp.sB + ext - carS
    return dZ > -ext and VEH.cornerClear(dZ, nil, sp.sA - ext - carS) == true
  end
end

-- Whether a corner the window win was built open (path.corners' open)
-- is no longer clear (VEH.cornerClear) at this observation, k the car's
-- kinematics (Codex review M1 of 0.4.7: a crossing car that appeared after
-- the build left the lane key as it was and the line 3.15 m on the
-- oncoming side until the next window). The car's place on the raw
-- route's s: path's p.sr where the window has arcs.
function VEH.cornerShut(win, k)
  if not (win and type(win.corners) == "table" and k and win.pts) then return false end
  local pr = nil
  for _, sp in ipairs(win.corners) do
    -- (D fix 1) a lane window's wide turn: its swept area too (path
    -- corners' tA / tB), whether or not its span was built open
    if (sp.open == true and num(sp.sB)) or (num(sp.tA) and num(sp.tB)) then
      pr = pr or P.project(win, k.rx, k.ry, nil, k.z)
      local p, q = win.pts[pr.i], win.pts[pr.i + 1]
      local carS = pr.s
      if p and num(p.sr) then
        carS = p.sr
        if q and num(q.sr) and q.s > p.s then carS = p.sr + (pr.s - p.s) * (q.sr - p.sr) / (q.s - p.s) end
      end
      local ext = st.dims and st.dims.front + st.dims.rear or 4.5
      if sp.open == true and num(sp.sB) then
        local dZ = sp.sB + ext - carS
        if dZ > -ext and VEH.cornerClear(dZ, nil, num(sp.sA) and sp.sA - ext - carS or nil) ~= true then return true end
      end
      if num(sp.tA) and num(sp.tB) then
        local dZ = sp.tB + ext - carS
        if dZ > -ext and VEH.cornerClear(dZ, nil, sp.tA - ext - carS) ~= true then return true end
      end
    end
  end
  return false
end

-- A closed corner the car cannot steer in its lane (stop-047 L, the
-- senior's option b): with traffic in reach a lane window has no corner arc
-- and no turn record, and at a ~90 deg junction kink its line asks k ~0.23
-- where the car's kMax (CORNER_WAIT_K * G0, the full mode's turn records'
-- TURN_K) was taken for ~0.21 (this test car's: 0.239, G0 0.265): it ran 2.9 m past the outer edge, and slowing does not help
-- past the lock. A driver yields before such a turn while the oncoming
-- traffic comes and turns on the empty road. So, on the lane line (st.win
-- driven, not evading): a window corner (path widthMarks) ahead whose line
-- samples (not copen) ask more than kMax and that VEH.cornerClear does not
-- find clear gets the profile's hard stop "corner_wait" (as turnStep's
-- "turn_room") with the front TURN_STOP_GAP before the turn's start (the
-- line's first sample of the turn, |k| > CORNER_WAIT_K0) and out of the
-- other leg's road (its hw + the half-width + CORNER_WAIT_GAP); standing there
-- is a traffic wait (VEH.waitStep, reason "corner"), no park; events
-- corner_wait {phase "wait" | "go", s (the corner's node, raw route s), win,
-- id (the car it waits for), k_max, v, waited}. While
-- st.cornerWait is set (from the stop until the car is past the corner)
-- VEH.cornerClear times the clearing on the drive profile from the car's
-- place without the wait's own stop (VEH.waitClearTime: grade, speed
-- limits, the same grip, at most CORNER_V, over dZ + length; the stop's own
-- zero speeds or M2's floor would never clear it; L-M4), on the corner's
-- current arc span as the build's (VEH.cornerSpan, N-M1); without a plan
-- the flat launch model (VEH.launchTime). Clear:
-- no stop, and a window built closed is rebuilt (true; at most every
-- TURN_RETRY s per corner) so that the corner opens (round 2); a corner
-- whose open line is still over
-- kMax (a mouth that does not fit) is driven as before. A wait made holds
-- until the corner is clear (a later window's line may peak just under
-- kMax as the car comes closer). A corner within
-- kMax, or a car already past the stop's place, drives as now.
VEH.CORNER_WAIT_K0 = 0.02 -- 1/m
VEH.CORNER_WAIT_GAP = 1 -- m
VEH.CORNER_WAIT_K = 0.9 -- (q107) same share of full lock as VEH.TURN_K
function VEH.launchTime(dist, v)
  local g, vC = gripCtx(st.profile), VEH.CORNER_V
  local t, x, u = 0, 0, max(v, 0)
  while x < dist - 1e-9 do
    if u >= vC then return t + (dist - x) / u end
    local dx = min(1, dist - x)
    local a = max(dirLimit(g, "accel", u), 0.5)
    local u2 = min(vC, math.sqrt(u * u + 2 * a * dx))
    t, x, u = t + 2 * dx / (u + u2), x + dx, u2
  end
  return t
end
function VEH.cornerWaitOff()
  if st.cornerWaitS then st.cornerWaitS, st.profDirty = nil, true end
  st.cornerWait = nil
end
-- (stop-047 L-m1) The waited corner by its node and its legs: within 5 m
-- of its first node, 3 m in height where both have one, and both legs'
-- headings within TURN_LEG_COS (a bend 4 m aside and 8 m higher after a
-- window change inherited a wait). w: {x, y, z, d1x, d1y, d2x, d2y}.
function VEH.cornerSame(w, cr)
  if w == nil or cr == nil then return false end
  if abs(w.x - cr.p1x) + abs(w.y - cr.p1y) >= 5 then return false end
  if num(w.z) and num(cr.p1z) and abs(w.z - cr.p1z) > 3 then return false end
  local cosL = VEH.TURN_LEG_COS
  if num(w.d1x) and num(cr.d1x) and w.d1x * cr.d1x + w.d1y * cr.d1y < cosL then return false end
  if num(w.d2x) and num(cr.d2x) and w.d2x * cr.d2x + w.d2y * cr.d2y < cosL then return false end
  return true
end
function VEH.cornerKey(cr, t)
  return {x = cr.p1x, y = cr.p1y, z = cr.p1z, d1x = cr.d1x, d1y = cr.d1y, d2x = cr.d2x, d2y = cr.d2y, t = t}
end
-- (stop-047 L-C1, N-C1) The wait's reference place s on win, moved back
-- where needed until the car's whole body (st.dims front to rear on the
-- line, its half-width) is out of every crossing leg's road room: the
-- route's junction nodes (mk's source nodes up to corner cr's last), each
-- link of the node (its jlegs, GE's map: its heading and width) other than
-- the route's own in and out legs (GE leaves out the links to the route's
-- nodes before and after it, window junctionLegs), each a room of its hw + the car's
-- half-width + CORNER_WAIT_GAP around its centre line from the node along
-- its heading for CORNER_LEG_LEN m (an oblique leg's room along the route
-- is about that width / sin(angle): a side road at ~14 deg took the
-- perpendicular model's stop onto its line, N-C1). The first place from s
-- back (CORNER_LEG_STEP m steps, down to the car's own sMin) outside every
-- room; s itself when it is outside them, when no such place exists, or a
-- junction's legs are unknown (no stop moved onto another leg).
VEH.CORNER_LEG_LEN = 40 -- m
VEH.CORNER_LEG_STEP = 0.5 -- m
VEH.CORNER_LEG_BACK = 80 -- m: the farthest a stop moves back
function VEH.legRooms(win, mk, cr)
  local src, cum = win.srcPts, mk and mk.cum
  if not (src and cum) then return nil end
  local rooms, half, L = {}, halfWidth(), VEH.CORNER_LEG_LEN
  for i, q in ipairs(src) do
    if q.junction == true and num(cum[i]) and cum[i] <= cr.hi + 1e-6 then
      -- (every junction's legs merged into this point, WIN.legGroups: P-C1)
      local G = WIN.legGroups(q.jlegs)
      if not G then return nil end
      for _, J in ipairs(G) do
        if type(J) ~= "table" or not (num(J[1]) and num(J[2])) then return nil end
        local jx, jy = J[1], J[2]
        for k = 3, #J - 2, 3 do
          if num(J[k]) and num(J[k + 1]) and num(J[k + 2]) then
            rooms[#rooms + 1] = {ax = jx, ay = jy, bx = jx + J[k] * L, by = jy + J[k + 1] * L,
              r = J[k + 2] + half + VEH.CORNER_WAIT_GAP}
          end
        end
      end
    end
  end
  return rooms
end
-- (the squared distance between segments (ax, ay)-(bx, by) and (cx, cy)-(dx, dy))
function VEH.segD2(ax, ay, bx, by, cx, cy, dx, dy)
  local function pt(px, py, x1, y1, x2, y2)
    local ex, ey = x2 - x1, y2 - y1
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-12 and max(0, min(1, ((px - x1) * ex + (py - y1) * ey) / l2)) or 0
    local qx, qy = x1 + ex * t - px, y1 + ey * t - py
    return qx * qx + qy * qy
  end
  local d1, d2 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), (bx - ax) * (dy - ay) - (by - ay) * (dx - ax)
  local d3, d4 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx), (dx - cx) * (by - cy) - (dy - cy) * (bx - cx)
  if d1 * d2 < 0 and d3 * d4 < 0 then return 0 end
  return min(pt(ax, ay, cx, cy, dx, dy), pt(bx, by, cx, cy, dx, dy), pt(cx, cy, ax, ay, bx, by),
    pt(dx, dy, ax, ay, bx, by))
end
function VEH.waitOffLegs(win, mk, cr, s, sMin)
  local rooms = VEH.legRooms(win, mk, cr)
  if not rooms then return s end
  if #rooms == 0 then return s end
  local fr, re = st.dims and st.dims.front or 3.6, st.dims and st.dims.rear or 1
  local len = win.length or (win.pts[#win.pts] and win.pts[#win.pts].s) or 0
  local function inRoom(s2)
    local a = P.pointAt(win, max(s2 - re, 0))
    local n = max(1, math.ceil((fr + re) / 1.5))
    for j = 1, n do
      local b = P.pointAt(win, min(s2 - re + (fr + re) * j / n, len))
      for _, R in ipairs(rooms) do
        if VEH.segD2(a.x, a.y, b.x, b.y, R.ax, R.ay, R.bx, R.by) < R.r * R.r then return true end
      end
      a = b
    end
    return false
  end
  if not inRoom(s) then return s end
  local s2, lo = s - VEH.CORNER_LEG_STEP, max(sMin, s - VEH.CORNER_LEG_BACK)
  while s2 >= lo do
    if not inRoom(s2) then return s2 end
    s2 = s2 - VEH.CORNER_LEG_STEP
  end
  return s
end
function VEH.cornerWaitStep(c, k, pr)
  local win, lock = st.win, VEH.lockK()
  if not (lock and win and st.path == win and win.pts and win.srcPts and st.lineNow == "lane" and not active()) then
    VEH.cornerWaitOff()
    return false
  end
  local kMax, pts = VEH.CORNER_WAIT_K * lock, win.pts
  win.cwMarks = win.cwMarks or P.widthMarks(win.srcPts) or false
  local w = st.cornerWait
  local function rawS(p) return num(p.sr) and p.sr or p.s end
  local at = VEH.cornerSame
  local carS = rawS(pts[pr.i] or pts[1]) + (pr.s - (pts[pr.i] or pts[1]).s)
  local stopS, rec, keep, wantOpen, wantSp = nil, nil, false, nil, nil
  for _, cr in ipairs(win.cwMarks and win.cwMarks.corners or {}) do
    local hiZ = cr.hi + VEH.CORNER_PRE
    if hiZ > carS then
      local j0, jPk = nil, nil
      for i = pr.i, #pts do
        local p = pts[i]
        local rs = rawS(p)
        if rs > hiZ then break end
        if rs >= cr.lo - VEH.CORNER_PRE and not p.copen then
          if abs(p.k or 0) > kMax * (1 + 1e-6) then j0 = i break end
          if not jPk or abs(p.k or 0) > abs(pts[jPk].k or 0) then jPk = i end
        end
      end
      if j0 or at(w, cr) then
        local same = at(w, cr)
        -- (a wait on: the drive profile's clearing, VEH.cornerClear, on the
        -- corner's own arc as the build's, VEH.cornerReach, L-M1)
        local dZ, dA, sp = VEH.cornerReach(win.srcPts, cr, carS)
        local clear, id = VEH.cornerClear(dZ, nil, dA)
        if j0 and clear and not wantOpen then wantOpen, wantSp = cr, sp end
        -- (a wait made holds while the corner is not clear, also when a
        -- later window's line peaks just under kMax: at its peak)
        j0 = j0 or (same and not w.go and not clear and jPk) or nil
        if j0 and not clear then
          local j = j0
          while j > pr.i and abs(pts[j - 1].k or 0) > VEH.CORNER_WAIT_K0 do j = j - 1 end
          -- (and the front out of the other leg's road: off its centre line
          -- by its hw, the car's half-width and CORNER_WAIT_GAP, or behind
          -- its start by as much; the turning traffic sweeps the mouth)
          local hwO = 0
          for i = j0, #pts do
            if rawS(pts[i]) > hiZ then break end
            hwO = max(hwO, num(pts[i].hw) and pts[i].hw or 0)
          end
          local need = hwO + halfWidth() + VEH.CORNER_WAIT_GAP
          while j > pr.i do
            local dx, dy = pts[j].x - cr.p2x, pts[j].y - cr.p2y
            if abs(dx * cr.d2y - dy * cr.d2x) >= need or dx * cr.d2x + dy * cr.d2y <= -need then break end
            j = j - 1
          end
          local s = pts[j].s - (st.dims and st.dims.front or 3.6) - VEH.TURN_STOP_GAP
          -- (and the whole body out of the crossing legs' road on the way, L-C1)
          s = VEH.waitOffLegs(win, win.cwMarks, cr, s, pr.s - 1)
          -- (a car already past the stop's place drives as now; a wait made keeps its stop)
          if (s > pr.s - 1 or (same and not w.go)) and not stopS then stopS, rec = s, {cr = cr, id = id} end
        elseif same then
          keep = true
          if clear and not w.go then
            w.go = st.t
            c.send("corner_wait", st.runId, {phase = "go", s = VEH.n2(cr.split), win = st.seq, id = w.id,
              waited = VEH.n2(st.t - w.t0), v = VEH.n2(k.speed)})
          end
        end
      end
    end
  end
  local rebuild = false
  if rec then
    if not at(w, rec.cr) then
      w = VEH.cornerKey(rec.cr, st.t)
      w.t0 = st.t
      st.cornerWait = w
      c.send("corner_wait", st.runId, {phase = "wait", s = VEH.n2(rec.cr.split), win = st.seq, id = rec.id,
        k_max = VEH.n2(kMax), v = VEH.n2(k.speed)})
    end
    w.id, w.go = rec.id, nil
  elseif not keep then
    st.cornerWait = nil
  end
  -- (clear: a window built closed rebuilt for the open corner, at most every
  -- TURN_RETRY s per corner: a mouth that does not fit stays closed. The
  -- corner's own open state decides, L-M3: another corner built open does
  -- not block it; the waited corner's stop holds until that rebuild's line)
  if wantOpen then
    local open, rb = false, st.cornerReb
    for _, sp in ipairs(win.corners or {}) do
      if sp.open == true and num(sp.sA) and num(sp.sB) and (wantSp == nil
        or min(sp.sB, wantSp.sB) - max(sp.sA, wantSp.sA) > 0) then open = true end
    end
    if not open and not (at(rb, wantOpen) and st.t - rb.t < VEH.TURN_RETRY) then
      rebuild, st.cornerReb = true, VEH.cornerKey(wantOpen, st.t)
      if at(w, wantOpen) and st.cornerWaitS and not stopS then stopS = st.cornerWaitS end
    end
  end
  local old = st.cornerWaitS
  if (stopS == nil) ~= (old == nil) or (stopS and abs(stopS - old) > OBSTACLE_MOVE) then
    st.cornerWaitS, st.profDirty = stopS, true
  end
  return rebuild
end

-- path.build's cornerArc.mouthOk (a junction's mouth, path cornerOf): no bad
-- edge record (a kerb, step, ditch, no ground) of either leg's inner edge
-- near the arc's apex (x, y): else the corner keeps the legs' room.
function VEH.mouthOk(x, y, n1x, n1y, n2x, n2y)
  local map = st.edgeMap
  if not map then return true end
  return EDGE.query(map, x, y, n1x, n1y) ~= "bad" and EDGE.query(map, x, y, n2x, n2y) ~= "bad"
end

-- path.build's opts.cornerArc for the full road's line (0.4.3 5c-A): a sharp
-- corner's arc apex stays the car's half-width, the edge margin and the
-- tracking allowance at a corner's speed (CORNER_V) inside the legs' hw.
VEH.CORNER_V = 10 -- m/s
-- (q107) kMax: TURN_K of the car's full-lock curvature. A sharper
-- road-limited arc gets its turn record (path cornerOf) and the arc of radius
-- 1 / kMax over the inner wedge once VEH.turnWide accepts it. extIn /
-- extOut: the probed band's runs along the legs before and after that arc
-- (the tail at its start; the car's length + TURN_EXT_OUT past its exit
-- tangent, where the body swings back onto the road).
VEH.TURN_K = 0.9
VEH.TURN_EXT_IN = 1 -- m beyond the rear overhang
VEH.TURN_EXT_OUT = 2 -- m beyond the car's length
-- (0.4.10 39b) plan: the lane mode's turn records too (kMax, no wide arc:
-- the caller's own, VEH.cornerOpenOpts / VEH.lanePlanTurns). (L3b) The
-- full mode's junction corner cut (cutExt, VEH.junctionCut).
function VEH.cornerArc(trackAt, lane, plan)
  local lock = (not lane or plan) and VEH.lockK()
  local d = st.dims
  local tk = LN.trackAllowance(VEH.CORNER_V, nil, trackAt)
  return {inset = halfWidth() + LN.EDGE_MARGIN + tk, tk = tk, mouthOk = VEH.mouthOk,
    kMax = lock and VEH.TURN_K * lock or nil, wide = not lane and VEH.turnWide or nil,
    cutExt = not lane and VEH.junctionCut or nil,
    extIn = d and d.rear + VEH.TURN_EXT_IN or nil, extOut = d and d.front + d.rear + VEH.TURN_EXT_OUT or nil}
end

-- (L3b, learning-plan 3 L3) path cornerOf's ca.cutExt at a junction corner
-- (crn: its legs' headings d1, d2, crossing vx, vy; i0 / i1 the legs' nodes
-- next to the junction node): the m beyond both legs' given hw on the
-- corner's inner side that the outer survey proved flat within the
-- window's own material extent (fearless/edge outerLaterals xL / xR: a
-- kerb, a ditch, a pole's hit, grass or no material proof give none), the
-- least of the two legs', at most CUT_MAX; 0 while a car is at the corner
-- (VEH.cornerClear over the corner's reach from the car) or without a map.
VEH.CUT_MAX = 3.0 -- m: the most a junction's inner corner is cut beyond the given hw -- learnable (L2b)
-- disabled in 0.4.10: route-distance gating pending (Codex re-review: the
-- junction's straight-line distance against the traffic's route distance)
VEH.L3B_CUT = false
function VEH.junctionCut(src, crn, i0, i1)
  if not VEH.L3B_CUT then return 0 end
  local map = st.edgeMap
  if not (map and type(src) == "table" and crn and src[i0] and src[i1]) then return 0 end
  -- (D fix 2, Codex review) the survey's material cap (fearless/edge mxCap)
  -- walks the points' s along the road: cornerOf's route nodes carry none,
  -- so the copies with their 3D arc length (else the cut stayed 0)
  local ps, s = {}, 0
  for j, p in ipairs(src) do
    if j > 1 then
      local a = src[j - 1]
      s = s + math.sqrt((p.x - a.x) ^ 2 + (p.y - a.y) ^ 2 + ((num(p.z) and p.z or 0) - (num(a.z) and a.z or 0)) ^ 2)
    end
    local q = {}
    for key, v in pairs(p) do q[key] = v end
    q.s = s
    ps[j] = q
  end
  local _, _, out = VEH.kerbsFn()(ps)
  if type(out) ~= "table" then return 0 end
  local xs = (crn.d1x * crn.d2y - crn.d1y * crn.d2x) > 0 and out.xL or out.xR
  local e = math.huge
  for _, j in ipairs({i0, i1}) do
    local x, hw = xs and xs[j], src[j].hw
    if not (num(x) and num(hw)) then return 0 end
    e = min(e, x - hw)
  end
  if not (e > 0) then return 0 end
  e = min(e, VEH.CUT_MAX)
  local k = kinematics()
  if k and num(crn.vx) then
    local dist = math.sqrt((crn.vx - k.rx) ^ 2 + (crn.vy - k.ry) ^ 2)
    local len = st.dims and st.dims.front + st.dims.rear or 4.5
    local span = 2 * (src[i0].hw + e)
    if VEH.cornerClear(dist + span + len, nil, dist - span - len) ~= true then return 0 end
  end
  return e
end

-- (0.4.10, senior decision of D round 3) The lane mode's own wide arc
-- (VEH.turnLaneClear / VEH.turnMatOk in its builds) is not shipped: the
-- gate's frame (ca.wide runs before tw.sA / tw.sB are set) is pending. Off:
-- a lane window stops at the planned stop and waits; the wide arc comes with
-- the full window once the oncoming car is gone (0.4.5 turn_wide).
VEH.TURN_LANE_WIDE = false

-- (0.4.10 39b) Whether a sharp turn's swept area (tw: its in run, wide arc
-- and out run, VEH.cornerArc's extIn / extOut) is free of the oncoming and
-- crossing cars over the car's pass through it (VEH.cornerClear from the
-- rear axle: the area's start less the car's length to its end plus it).
-- The lane mode drives the wide arc only then (an oncoming car at the turn:
-- today's lane line and its corner wait).
-- (D fix 1, Codex review) The area's span is on the route's distance from
-- the car, VEH.cornerClear's (and the corner spans') frame, not a
-- projection on the turn's entry direction (a bending approach put a car
-- 40 m before the turn outside of it): carS given (a build: the window's
-- anchor carS on its raw route, tw.sA / tw.sB the turn's swept area on
-- it), else the area's ends projected on the driving path from the rear
-- axle. Without either: not clear.
function VEH.turnLaneClear(tw, carS)
  local line = tw and tw.line
  if not (line and #line >= 2) then return false end
  local sA, sB
  if num(carS) and num(tw.sA) and num(tw.sB) then
    sA, sB = tw.sA - carS, tw.sB - carS
  else
    local path, k = st.path, kinematics()
    if not (path and k) then return false end
    local pr = P.project(path, k.rx, k.ry, nil, k.z)
    sA, sB = VEH.turnSpan(tw, path, pr)
    if not sA then return false end
  end
  local d = st.dims
  local ext = d and d.front + d.rear or 4.5
  return VEH.cornerClear(sB + ext, nil, sA - ext) == true
end

function VEH.turnSpan(tw, path, pr)
  local p0 = (tw.lineIn and tw.lineIn[1]) or tw.line[1]
  local pe = (tw.lineOut and tw.lineOut[#tw.lineOut]) or tw.line[#tw.line]
  local q0 = P.project(path, p0.x, p0.y, pr.i, p0.z)
  local qe = P.project(path, pe.x, pe.y, pr.i, pe.z)
  if not (num(q0.s) and num(qe.s) and num(pr.s)) then return nil end
  return q0.s - pr.s, max(qe.s, q0.s) - pr.s
end

-- (D fix 3, Codex review) The lane mode's wide arc only over the current
-- window's material proof (L3a: the window points' mxL / mxR, the road's
-- own groundmodel, m from the raw route): every point of the turn's probe
-- line (its runs and arc) whose body side (the point's lateral off the
-- nearest route segment + the body's swept envelope off the line, the
-- record's envL / envR where it has them, else the car's half width + the
-- path's TURN_PAD) leaves the given hw needs
-- both of that segment's nodes proven at least that far on that side;
-- grass, flat or not, or no proof: no wide arc (today's lane line).
function VEH.turnMatOk(tw, pts)
  if not (tw and tw.line and type(pts) == "table" and #pts >= 2) then return false end
  local rec = VEH.turnRec(tw)
  local half = rec and num(rec.envL) and num(rec.envR) and max(rec.envL, rec.envR) or halfWidth() + P.TURN_PAD
  for _, part in ipairs({tw.lineIn or {}, tw.line, tw.lineOut or {}}) do
    for _, p in ipairs(part) do
      local best, bj, bl, bt = math.huge, nil, nil, nil
      for j = 1, #pts - 1 do
        local a, b = pts[j], pts[j + 1]
        local dx, dy = b.x - a.x, b.y - a.y
        local l2 = dx * dx + dy * dy
        if l2 > 1e-9 then
          local t = max(0, min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2))
          local ex, ey = p.x - a.x - t * dx, p.y - a.y - t * dy
          local dd = ex * ex + ey * ey
          if dd < best then
            -- (lateral: + left of the segment's direction)
            best, bj, bt = dd, j, t
            bl = (dx * (p.y - a.y) - dy * (p.x - a.x)) / math.sqrt(l2)
          end
        end
      end
      if not bj then return false end
      local a, b = pts[bj], pts[bj + 1]
      local need = abs(bl) + half
      local hw = (num(a.hw) and num(b.hw)) and a.hw + (b.hw - a.hw) * bt or nil
      if not hw then return false end
      if need > hw + 1e-6 then
        local ma, mb
        if bl > 0 then ma, mb = a.mxL, b.mxL else ma, mb = a.mxR, b.mxR end
        if not (num(ma) and num(mb) and min(ma, mb) >= need - 1e-6) then return false end
      end
    end
  end
  return true
end

-- (0.4.10 39b) A lane window's turn records without an arc of its own (a
-- closed corner: no opts.cornerArc): planned on its raw points so that the
-- turn is probed and its stop placed where the wide arc can still be
-- driven (VEH.turnStep) while the oncoming car is at the turn. tw.plan:
-- never driven by this build.
function VEH.lanePlanTurns(pts)
  if not VEH.lockK() then return nil end
  local turns = P.cornerTurns(pts, VEH.cornerArc(VEH.trackAtFn(true), true, true))
  for _, tw in ipairs(turns or {}) do tw.plan = true end
  return turns
end

-- The wide turns (0.4.5 PG, customer 28.11.: a gravel junction of ~110 deg
-- in a 3.6 m wide window, the car's R ~4.3 m; "the turn could have been
-- started much earlier, there was room on that side too"). st.turns: the
-- records {vx, vy (the legs' crossing), d1x, d1y, d2x, d2y (the legs'
-- headings: a corner is its crossing AND its legs, VEH.turnMatch), key,
-- state "pending" | "probing" | "ok" | "rejected", why, k (the road's),
-- kMax, cNeed, arc0 (the wide arc's start), ax, ay, az (the road arc's
-- start), line (the probe's: the wide arc and its legs' runs), envL / envR
-- (the car's swept envelope off that line, VEH.turnEnv), bandL / bandR
-- (the probe's reach per side)} of the corners whose road-limited arc the
-- car cannot steer. Each is ground-probed once (fearless_vobstacle
-- groundProbe, swept per side: the envelope + CN.SWEPT_PAD + path
-- TURN_PAD); accepted, the next build drives that arc (path widenTurns:
-- the inner bound, the room, p.twide, the band p.tbL / p.tbR). Only the
-- records whose corner is in the driving path's build (path.turns) act;
-- the others are dormant (a route change: kept for its return, no stop).
-- (q107) A turn beyond full lock stops before its
-- arc (st.turnStopS: the profile's hard stop "turn_room") until its wide
-- arc is driven, and for good when the probe rejects it (a ditch, step,
-- slope or obstacle) or its legs are too short (why "legs"; the run ends
-- there: "park", "turn_room"); one within full lock drives the road's arc
-- meanwhile (0.4.4's). While an evasion or another plan owns the line
-- (VEH.turnHeld) an accepted arc waits ("held"). (0.4.5 PG fix 3) Inside
-- the band the driven line is the probed line: the anchor gives way before
-- it (path anchorLine, P.TURN_BLEND) and the runs keep within TURN_PAD of
-- the probed line as the arc does; the wide arc first applies only while
-- the rear axle is VEH.turnBlend before the band ("room" "close" when
-- too late), and a build whose envelope leaves the band is rebuilt
-- without it (VEH.turnMiss: "room" "band_miss"). At a solo stop either
-- failure can re-probe the turn from standing or back up on the trace.
VEH.TURN_MATCH = 2.5 -- m: a record's crossing is the build's within this
VEH.TURN_LEG_COS = math.cos(math.rad(15)) -- and its legs' headings within 15 deg
VEH.TURN_STOP_GAP = 1.0 -- m between the front and the arc's start
VEH.TURN_PLAN_GAP = 0.5 -- m: a wide turn's stop before its blend place (VEH.turnStep) -- learnable (L2b)
VEH.TURN_HOLD_MAX_S = 8 -- s standing held for an accepted arc not driven, then its turn_room stop -- learnable (L2b)
VEH.TURN_HOLD_NEAR = 3 -- m: the hold's clock runs only standing within this of the record's stop -- learnable (L2b)
VEH.TURN_RECOVER_MAX = 2 -- attempts per turn record
VEH.TURN_BEHIND = 20 -- m behind the car (along its heading): dropped
VEH.TURN_MAX = 8 -- records kept at most
VEH.TURN_ON_PATH = 10 -- m: a record's crossing within this of a build's path is on it (its eviction by s)
VEH.TURN_RETRY = 0.5 -- s between the rebuilds for an accepted arc not driven yet
VEH.TURN_ENV_STEP = 0.25 -- m between the footprint's poses (VEH.turnEnv)
-- (0.4.5 PG fix 2) A record's probe holds for the car's own dims (st.dims:
-- none before the run's first build has them, so no probe and no wide arc
-- till then; other dims, a new probe) and for its own line: a build whose
-- arc and runs leave the probed line by more than TURN_LINE_TOL m (a
-- shifted crossing, VEH.turnSame) replaces the record's line and probes it
-- anew (state "pending", a new key; log "reprobe"). A build without the
-- wide arc's room (its outgoing leg too short: "legs") stops before the
-- road's arc; the record keeps its probe result for a later build whose
-- line matches (r.legs: the current build's, not the record's).
VEH.TURN_LINE_TOL = 0.3 -- m
VEH.TURN_RUN_HW = 6 -- m: a legs' half-width up to this floors the runs' reach (VEH.turnLine)

function VEH.turnMatch(r, tw)
  return (r.vx - tw.vx) ^ 2 + (r.vy - tw.vy) ^ 2 <= VEH.TURN_MATCH ^ 2
    and r.d1x * tw.d1x + r.d1y * tw.d1y >= VEH.TURN_LEG_COS and r.d2x * tw.d2x + r.d2y * tw.d2y >= VEH.TURN_LEG_COS
end

function VEH.turnRec(tw)
  for _, r in ipairs(st.turns or {}) do
    if VEH.turnMatch(r, tw) then return r end
  end
  return nil
end

-- An evasion, a manoeuvre or another local solution owns the line.
function VEH.turnHeld()
  return active() ~= nil or st.man ~= nil or (st.bo ~= nil and st.bo.turn ~= nil)
    or (st.path ~= nil and st.win ~= nil and st.path ~= st.win)
end

-- path.build's cornerArc.wide: the turn's band was probed and accepted (its
-- reach per side to the band) and no plan owns the line.
function VEH.turnWide(tw)
  local r = VEH.turnRec(tw)
  if not (r and r.state == "ok") or VEH.turnHeld() then return false end
  if r.dimsKey == nil or r.dimsKey ~= VEH.turnDimsKey() or not VEH.turnSame(r, tw) then return false end
  if r.close or r.noWide then return false end
  -- (0.4.5 PG fix 3) not driven yet: only while the rear axle is at least
  -- VEH.turnBlend m before the probe line's start (along the in leg), so the
  -- line merges onto the probed one before the band (path anchorLine); a car
  -- closer or inside it must stop before trying a new entry (r.close).
  if not r.wideOn then
    local q, p0 = VEH.turnCar(), r.line and r.line[1]
    local gap = q and p0 and (p0.x - q.x) * r.d1x + (p0.y - q.y) * r.d1y or nil
    if gap and gap < VEH.turnBlend() then
      if st.turnRetry ~= r then
        r.close, r.gap = true, gap
        return false
      end
      tw.standing = true
    end
  end
  tw.bandL, tw.bandR, tw.bands = r.bandL, r.bandR, r.bands
  return true
end

-- The car's tracked point (the rear axle, pure pursuit's) or nil.
function VEH.turnCar()
  local k = kinematics()
  return k and {x = k.rx, y = k.ry} or nil
end

-- The blend before a wide turn's band (m): the car's length (the body in
-- line on the probed line when its rear axle reaches the band: the steering
-- settled over one car length, pure pursuit's look-ahead on the band is
-- shorter, VEH.TURN_LOOK) and at least the path's own merge P.TURN_BLEND
-- (where the anchor gives way: it then never holds the line ahead of the
-- car into that merge).
function VEH.turnBlend()
  local d = st.dims
  return max(P.TURN_BLEND, d and d.front + d.rear or 0)
end

-- (0.4.5 PG fix 3) The build's check: the car's footprint (st.dims, the
-- rear axle on the line, along its tangent) every TURN_ENV_STEP m over
-- each wide turn's band from the car on; a corner or side beyond both the
-- road's room (its hw off the raw route) and the record's probed band (its
-- line +- the reach per point, VEH.turnOff) by more than TURN_MISS_TOL m is
-- a miss: that record's band is not used for this build (r.noWide, the
-- caller rebuilds: the road's arc, its stop beyond G0; log "room"
-- "band_miss" with miss = the farthest, m). True when a build missed.
VEH.TURN_MISS_TOL = 0.05 -- m: the probe's own resolution (its poses every TURN_ENV_STEP)
function VEH.turnMiss(c, path)
  local d = st.dims
  if not (d and path and path.pts and path.turns) then return false end
  local k = kinematics()
  local pr = k and P.project(path, k.rx, k.ry, nil, k.z) or nil
  local s0 = pr and pr.s or 0
  local missed = false
  for _, tw in ipairs(path.turns) do
    local r = tw.wide == true and VEH.turnRec(tw) or nil
    if r and r.line and #r.line >= 2 then
      local sA, sB = math.huge, -math.huge
      for _, p in ipairs(path.pts) do
        if p.tbL and num(p.s) then sA, sB = min(sA, p.s), max(sB, p.s) end
      end
      local worst = 0
      if tw.standing then
        -- A standing entry can release the anchor inside the band. Check
        -- that the car can reach the new pursuit target from its actual pose.
        local aim = pr and VEH.aimPoint(path, pr, 0)
        local kap = aim and C.pursuit({x = k.rx, y = k.ry, fx = k.fx, fy = k.fy}, aim.x, aim.y)
        local lock = VEH.lockK()
        if not (kap and lock and k.speed < PARK_SPEED and pr.dist <= P.TURN_PAD
          and k.fx * pr.tx + k.fy * pr.ty >= VEH.TURN_LEG_COS and abs(kap) <= lock) then
          worst = pr and max(pr.dist, 2 * VEH.TURN_MISS_TOL) or 2 * VEH.TURN_MISS_TOL
        end
      end
      local s = max(sA, s0)
      while s <= sB do
        local a = P.pointAt(path, s)
        for _, al in ipairs({d.front, d.front / 2, 0, -d.rear}) do
          for _, sd in ipairs({-d.halfWidth, d.halfWidth}) do
            local x, y = a.x + al * a.tx + sd * a.ty, a.y + al * a.ty - sd * a.tx
            local pq = P.project(path, x, y, nil, a.z)
            local o = pq.lat + devAt(path, pq)
            local road = abs(o) - (num(pq.hw) and pq.hw or 0)
            if road > VEH.TURN_MISS_TOL then
              local off, i, _, t = VEH.turnOff(r.line, x, y)
              local la, lb = r.line[i], r.line[i + 1]
              local bl, br = r.bandL, r.bandR
              if la.bl and lb.bl then bl, br = la.bl + (lb.bl - la.bl) * t, la.br + (lb.br - la.br) * t end
              local over = max(-bl - off, off - br)
              -- (beyond the probe line's ends: unprobed ground)
              if (i == 1 and t <= 0) or (i == #r.line - 1 and t >= 1) then over = max(over, road) end
              worst = max(worst, min(road, over))
            end
          end
        end
        s = s + VEH.TURN_ENV_STEP
      end
      if worst > VEH.TURN_MISS_TOL then
        r.noWide, r.missBy, missed = true, worst, true
        -- (logged once until the record's wide arc is driven)
        if not r.missSent then
          r.missSent = true
          c.send("turn", st.runId, VEH.turnLog(r, "room", "band_miss"))
        end
      end
    end
  end
  return missed
end

-- The car's dims as a key (nil before st.dims): a record probed for others
-- is probed anew.
function VEH.turnDimsKey()
  local d = st.dims
  return d and string.format("%.2f/%.2f/%.2f", d.front, d.rear, d.halfWidth) or nil
end

-- The signed offset (right-positive) of (x, y) from the polyline line's
-- nearest segment's line, that segment's index, its distance (m) and the
-- place t (0..1) on it.
function VEH.turnOff(line, x, y)
  local best, o, at, tt = math.huge, 0, 1, 0
  for i = 1, #line - 1 do
    local a, b = line[i], line[i + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    local l2 = ex * ex + ey * ey
    if l2 > 1e-12 then
      local t = max(0, min(1, ((x - a.x) * ex + (y - a.y) * ey) / l2))
      local dd = (x - a.x - ex * t) ^ 2 + (y - a.y - ey * t) ^ 2
      if dd < best then best, o, at, tt = dd, ((x - a.x) * ey - (y - a.y) * ex) / sqrt(l2), i, t end
    end
  end
  return o, at, sqrt(best), tt
end

-- The build's turn tw lies on r's probed line: every point of its arc and
-- runs within TURN_LINE_TOL m of it.
function VEH.turnSame(r, tw)
  if not (r.line and tw.line) then return false end
  for _, part in ipairs({tw.lineIn or {}, tw.line, tw.lineOut or {}}) do
    for _, p in ipairs(part) do
      local _, _, dist = VEH.turnOff(r.line, p.x, p.y)
      if dist > VEH.TURN_LINE_TOL then return false end
    end
  end
  return true
end

-- The car's swept envelope off line (world points): its footprint (st.dims,
-- the rear axle on the line, along its heading) at every TURN_ENV_STEP m,
-- the farthest offset of its corners and its sides (at the rear axle and
-- halfway to the front) left and right of the nearest segment's line (m,
-- >= the half-width), overall and per line point (eL[i] / eR[i]: of the
-- body points nearest a segment ending at point i; 0.4.5 PG fix 2: the
-- probe's width follows the envelope along the line, back to the half-
-- width on the runs where the body is in line again).
function VEH.turnEnv(line)
  local d = st.dims
  local hw = d and d.halfWidth or halfWidth()
  local fr, re = d and d.front or 3.6, d and d.rear or 1
  local n = #line
  local envL, envR, eL, eR = hw, hw, {}, {}
  for i = 1, n do eL[i], eR[i] = hw, hw end
  for i = 1, n - 1 do
    local a, b = line[i], line[i + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    local l = sqrt(ex * ex + ey * ey)
    if l > 1e-6 then
      local fx, fy = ex / l, ey / l
      local m = max(1, math.ceil(l / VEH.TURN_ENV_STEP))
      for j = 0, m - 1 do
        local px, py = a.x + ex * j / m, a.y + ey * j / m
        for _, al in ipairs({fr, fr / 2, 0, -re}) do
          for _, sd in ipairs({-hw, hw}) do
            local o, at = VEH.turnOff(line, px + al * fx + sd * fy, py + al * fy - sd * fx)
            envL, envR = max(envL, -o), max(envR, o)
            eL[at], eR[at] = max(eL[at], -o), max(eR[at], o)
            eL[at + 1], eR[at + 1] = max(eL[at + 1], -o), max(eR[at + 1], o)
          end
        end
      end
    end
  end
  return envL, envR, eL, eR
end

-- r's probe line from the build's turn tw (its runs, the arc, for the car's
-- dims): the envelope, the probe's swept pads per side (overall sweptL /
-- sweptR and per point sl / sr), the band's reach (bandL / bandR, per
-- point bl / br, r.bands by the distance dA from the arc's start), state
-- "pending" with a new key (a running probe of the old line dropped).
function VEH.turnLine(r, tw)
  local ob = OB()
  if ob and r.state == "probing" and ob.groundCancel then ob.groundCancel(st.runId, r.key) end
  st.turnN = (st.turnN or 0) + 1
  r.key, r.state, r.why, r.tOk, r.tProbe, r.held, r.t = "turn:" .. st.turnN, "pending", nil, nil, nil, nil, st.t
  r.close, r.gap, r.wideOn, r.noWide, r.missBy, r.closeSent, r.missSent = nil, nil, nil, nil, nil, nil, nil
  r.tHold, r.planStop, r.tWait, r.probeAt, r.probeHit = nil, nil, nil, nil, nil
  r.vx, r.vy, r.k, r.cNeed, r.c = tw.vx, tw.vy, tw.k, tw.cNeed, tw.c
  r.ax, r.ay, r.az, r.dimsKey = tw.ax, tw.ay, tw.az, VEH.turnDimsKey()
  r.line, r.arc0 = {}, nil
  local i0 = #(tw.lineIn or {}) + 1
  for _, part in ipairs({tw.lineIn or {}, tw.line, tw.lineOut or {}}) do
    for _, p in ipairs(part) do r.line[#r.line + 1] = {x = p.x, y = p.y, z = p.z} end
  end
  r.arc0 = r.line[i0]
  local hw, pad = halfWidth(), CN.SWEPT_PAD + P.TURN_PAD
  local eL, eR
  r.envL, r.envR, eL, eR = VEH.turnEnv(r.line)
  r.sweptL, r.sweptR = max(0, r.envL - hw) + pad, max(0, r.envR - hw) + pad
  r.bandL, r.bandR = hw + r.sweptL, hw + r.sweptR
  -- (on the runs the car drives the road's own line, off the probe's line
  -- by up to the road's room: there the probe reaches at least the road's
  -- edge (tw.hw, the legs' half-width) and CN.SWEPT_PAD beyond, the exit's
  -- tracking allowance)
  local i1 = i0 + #tw.line - 1
  r.arcI0, r.arcI1 = i0, i1
  local run = num(tw.hw) and tw.hw < VEH.TURN_RUN_HW and max(0, tw.hw + CN.SWEPT_PAD - hw) or 0
  local bd, bl, br, acc = {}, {}, {}, 0
  for i, p in ipairs(r.line) do
    if i > 1 then acc = acc + sqrt((p.x - r.line[i - 1].x) ^ 2 + (p.y - r.line[i - 1].y) ^ 2) end
    p.sl, p.sr = max(0, eL[i] - hw) + pad, max(0, eR[i] - hw) + pad
    if i < i0 or i > i1 then p.sl, p.sr = max(p.sl, run), max(p.sr, run) end
    p.bl, p.br = hw + p.sl, hw + p.sr
    p.eL, p.eR = eL[i] + VEH.CRAWL_TRACK, eR[i] + VEH.CRAWL_TRACK
    -- (q107: on the runs the body can be anywhere on the road, to its mapped edge)
    if i < i0 or i > i1 then
      local edge = num(tw.hw) and tw.hw or math.huge
      p.eL, p.eR = max(p.eL, min(p.bl, edge)), max(p.eR, min(p.br, edge))
    end
    bd[i], bl[i], br[i] = acc, p.bl, p.br
  end
  local a0 = bd[i0] or 0
  for i = 1, #bd do bd[i] = bd[i] - a0 end
  r.bands = {d = bd, l = bl, r = br}
end

-- The corner arcs of a built window for the log (0.4.7 d2 fix 7): a "corner"
-- event per corner (path.corners) once per window seq and its arc's
-- radius, mouth and open state: s / s_b (its arc's ends on the raw route's
-- s), hw_min (the legs' narrowest node hw), hws (the corner's and its legs'
-- node hw, -1 none), inset, tk (its tracking allowance), c (the apex room:
-- hw_min - inset), r, th (deg), junction, j_hw (the junction node's own
-- radius: its roads' average half-width), mouth (the junction's mouth
-- widened the arc, path cornerOf), open (the lane mode's empty corner on
-- the whole road), mode (lane / full), win.
function VEH.cornerLog(c, path, opts)
  local cs = path and path.corners
  if not (c and cs) then return end
  local seen = st.cornerLogged or {}
  local now = {}
  local ca = opts and opts.cornerArc
  local n2 = VEH.n2
  -- (the window being built: setPath's new id, st.seq is still the old one)
  local seq = st.buildSeq or st.seq
  for i, cr in ipairs(cs) do
    local key = string.format("%s:%d:%.1f:%s:%s", tostring(seq), i, cr.R or 0, tostring(cr.mouth), tostring(cr.open))
    now[key] = true
    if not seen[key] then
      local hws = {}
      for j, h in ipairs(cr.hws or {}) do hws[j] = n2(h) end
      c.send("corner", st.runId, {s = n2(cr.sA), s_b = n2(cr.sB), hw_min = n2(cr.hwMin), hws = hws,
        inset = n2(cr.inset), tk = ca and n2(ca.tk) or nil, c = n2(cr.c), r = n2(cr.R),
        th = num(cr.th) and round2(math.deg(cr.th)) or nil, junction = cr.junction == true, j_hw = n2(cr.jHw),
        mouth = cr.mouth == true, open = cr.open == true, mode = opts and opts.lineMode or st.line, win = seq})
    end
  end
  st.cornerLogged = now
end

-- The window's nodes for the log when a new turn record starts (0.4.7 d2:
-- GE's win_dump comes every 20th window only): a "win_dump" from the car,
-- why (e.g. "turn"), x / y in integer cm (the first absolute, the rest
-- relative to the node before), hw in dm (-1 none), jn (the junction nodes'
-- indexes); at most WIN_DUMP_MAX nodes (the link's datagram).
VEH.WIN_DUMP_MAX = 80
function VEH.winDump(c, pts, why)
  if not (c and type(pts) == "table") then return end
  local xs, ys, hws, jn = {}, {}, {}, {}
  local px, py = 0, 0
  for i = 1, min(#pts, VEH.WIN_DUMP_MAX) do
    local p = pts[i]
    local x, y = math.floor(p.x * 100 + 0.5), math.floor(p.y * 100 + 0.5)
    xs[i], ys[i], px, py = x - px, y - py, x, y
    hws[i] = num(p.hw) and math.floor(p.hw * 10 + 0.5) or -1
    if p.junction == true then jn[#jn + 1] = i end
  end
  c.send("win_dump", st.runId, {why = why, src = "car", win = st.seq, n = #xs, x = xs, y = ys, hw = hws, jn = jn})
end

-- After a build (buildWindow): a new record and its probe per new turn;
-- a record whose line the build left (VEH.turnSame) or probed for other
-- dims takes the build's line and is probed anew ("reprobe"). A build
-- without the wide arc (tw.line nil: "legs") makes or changes nothing (its
-- stop is VEH.turnStep's); none of it before st.dims.
function VEH.turnAfterBuild(c, path)
  for _, tw in ipairs(path and path.turns or {}) do
    local r = VEH.turnRec(tw)
    local fresh = r == nil
    if fresh then
      st.turns = st.turns or {}
      st.turnN = (st.turnN or 0) + 1
      r = {vx = tw.vx, vy = tw.vy, d1x = tw.d1x, d1y = tw.d1y, d2x = tw.d2x, d2y = tw.d2y,
        key = "turn:" .. st.turnN, state = "pending", k = tw.k, kMax = tw.kMax, cNeed = tw.cNeed, c = tw.c, t = st.t,
        ax = tw.ax, ay = tw.ay, az = tw.az}
      table.insert(st.turns, 1, r)
      -- (D fix 7, Codex review) over TURN_MAX the farthest record from the
      -- car goes (a window's turns come in route order: the last one
      -- inserted, never the nearest). (D round 3, Codex re-review: the
      -- distance along the build's driving path, its s from the car's; a
      -- straight-line one dropped a zigzag's next turns) A record off this
      -- path (another window's) counts as the farthest; without a path the
      -- new one goes.
      if #st.turns > VEH.TURN_MAX then
        local kk = kinematics()
        local s0 = (kk and path and path.pts) and P.project(path, kk.rx, kk.ry, nil, kk.z).s or 0
        local far, fd = 1, -math.huge
        for i, q in ipairs(st.turns) do
          local dd
          if path and path.pts then
            local pq = P.project(path, q.vx, q.vy, nil, q.az)
            dd = (num(pq.s) and num(pq.dist) and pq.dist <= VEH.TURN_ON_PATH) and pq.s - s0 or math.huge
          else
            dd = q == r and math.huge or -1
          end
          if dd > fd then far, fd = i, dd end
        end
        if st.turnRetry == st.turns[far] then st.turnRetry = nil end
        if st.turns[far] == r then r = nil else VEH.turnSample(c, st.turns[far]) end
        table.remove(st.turns, far)
      end
    else
      -- (D fix 4, Codex review) the lane and full windows share a record:
      -- the road's k (and the car's kMax, the road's room, the arc's start)
      -- from every window's turn, the probed line kept while it matches
      r.k, r.kMax, r.c, r.ax, r.ay, r.az = tw.k, tw.kMax, tw.c, tw.ax, tw.ay, tw.az
    end
    if r and num(tw.cNeed) and tw.line and st.dims
      and (r.line == nil or r.dimsKey ~= VEH.turnDimsKey() or not VEH.turnSame(r, tw)) then
      local again = r.line ~= nil and r.dimsKey ~= nil
      VEH.turnLine(r, tw)
      if again then c.send("turn", st.runId, VEH.turnLog(r, "reprobe")) end
      VEH.turnProbe(c, r)
    end
  end
end

-- A pending record's probe started (state "probing", its "probe" log); one
-- that cannot start (no scan yet: the run's first window) stays pending,
-- refused ("no_probe") after TURN_PROBE_WAIT s; a probe that has not
-- finished TURN_PROBE_TIME s after it started is refused ("timeout").
VEH.TURN_PROBE_WAIT = 3 -- s
VEH.TURN_PROBE_TIME = 5 -- s
function VEH.turnProbe(c, r)
  if r.state ~= "pending" or not r.line or r.dimsKey == nil or r.dimsKey ~= VEH.turnDimsKey() then return end
  local ob = OB()
  -- (q107) the body's own limit inside the probed band (r.line's bl / br):
  -- a kerb lip beside the car does not refuse the turn (fearless/probe)
  local line = {}
  for i, p in ipairs(r.line) do line[i] = {x = p.x, y = p.y, z = p.z, sl = p.sl, sr = p.sr, bl = p.eL, br = p.eR} end
  if ob and ob.groundProbe(st.runId, r.key, line,
    {swept = max(r.sweptL, r.sweptR), sweptL = r.sweptL, sweptR = r.sweptR}) then
    r.state, r.tProbe = "probing", st.t
    c.send("turn", st.runId, VEH.turnLog(r, "probe"))
  elseif st.t - r.t > VEH.TURN_PROBE_WAIT then
    r.state, r.why = "rejected", "no_probe"
    c.send("turn", st.runId, VEH.turnLog(r, "room"))
  end
end

function VEH.turnLog(r, phase, why)
  local f = {phase = phase, k = VEH.n2(num(r.k) and r.k or nil), kMax = VEH.n2(r.kMax),
    cNeed = VEH.n2(num(r.cNeed) and r.cNeed or nil), room = VEH.n2(r.c), x = VEH.n2(r.vx), y = VEH.n2(r.vy),
    env_l = VEH.n2(r.envL), env_r = VEH.n2(r.envR), state = r.state}
  if phase == "wide" then f.turn_wide = {k = f.k, kMax = f.kMax, probe = "ok"} end
  if phase == "retry" then f.why, f.retry = why, r.retries end
  if phase == "room" or phase == "crawl" then
    if phase == "crawl" then
      f.crawl = why
    else
      f.turn_room = why or r.why or "probe"
      if f.turn_room == "close" then f.gap = VEH.n2(r.gap) end
      if f.turn_room == "band_miss" then f.miss = VEH.n2(r.missBy) end
    end
    local g, h = r.probeAt, r.probeHit
    if g then
      f.at_s, f.at_dz, f.at_k, f.at_d, f.at_zref, f.line_len = VEH.n2(g.s), VEH.n2(g.dz), g.k, VEH.n2(g.d),
        VEH.n2(g.zRef), VEH.n2(g.len)
      f.at_off, f.at_body, f.at_x, f.at_y, f.at_kind = VEH.n2(g.off), VEH.n2(g.bodyLimit), VEH.n2(g.x), VEH.n2(g.y), g.kind
    end
    if h then f.hit_s, f.hit_lat, f.hit_h = VEH.n2(h.s), VEH.n2(h.lat), VEH.n2(h.h) end
  end
  return f
end

-- Re-probe from a standing entry. On the second attempt, use the driven
-- trace to back up when the first entry could not reach the arc.
function VEH.turnRecover(c, k, r, tw, why, held)
  if not (tw and tw.line and st.dims) then return false end
  if not r.backoffDone then
    if (r.retries or 0) >= VEH.TURN_RECOVER_MAX then return false end
    r.retries = (r.retries or 0) + 1
    c.send("turn", st.runId, VEH.turnLog(r, "retry", why))
    if r.retries == VEH.TURN_RECOVER_MAX and not held and VEH.turnBackoff(c, k, r) then return true end
  end
  r.backoffDone = nil
  VEH.turnLine(r, tw)
  st.turnRetry = r
  VEH.turnProbe(c, r)
  return true
end

-- (q107) The crawl turn: a car standing at a turn that would end its run
-- ("turn_room": refused by the probe, too close, short legs) fits its own
-- line from where it stands onto the window's line after the corner
-- (fearless/turnfit: TURN_K of the full lock, then CRAWL_K of it), probes
-- the lines one at a time over the body's swept envelope (+ CRAWL_TRACK)
-- with the crawl's limits, the one that leaves the road least first, waits
-- up to CRAWL_WAIT for the turn to be clear of traffic and drives the accepted one at
-- CRAWL_V as the driving path. st.crawl = {r (the turn's record), cands, i,
-- key, n, whys, ok (the accepted line), tWait; driving: path, joinS, tDrive,
-- tHeld, next (GE's newest window, taken at the end), stop (why it gives
-- up)}. The window stays st.win meanwhile and no rebuild, evasion or pass
-- takes the line; the vehicle guard, the crossing cars' yield and the
-- obstacle stop stay on. Past the join the window's line drives again and
-- the record is done (r.crawled). One try per record: refused or given up,
-- the run ends as before. Log "turn" phase "crawl", crawl = start | done |
-- abort | no, with len, radius, t, held, why (no: the lines' refusals).
VEH.TF = require("fearless/turnfit")
VEH.CRAWL_V = 2.5 -- m/s
VEH.CRAWL_K = 0.97 -- share of the full-lock curvature when nothing fits TURN_K
VEH.CRAWL_TRACK = 0.15 -- m: the tracking error around the swept body
VEH.CRAWL_PAD = 0.3 -- m: the ground and obstacles looked at beyond the swept body
VEH.CRAWL_JOIN = 25 -- m past the corner: the last join
VEH.CRAWL_LEAD_T = 0.25 -- s: the steering's lag, the line's curvature taken this far ahead
VEH.CRAWL_L = 1.5 -- m: an offset from the line is closed over this way
VEH.CRAWL_OFF = 2 -- m: the body beside the rear axle off the mapped road at most
VEH.CRAWL_CORNER = 8 -- m past the corner: a sharper sample within is the corner's own
VEH.CRAWL_LEAD = 15 -- m straight before the arc at most
VEH.CRAWL_TAIL = 40 -- m of the window's line after the join (over the next build's anchor)
VEH.CRAWL_T = 20 -- s driving at most
VEH.CRAWL_WAIT = 15 -- s waiting for the turn to clear before the start at most
VEH.CRAWL_BLOCK = 2 -- s standing at an obstacle's stop (one of the old line is lost after ~1 s)
VEH.CRAWL_REFIT = 0.5 -- m: the join this far off the newest window's line is another route's
VEH.CRAWL_NEAR = 0.25 -- m: a car this near the body within CRAWL_NEAR_T s on the line stops it
VEH.CRAWL_NEAR_T = 1.5
VEH.CRAWL_NEAR_HOLD = 0.5 -- s clear before it goes on
VEH.CRAWL_HELD = 30 -- s held by a car on the way at most

function VEH.crawlOn()
  return st.crawl ~= nil and st.crawl.path ~= nil and st.path == st.crawl.path
end

-- The curvature asked for on the crawl's line: the line's own a steering lag
-- ahead and the errors' feedback (pure pursuit's 6 m look-ahead left the line
-- by 0.35-0.55 m, more than was probed; this one by 0.05 m, test_vown_turn).
function VEH.crawlK(pr, v, ePsi)
  local p = P.pointAt(st.path, pr.s + v * VEH.CRAWL_LEAD_T)
  return (p.k or 0) - pr.lat / VEH.CRAWL_L ^ 2 - 2 * ePsi / VEH.CRAWL_L
end

function VEH.crawlSend(c, w, what, f)
  local r = w.r
  local at, hit = r.probeAt, r.probeHit
  r.probeAt, r.probeHit = w.at, w.hit
  local m = VEH.turnLog(r, "crawl", what)
  r.probeAt, r.probeHit = at, hit
  for key, v in pairs(f or {}) do m[key] = v end
  c.send("turn", st.runId, m)
end

-- The lines for the turn tw from the standing car k, the least off the road first.
function VEH.crawlFit(k, pr, tw)
  local win, lock = st.win, VEH.lockK()
  if not (win and lock and num(tw.vx) and num(tw.vy)) then return {} end
  local sV = P.project(win, tw.vx, tw.vy, pr.i, tw.az).s
  for _, share in ipairs({VEH.TURN_K, VEH.CRAWL_K}) do
    local kMax = share * lock
    -- the joins: after the corner's own too sharp samples, before the next turn's
    local sMin, sMax = max(sV, pr.s), sV + VEH.CRAWL_JOIN
    for _, p in ipairs(win.pts) do
      if p.s > sV and abs(p.k or 0) > kMax then
        if p.s <= sV + VEH.CRAWL_CORNER then sMin = max(sMin, p.s) elseif p.s < sMax then sMax = p.s end
      end
    end
    local out = {}
    for _, f in ipairs(VEH.TF.fit({x = k.rx, y = k.ry, fx = k.fx, fy = k.fy}, win.pts,
      {kMax = kMax, sMin = sMin, sMax = sMax, leadMax = VEH.CRAWL_LEAD})) do
      local hint, n = pr.i, #f.pts
      f.off, f.len, f.n = 0, f.pts[n].s, n
      for _, p in ipairs(f.pts) do
        local q = P.project(win, p.x, p.y, hint, k.z)
        hint, p.z, p.hw = q.i, P.pointAt(win, q.s).z, q.hw
        f.off = max(f.off, abs(q.lat + devAt(win, q)) + halfWidth() - q.hw)
      end
      for _, p in ipairs(win.pts) do
        if p.s > f.joinS + 0.5 and p.s <= f.joinS + VEH.CRAWL_TAIL then
          f.pts[#f.pts + 1] = {x = p.x, y = p.y, z = p.z, hw = p.hw}
        end
      end
      if #f.pts > n and f.off <= VEH.CRAWL_OFF then out[#out + 1] = f end
    end
    if #out > 0 then
      table.sort(out, function(a, b)
        if abs(a.off - b.off) > 1e-6 then return a.off < b.off end
        return a.len < b.len
      end)
      return out
    end
  end
  return {}
end

-- The fitted line f's ground probe: its points and the tail under the front.
function VEH.crawlProbe(w, f)
  local line, reach = {}, (st.dims and st.dims.front or 3.6) + 1
  for i, p in ipairs(f.pts) do
    local a = line[i - 1]
    line[i] = {x = p.x, y = p.y, z = p.z}
    if i > f.n then
      reach = reach - sqrt((p.x - a.x) ^ 2 + (p.y - a.y) ^ 2)
      if reach <= 0 then break end
    end
  end
  local half, _, _, eL, eR = halfWidth(), VEH.turnEnv(line)
  for i, p in ipairs(line) do
    p.bl, p.br = eL[i] + VEH.CRAWL_TRACK, eR[i] + VEH.CRAWL_TRACK
    p.sl, p.sr = eL[i] - half + VEH.CRAWL_PAD, eR[i] - half + VEH.CRAWL_PAD
  end
  st.turnN = (st.turnN or 0) + 1
  w.key, w.tProbe = "crawl:" .. st.turnN, st.t
  local ob = OB()
  return ob ~= nil and ob.groundProbe(st.runId, w.key, line, {swept = 0, kerb = true, scanSwept = true, crawl = true})
end

function VEH.crawlDrop()
  local w, ob = st.crawl, OB()
  if w and w.key and ob and ob.groundCancel then ob.groundCancel(st.runId, w.key) end
  st.crawl = nil
end

-- Standing at record r's stop, the run about to end there: true while the
-- crawl is looked for, waits or has started; false: no crawl (logged once).
function VEH.crawlTry(c, k, pr, r, tw)
  if r.crawlNo or st.bo or VEH.turnHeld() or not st.dims then return false end
  local w = st.crawl
  if not (w and w.r == r) then
    VEH.crawlDrop()
    w = {r = r, i = 0, whys = {}, cands = VEH.crawlFit(k, pr, tw)}
    st.crawl = w
  end
  local function no(why)
    r.crawlNo = true
    VEH.crawlSend(c, w, "no", {why = why, n = #w.cands})
    VEH.crawlDrop()
    return false
  end
  if not w.ok then
    local f, ob = w.cands[w.i], OB()
    local res = f and ob and ob.groundResult(st.runId, w.key)
    if f and res and res.state ~= "done" and st.t - w.tProbe <= VEH.TURN_PROBE_TIME then return true end
    if f and res and res.ok then
      w.ok = f
    else
      if f then
        w.whys[w.i] = res and (res.reason or res.state == "done" and "ground" or "timeout") or "no_probe"
        if res then w.at, w.hit = res.at, res.hit end
        if ob then ob.groundCancel(st.runId, w.key) end
      end
      w.i = w.i + 1
      f = w.cands[w.i]
      if not f then return no(#w.cands == 0 and "no_fit" or table.concat(w.whys, ",")) end
      if not VEH.crawlProbe(w, f) then return no("no_probe") end
      return true
    end
  end
  local f, ext = w.ok, st.dims.front + st.dims.rear
  -- (the window may be a newer one than the line was fitted to: the join on it)
  local e = f.pts[f.n]
  local q = P.project(st.win, e.x, e.y, nil, e.z)
  if q.dist > VEH.CRAWL_REFIT then
    if w.refit then return no("route") end
    VEH.crawlDrop()
    st.crawl = {r = r, i = 0, whys = {}, cands = VEH.crawlFit(k, pr, tw), refit = true}
    return true
  end
  if st.widenVeto or VEH.cornerClear(q.s - pr.s + ext, nil, -ext) ~= true then
    -- (a queue may never clear: then it goes, the guard and the crossing yield on)
    w.tWait = w.tWait or st.t
    if st.t - w.tWait < VEH.CRAWL_WAIT then return true end
    if st.widenVeto then return no("veto") end -- (the veto would hold the brakes on the crawl's line too)
  end
  local path = P.build(f.pts, {hw = PATH_HW, step = 0.5, smoothIter = 0, smoothZIter = 0})
  if not path then return no("path") end
  -- (dev: the place on the road, as a window's samples carry it; twide: the
  -- probed line counts as the road and is followed with TURN_LOOK)
  local hint = pr.i
  for _, p in ipairs(path.pts) do
    local q = P.project(st.win, p.x, p.y, hint, p.z)
    hint, p.dev = q.i, q.lat + devAt(st.win, q)
    if p.s <= f.len then p.twide = abs(p.dev) + P.TURN_PAD end
  end
  path.lineMode, path.turnCaps = st.win.lineMode, {{0, path.length, VEH.CRAWL_V}}
  w.path, w.joinS = path, P.project(path, e.x, e.y, nil, e.z).s
  w.tDrive, w.tHeld, w.at, w.hit = 0, 0, nil, nil
  st.turnStopS = nil
  VEH.crawlSend(c, w, "start", {len = VEH.n2(f.len), radius = VEH.n2(1 / f.kMax), n = #w.cands, i = w.i,
    off = VEH.n2(f.off), why = #w.whys > 0 and table.concat(w.whys, ",") or nil})
  local ob = OB()
  if ob then ob.groundCancel(st.runId, w.key) end
  w.key = nil
  setDrive(path, c, "crawl")
  return true
end

-- Whether a car comes within CRAWL_NEAR of the body on the crawl's line from pr (the rear axle on the line, the body
-- along its tangent: the outer front corner's swing, which the vehicle guard's box, centred on the line, leaves out;
-- whatever the car's class, beside or behind). The others drive straight on at their velocity.
function VEH.crawlNear(k, pr)
  local d, hit = st.dims, nil
  local v = max(k.speed, VEH.CRAWL_V / 2)
  for id, tr in pairs(d and st.traffic and st.traffic.tracks or {}) do
    if num(tr.x) and num(tr.y) and num(tr.byaw) and abs((num(tr.z) and tr.z or k.z) - k.z) < 3 then
      local len, wid = num(tr.len) and tr.len or 4.5, num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID
      local vx, vy = num(tr.vx) and tr.vx or 0, num(tr.vy) and tr.vy or 0
      local far = d.front + len + (v + sqrt(vx * vx + vy * vy)) * VEH.CRAWL_NEAR_T + 2
      if (tr.x - k.rx) ^ 2 + (tr.y - k.ry) ^ 2 < far * far then
        local c, sn, was = math.cos(tr.byaw), math.sin(tr.byaw), nil
        for i = 0, 10 do
          local t = VEH.CRAWL_NEAR_T * i / 10
          local p = P.pointAt(st.path, pr.s + v * t)
          local gap = EV.quadGap(EV.corners(p.x, p.y, p.tx, p.ty, d.front, d.rear, d.halfWidth),
            EV.corners(tr.x + vx * t, tr.y + vy * t, c, sn, len / 2, len / 2, wid / 2))
          -- (one near already and not coming nearer: the crawl leads away from it)
          if gap < VEH.CRAWL_NEAR and (was == nil or gap < was - 0.01 or gap == 0) and i > 0 then hit = id break end
          was = gap
        end
      end
    end
    if hit then return hit end
  end
end

-- A frame on the crawl's line. True when the driving path changed.
function VEH.crawlStep(c, k, pr, rebuild)
  local w, dt = st.crawl, num(c.simDt) and c.simDt or 0
  local still = k.speed < PARK_SPEED
  local near = not w.stop and VEH.crawlNear(k, pr)
  if near then
    if not w.near then st.turnStopS, st.profDirty = pr.s, true end
    w.near, w.nearT = near, st.t
  elseif w.near and not w.stop and st.t - w.nearT >= VEH.CRAWL_NEAR_HOLD then
    w.near, st.turnStopS, st.profDirty = nil, nil, true
  end
  local held = st.vehBrake ~= nil or st.trafficWait ~= nil or w.near ~= nil
  st.turnHold = true
  for _, r in ipairs(st.turns or {}) do VEH.turnTrack(r, k) end
  w.tBlock = still and not held and st.obsStopS and pr.s >= st.obsStopS - 1 and (w.tBlock or 0) + dt or 0
  if held then w.tHeld = w.tHeld + dt else w.tDrive = w.tDrive + dt end
  local function f(why)
    return {why = why, t = VEH.n2(w.tDrive), held = VEH.n2(w.tHeld), len = VEH.n2(w.joinS), left = VEH.n2(w.joinS - pr.s)}
  end
  local off = abs(pr.lat) > VEH.CRAWL_TRACK + VEH.CRAWL_PAD -- (off the probed ground, also beside the join)
  if not w.stop and pr.s >= w.joinS and not off then
    w.r.crawled = true
    VEH.crawlSend(c, w, "done", f())
    if w.near then st.turnStopS, st.profDirty = nil, true end
    st.crawl, st.turnHold = nil, nil
    -- the newest window, else the kept one's line from here, anchored to the crawl's
    local n = w.next
    if n then M.setPath(n.r, c, n.seq, n.pts, n.goalDist, n.lanes, n.rhd, n.junctions, n.mats, n.smats) end
    if st.path == w.path and not (rebuild and rebuild(c, pr)) then setDrive(st.win, c, "crawl_end") end
    return true
  end
  if not w.stop then
    w.stop = (w.tDrive >= VEH.CRAWL_T and "time") or (w.tHeld >= VEH.CRAWL_HELD and "traffic")
      or (w.tBlock >= VEH.CRAWL_BLOCK and "blocked")
      or (off and "off_line") or nil
    if w.stop then
      st.turnStopS, st.profDirty = pr.s, true
      VEH.crawlSend(c, w, "abort", f(w.stop))
    end
  end
  if w.stop and still then
    w.r.crawlNo, st.turnEnd = true, w.r
    VEH.turnSample(c, w.r, "stopped")
  end
  return false
end

-- Per drive frame: the probes' results, the records behind the car dropped,
-- the records of the driving path's build (the others dormant: "dormant" /
-- "awake" logs), an accepted arc not driven yet rebuilt (true; "held" while
-- a plan owns the line), the profile's hard stop before a turn the car
-- cannot steer at all whose wide arc is not driven (st.turnStopS), the hold
-- while its probe runs (st.turnHold: no end-of-path or obstacle park) and
-- the run's end standing at a refused one (st.turnEnd).
function VEH.turnStep(c, k, pr, rebuild)
  if VEH.crawlOn() then return VEH.crawlStep(c, k, pr, rebuild) end
  if st.crawl and st.crawl.path then VEH.crawlDrop() end -- (another path took the line)
  if st.bo and st.bo.turn then
    if st.bo.phase == "held" then st.turnEnd = st.bo.turn end
    return false
  end
  local list = st.turns
  if not list or #list == 0 then
    if st.turnStopS then st.turnStopS, st.profDirty = nil, true end
    st.turnHold = nil
    return false
  end
  local ob, again = OB(), false
  for i = #list, 1, -1 do
    local r = list[i]
    if (r.vx - k.rx) * k.fx + (r.vy - k.ry) * k.fy < -VEH.TURN_BEHIND then
      if st.turnRetry == r then st.turnRetry = nil end
      VEH.turnSample(c, r)
      table.remove(list, i)
    elseif r.state == "pending" then
      VEH.turnProbe(c, r)
    elseif r.state == "probing" then
      local res = ob and ob.groundResult(st.runId, r.key)
      if not res or res.state == "done" then
        r.state = res and res.ok and "ok" or "rejected"
        r.why = not res and "lost" or (not res.ok and (res.reason or "ground")) or nil
        -- (73a) the refusing sample (height / step / slope: fearless/probe at;
        -- blocked: its nearest hit) for the "room" log
        r.probeAt, r.probeHit = res and not res.ok and res.at or nil, res and not res.ok and res.hit or nil
        if r.state == "ok" then r.tOk = st.t end
        c.send("turn", st.runId, VEH.turnLog(r, r.state == "ok" and "wide" or "room"))
      elseif st.t - (r.tProbe or r.t) > VEH.TURN_PROBE_TIME then
        r.state, r.why = "rejected", "timeout"
        c.send("turn", st.runId, VEH.turnLog(r, "room"))
      end
    end
  end
  local cur = (st.path and st.path.turns) or (st.win and st.win.turns) or {}
  local held, lock = VEH.turnHeld(), VEH.lockK()
  local d = st.dims
  local stopS, stopRec, stopTurn, hold = nil, nil, nil, false
  for _, r in ipairs(list) do
    local tw = nil
    for _, t in ipairs(cur) do
      if VEH.turnMatch(r, t) then tw = t break end
    end
    if (tw == nil) ~= (r.dormant == true) then
      r.dormant = tw == nil or nil
      c.send("turn", st.runId, VEH.turnLog(r, tw and "awake" or "dormant"))
    end
    if st.turnRetry == r and (tw == nil or tw.wide == true) then st.turnRetry = nil end
    -- (the build leaves no room for the wide arc, its outgoing leg too
    -- short: "legs", this build's; the record keeps its probe result for a
    -- later build whose line matches; its stop before the road's arc)
    local legs = tw ~= nil and not (num(tw.cNeed) and tw.line)
    if legs ~= (r.legs == true) then
      r.legs = legs or nil
      if legs then c.send("turn", st.runId, VEH.turnLog(r, "room", "legs")) end
    end
    -- (a record made before st.dims: the next build, for the car's dims)
    if tw and not legs and r.dimsKey ~= VEH.turnDimsKey() and st.t - (r.tReb or -math.huge) >= VEH.TURN_RETRY then
      again, r.tReb = true, st.t
    end
    if tw then
      if r.backoffDone and not held and k.speed < PARK_SPEED and VEH.turnLaneClear(tw) then
        VEH.turnRecover(c, k, r, tw, r.why)
      end
      -- (D fix 4) the driving path's own road k
      if type(tw.k) == "number" then r.k = tw.k end
      local driven = tw.wide == true
      -- (0.4.5 PG fix 3: driven once, the wide arc stays the car's on the
      -- next builds; a car that came too close first is refused, logged once)
      r.wideOn = driven or nil
      if driven then r.missSent, r.tDriven = nil, st.t end
      if r.close and not r.closeSent then
        r.closeSent = true
        c.send("turn", st.runId, VEH.turnLog(r, "room", "close"))
      end
      -- A missed band holds at its stop before re-probing.
      if r.state == "ok" and not driven and not legs and not r.close and not r.noWide then
        if held then
          if not r.held then
            r.held = true
            c.send("turn", st.runId, VEH.turnLog(r, "held"))
          end
        elseif st.t - (r.tReb or -math.huge) >= VEH.TURN_RETRY then
          -- (a lane window: no wide arc of its own while VEH.TURN_LANE_WIDE
          -- is off, its laneKey rebuilds the full window once the oncoming
          -- car is gone; D fix 8: checked at the retry's rate either way)
          r.tReb = st.t
          if not (st.path and st.path.lineMode == "lane") or (VEH.TURN_LANE_WIDE and VEH.turnLaneClear(tw)) then
            again = true
          end
        end
      elseif driven then
        -- (D round 3) the wide arc adopted: the planned stop's latch and
        -- the hold's clock go (a later drop takes a stop anew, checked)
        r.held, r.planStop, r.tHold = nil, nil, nil
      end
      -- (q107) The road arc remains drivable within the full-lock limit.
      if not driven and not r.crawled and (not lock or r.k > lock * (1 + 1e-6)) then
        if not legs and not r.close and (r.state == "pending" or r.state == "probing"
          or (r.state == "ok" and st.t - (r.tOk or st.t) <= VEH.TURN_PROBE_TIME)) then hold = true end
        -- (0.4.10 39b) an accepted arc not driven yet (a plan owns the line,
        -- a lane window's oncoming car at the turn, the rebuild after them)
        -- is waited for at its stop, not parked as the path's end; a band
        -- miss (r.noWide) is not
        -- (D fix 5) bounded: TURN_HOLD_MAX_S standing held, then refused
        -- ("hold_max"): today's turn_room stop (D round 3: the clock starts
        -- standing within TURN_HOLD_NEAR of this record's stop, below)
        local waitOk = not legs and not r.close and not r.noWide and r.state == "ok"
        local sStop = nil
        local a = (not legs and r.arc0) or {x = tw.ax, y = tw.ay, z = tw.az}
        if num(a.x) and num(a.y) and st.path then
          local q = P.project(st.path, a.x, a.y, pr.i, a.z)
          local s = q.s - (d and d.front or 3.6) - VEH.TURN_STOP_GAP
          local ahead = q.s > pr.s - 1
          -- (0.4.10 39b) a turn whose wide arc may still come (probing or
          -- accepted, not driven: a lane window's oncoming car, a plan
          -- holding the line): the stop where its wide arc can still be
          -- taken, the rear axle VEH.turnBlend + TURN_PLAN_GAP before the
          -- probe line's start (VEH.turnWide's r.close); a car already past
          -- that place keeps the stop before the arc
          if not legs and r.line and r.line[1] then
            local p0 = r.line[1]
            local q0 = P.project(st.path, p0.x, p0.y, pr.i, p0.z)
            local sB = q0.s - VEH.turnBlend() - VEH.TURN_PLAN_GAP
            -- (D fix 6, Codex review) adopted only where the stop's
            -- deceleration reaches it from the car's speed; then latched
            -- for the record (a small overshoot keeps it: the car stops
            -- where it is, never the stop 2.7 m on; D round 3: nor when the
            -- arc is refused, too close or missed its band afterwards)
            if q0.dist <= 5 then
              if r.planStop then
                s = min(s, sB)
              elseif sB < s and not r.close and not r.noWide and r.state ~= "rejected" and sB > pr.s
                and k.speed * k.speed <= 2 * stopCap() * (sB - pr.s) then
                s, r.planStop = sB, true
              end
            end
          end
          -- (a car refused for being too close may already be past the arc's
          -- start: the stop at once while its rear axle is before the probe
          -- line's end, 0.4.5 PG fix 3)
          if r.close and not ahead and r.line then
            local e = r.line[#r.line]
            local qe = P.project(st.path, e.x, e.y, pr.i, e.z)
            if qe.dist <= 5 and qe.s > pr.s then s, ahead = pr.s, true end
          end
          if q.dist <= 5 and ahead then
            -- (q107: nor creeps on from where its crawl was fitted)
            if st.turnRetry == r or (st.crawl and st.crawl.r == r) then s = min(s, pr.s) end
            sStop = s
            if not stopS or s < stopS then stopS, stopRec, stopTurn = s, r, tw end
          end
        end
        if waitOk then
          -- Only a conflicting car pauses a lane window's hold clock.
          if k.speed < PARK_SPEED and sStop and pr.s >= sStop - VEH.TURN_HOLD_NEAR
            and (not st.laneBuild or VEH.turnLaneClear(tw)) then
            r.tHold = r.tHold or st.t
          else
            r.tHold = nil -- (moving or away from its stop: the clock counts standing only)
          end
          if r.tHold and st.t - r.tHold >= VEH.TURN_HOLD_MAX_S then
            r.state, r.why = "rejected", "hold_max"
            c.send("turn", st.runId, VEH.turnLog(r, "room"))
          else
            hold = true
          end
        end
      end
    end
  end
  local old, crawl = st.turnStopS, false
  if (stopS == nil) ~= (old == nil) or (stopS and abs(stopS - old) > OBSTACLE_MOVE) then
    st.turnStopS, st.profDirty = stopS, true
  end
  -- (a stop just lifted: the profile still carries it until its rebuild)
  st.turnHold = (hold or (old ~= nil and stopS == nil)) or nil
  if stopRec and (stopRec.state == "rejected" or stopRec.legs or stopRec.close or stopRec.noWide) and k.speed < PARK_SPEED
    and pr.s >= stopS - 10 then
    local why = stopRec.close and "close" or stopRec.noWide and "band_miss" or stopRec.why
    -- (74c) a probe's refusal (height / step / blocked / ...) is retried as
    -- well: re-probed from the standing car, the second time backed off
    -- (TURN_RECOVER_MAX), before the run ends at the turn; a false height
    -- (a roadside ray) no longer ends it at once
    local retry = not stopRec.legs
    -- (Codex re-review) by the reason, not the retry count: a re-probed
    -- refusal keeps its cap
    local legacy = why == "close" or why == "band_miss" or why == "hold_max"
    local clear = retry and VEH.turnLaneClear(stopTurn)
    -- (traffic in the swept area: wait for it, while retries remain; a
    -- probe's refusal at most TURN_HOLD_MAX_S, Codex review)
    local wait = retry and not clear and stopTurn.line and (stopRec.retries or 0) < VEH.TURN_RECOVER_MAX
    if wait and not legacy then
      stopRec.tWait = stopRec.tWait or st.t
      wait = st.t - stopRec.tWait < VEH.TURN_HOLD_MAX_S
    end
    if wait then
      st.turnHold = true
    elseif clear and rebuild and not st.bo and VEH.turnRecover(c, k, stopRec, stopTurn, why, held) then
      st.turnHold = true
    elseif VEH.crawlTry(c, k, pr, stopRec, stopTurn) then
      st.turnHold, crawl = true, true
    else
      st.turnEnd = stopRec
      VEH.turnSample(c, stopRec, "stopped")
    end
  end
  if st.crawl and not crawl then VEH.crawlDrop() end
  for _, r in ipairs(list) do VEH.turnTrack(r, k) end
  if VEH.crawlOn() then return true end
  if again and rebuild then return rebuild(c, pr) end
  return false
end

-- (0.4.10 39b, learning-plan 2.7) The sharp turn's sample, one per record:
-- turnTrack follows the car's pass (its rear axle past the probe line's
-- start or, without a line, the road arc's: the speed in, lane mode, the
-- hits so far; then the least driven radius speed / |yaw rate| and the
-- largest lateral use, the rear axle's distance off the nearer leg's
-- centre line, until it is TURN_BEHIND past the crossing); turnSample sends
-- event turn_sample {k, k_max, need_r (1 / kMax), need_w (cNeed: the wide
-- arc's apex room), room (the road's given apex room), env_l / env_r (the
-- body's swept envelope off the wide line), band_l / band_r (the probed
-- reach), state, chosen_r (the wide arc's or the road's), drv_r, lat_max,
-- v_in, lane (y / n), outcome "driven" | "stopped" | "run_end" (VEH.turnFlush) |
-- "contact" | "skipped" (never entered: the route left it)}.
VEH.TURN_SAMPLE_VMIN = 1 -- m/s: under it no driven radius is taken
function VEH.turnTrack(r, k)
  if r.sampled then return end
  local p0 = (r.line and r.line[1]) or (num(r.ax) and {x = r.ax, y = r.ay}) or nil
  if not p0 then return end
  if not r.vIn then
    if (p0.x - k.rx) * r.d1x + (p0.y - k.ry) * r.d1y > 0 then return end
    r.vIn, r.laneIn, r.hits0 = k.speed, st.path and st.path.lineMode == "lane" or false, st.hits and #st.hits or 0
  end
  local yr = num(k.r) and abs(k.r) or 0
  if k.speed > VEH.TURN_SAMPLE_VMIN and yr > 1e-3 then r.drvR = min(r.drvR or math.huge, k.speed / yr) end
  local x, y = k.rx - r.vx, k.ry - r.vy
  local lat = min(abs(x * r.d1y - y * r.d1x), abs(x * r.d2y - y * r.d2x))
  r.latMax = max(r.latMax or 0, lat)
end
function VEH.turnSample(c, r, outcome)
  if r.sampled then return end
  r.sampled = true
  local hit = r.vIn and st.hits and #st.hits > (r.hits0 or 0)
  local o = outcome or (hit and "contact") or (r.vIn and "driven") or "skipped"
  local f = VEH.turnLog(r, "sample")
  f.phase, f.state = nil, r.state
  f.k_max, f.kMax, f.need_r = f.kMax, nil, num(r.kMax) and r.kMax > 0 and VEH.n2(1 / r.kMax) or nil
  f.need_w, f.cNeed = f.cNeed, nil
  f.band_l, f.band_r = VEH.n2(r.bandL), VEH.n2(r.bandR)
  local chosen = r.wideOn and r.kMax or r.k
  f.chosen_r = num(chosen) and chosen > 0 and VEH.n2(1 / chosen) or nil
  f.drv_r = r.drvR and r.drvR < math.huge and VEH.n2(r.drvR) or nil
  f.lat_max, f.v_in = VEH.n2(r.latMax), VEH.n2(r.vIn)
  f.lane = r.vIn and (r.laneIn and "y" or "n") or (st.path and st.path.lineMode == "lane" and "y" or "n")
  f.outcome = o
  c.send("turn_sample", st.runId, f)
end

-- (D fix 9) The run's end: every record not sampled yet sends its sample,
-- outcome "contact" where the hits grew since it was entered, else "run_end".
function VEH.turnFlush(c)
  for _, r in ipairs(st.turns or {}) do
    if not r.sampled then
      local hit = st.hits and #st.hits > (r.hits0 or 0) and r.vIn ~= nil
      VEH.turnSample(c, r, hit and "contact" or "run_end")
    end
  end
end

-- The probed band (path widenTurns: p.tbL / p.tbR) at the place q (a
-- P.project result) on path: {tbL, tbR}, between its samples by q.s
-- (where both carry it), or nil.
function VEH.turnBandAt(path, q)
  local pts = path and path.pts
  if not (pts and q and q.i) then return nil end
  local a, b = pts[q.i], pts[q.i + 1]
  if a and a.tbL and b and b.tbL and num(a.s) and num(b.s) and b.s > a.s then
    local t = max(0, min(1, (q.s - a.s) / (b.s - a.s)))
    return {tbL = a.tbL + (b.tbL - a.tbL) * t, tbR = a.tbR + (b.tbR - a.tbR) * t}
  end
  local p = (a and a.tbL and a) or (b and b.tbL and b) or nil
  return p and {tbL = p.tbL, tbR = p.tbR} or nil
end

-- The speed caps {s0, s1, TURN_V} over the driving path's wide turn bands
-- (p.twide, path widenTurns), nil when none (cached on the path): the arc
-- of radius 1 / kMax starts from the straight leg at once and asks close to
-- full lock; above TURN_V the steering lags and the tyres slide wide of it
-- (0.4.5 PG: the in-game car took this junction at 3.1-3.6 m/s; without
-- the cap the fake car entered at 6.5 m/s, slid at beta_r 8.6 deg and
-- stopped off_road; TURN_V 3 / 3.5 / 4 drove it alike). On the band
-- (VEH.turnOn) pure pursuit looks TURN_LOOK ahead instead of its 6 m floor:
-- the long chord unwound the steering early and the fake car ran 0.8 m wide
-- of the arc's exit (TURN_LOOK 6 / 4.5 / 3.5 / 3 m: 1.51 / 1.20 / 0.93 /
-- 0.84 m off the exit leg's centre at TURN_V 3, 0.88 m at 3.5 m and 4 m/s;
-- test_vown_turn). The profile's cap is "turn" in plan.lim when alone.
VEH.TURN_V = 4 -- m/s
VEH.TURN_LOOK = 3.5 -- m
function VEH.turnCaps(path)
  if type(path) ~= "table" or type(path.pts) ~= "table" then return nil end
  if path.turnCaps ~= nil then return path.turnCaps or nil end
  local caps, cur = {}, nil
  for _, p in ipairs(path.pts) do
    if p.twide and num(p.s) then
      if cur then cur[2] = p.s else cur = {p.s, p.s, VEH.TURN_V}; caps[#caps + 1] = cur end
    else
      cur = nil
    end
  end
  path.turnCaps = #caps > 0 and caps or false
  return path.turnCaps or nil
end

-- The widened spans of a window's build (L3a item 9): per side the samples
-- widened by their flat extent (p.rmL0, p.rmR0), as one "edge" event of
-- phase "widen" a side: {side, s0, s1 (the first and the last such sample),
-- n, extra (m: the most the widened edge p.reL, p.reR lies beyond hw)}.
VEH.WIDEN_KEYS = {{"left", "rmL0", "reL"}, {"right", "rmR0", "reR"}}
function VEH.widenLog(c, path)
  if not (c and type(path) == "table" and type(path.pts) == "table") then return end
  for _, key in ipairs(VEH.WIDEN_KEYS) do
    local s0, s1, n, extra = nil, nil, 0, 0
    for _, p in ipairs(path.pts) do
      if p[key[2]] and num(p[key[3]]) and num(p.hw) and num(p.s) then
        s0, s1, n = s0 or p.s, p.s, n + 1
        extra = max(extra, p[key[3]] - p.hw)
      end
    end
    if n > 0 then
      c.send("edge", st.runId, {phase = "widen", side = key[1], s0 = round2(s0), s1 = round2(s1), n = n,
        extra = round2(extra), win = st.seq})
    end
  end
end

-- The hit memory (L3a item 8; fix round A 5): a beamstate.damage rise of
-- HIT_DAMAGE within HIT_WINDOW_S (a glancing knock is ~5 000, vdrive's
-- crash 15 000: any contact at all), or a mixed contact on a side (mixed:
-- "left" / "right"), while a body corner (front or rear, each projected on
-- the driving path: the route's own frame, a bend included) lies beyond the
-- given edge on a side the current line ACTIVELY widens there (its sample's
-- room beyond its room without the flat extent: VEH.widenedAt) is a bad
-- record (reason "hit") at that corner: it vetoes the side's flat extent
-- within SWEEP for the rest of the run (bad wins) and its cell event
-- rebuilds the window. A damage rise records the side whose corner lies
-- farthest out; a side records again after HIT_DT and only HIT_SEP m off
-- its earlier hits (one record per event, the sides independent).
VEH.HIT_DAMAGE = 50
VEH.HIT_WINDOW_S = 0.5 -- s
VEH.HIT_DT = 2 -- s, per side
VEH.HIT_SEP = EDGE.SWEEP -- m between two hit records of a side
-- (as fearless_vdrive's damageNow; VEH: the main chunk's locals are full)
function VEH.damageNow()
  local ok, d = pcall(function() return G("beamstate").damage end)
  if ok and num(d) then return d end
  return nil
end
-- (q137b, docs/briefs/q137b_shadow_learn.md) Shadow learning of three crash knobs: the car sends one
-- "knob_sample" line per outcome (knob, outcome clean | contact | phantom, id, ...) and GE's fearless/tune
-- classifies it. Nothing here changes the driving: the knobs are not read through VEH.tuned yet.
VEH.KNOB_OPEN_S = 60 -- s an evade entry without a done stays open (abandoned, replaced plan)
VEH.KNOB_MAX_OPEN = 8 -- open evade entries (bounded state, the oldest goes)
VEH.KNOB_YOUNG_S = 1.0 -- s on the traffic clock: a respawn this young is the confirmation's case (guard q133a)
VEH.KNOB_FLICKER_S = 1.0 -- s a lead may live and still be a phantom
VEH.KNOB_BRAKE_DV = 1.0 -- m/s the own car must have shed for a gone lead to cost something
VEH.KNOB_CONTACT_S = 3.0 -- s after a young lead's start in which a damage rise counts against its confirmation
function VEH.knobSend(c, knob, outcome, id, f)
  f = f or {}
  f.knob, f.outcome, f.id = knob, outcome, id
  c.send("knob_sample", st.runId, f)
end
-- An evade record's start / done (the evade io's send): an open entry per record, closed by its done (clean
-- or contact by the damage rise since the start), by the run's crash, or dropped silently when its evasion
-- ended without a done (phase "reject": rejected / aborted / replaced) or when stale (older than KNOB_OPEN_S:
-- no sample on the done and crash paths either). A pass (src "pass") and a q134c crawl (f.over) are other
-- things; no damage reading, no entry.
function VEH.knobEvade(c, f)
  if f.phase == "start" then
    local d = f.id ~= nil and VEH.damageNow()
    if f.src == "pass" or f.over or not d then return end
    local E = st.knobEv or {}
    st.knobEv = E
    local n, oldId = 0, nil
    for id, e in pairs(E) do
      if st.t - e.t0 > VEH.KNOB_OPEN_S then
        E[id] = nil
      elseif id ~= f.id then -- (the same id's entry is replaced below)
        n = n + 1
        if not oldId or e.t0 < E[oldId].t0 then oldId = id end
      end
    end
    if n >= VEH.KNOB_MAX_OPEN and oldId then E[oldId] = nil end
    E[f.id] = {knob = f.squeeze and "squeeze_gap" or "evade_margin", dmg0 = d, t0 = st.t, margin = f.margin}
  elseif f.phase == "reject" then
    -- ended without a done: no evidence either way. A reject of an open entry drops every open entry (q137b
    -- re-review: a merged evasion of A and B aborted sends the reject for B only; one active record at a time, so A's
    -- entry belongs to it too); a reject of another candidate leaves the open ones
    if st.knobEv and st.knobEv[f.id] then st.knobEv = nil end
  elseif f.phase == "done" then
    local e = st.knobEv and st.knobEv[f.id]
    if not e then return end
    st.knobEv[f.id] = nil
    if st.t - e.t0 > VEH.KNOB_OPEN_S then return end -- stale: the entry is not this evasion's
    local d = VEH.damageNow()
    if not d then return end -- no reading, no evidence
    local rise = d - e.dmg0
    VEH.knobSend(c, e.knob, rise >= VEH.HIT_DAMAGE and "contact" or "clean", f.id,
      {min_clear = VEH.n2(f.min_clear), dmg = round2(rise), t = round2(st.t - e.t0), margin = VEH.n2(e.margin)})
  end
end
-- The lead's confirmation (leadStep: phase "new" / "gone" beside the lead log, "step" every frame; v = the
-- own speed): only a young unknown respawn is remembered. It is a phantom when it is gone within KNOB_FLICKER_S
-- of its start and the own car shed KNOB_BRAKE_DV m/s meanwhile; a damage rise (VEH.hitStep's st.knobHitT, the
-- crash: VEH.knobCrash) within KNOB_CONTACT_S of its start is a contact.
-- Whether the remembered lead K is still its own track (an id reused by another track generation is not).
function VEH.knobLeadOwn(K, id)
  local g = VEH.trackGen(id)
  return K.gen == nil or g == nil or g == K.gen
end
function VEH.knobLead(c, phase, id, v)
  local K = st.knobLead
  if phase == "new" then
    local T = st.traffic
    local tr = T and T.tracks and T.tracks[id]
    local young = tr and tr.spawn and not tr.spawn.known and num(T.clock) and num(tr.first)
      and T.clock - tr.first < VEH.KNOB_YOUNG_S
    st.knobLead = young and num(v) and {id = id, t0 = st.t, v0 = v, vMin = v, gen = VEH.trackGen(id)} or nil
  elseif phase == "gone" then
    st.knobLead = nil
    if K and K.id == id and VEH.knobLeadOwn(K, id) then
      local life, dv = st.t - K.t0, K.v0 - K.vMin
      local hit = st.knobHitT
      if hit and hit >= K.t0 and hit - K.t0 <= VEH.KNOB_CONTACT_S then
        -- a damage rise came first: the young lead's confirmation cost a contact, not a phantom
        VEH.knobSend(c, "lead_confirm_s", "contact", id, {life = round2(life)})
      elseif life <= VEH.KNOB_FLICKER_S and dv >= VEH.KNOB_BRAKE_DV then
        VEH.knobSend(c, "lead_confirm_s", "phantom", id, {life = round2(life), dv = round2(dv)})
      end
    end
  elseif K and K.id == id and num(v) then
    if not VEH.knobLeadOwn(K, id) then
      st.knobLead = nil -- another track generation under the same id
      return
    end
    K.vMin = min(K.vMin, v)
    local hit = st.knobHitT
    if hit and hit >= K.t0 and hit - K.t0 <= VEH.KNOB_CONTACT_S then
      st.knobLead = nil
      VEH.knobSend(c, "lead_confirm_s", "contact", id, {life = round2(st.t - K.t0)})
    elseif st.t - K.t0 > math.max(VEH.KNOB_CONTACT_S, VEH.KNOB_FLICKER_S) then
      st.knobLead = nil -- a lead that lasted: no longer this knob's case
    end
  end
end
-- The run's crash (VEH.tick): every open evade entry and a young lead's confirmation end with a contact.
function VEH.knobCrash(c)
  for id, e in pairs(st.knobEv or {}) do
    if st.t - e.t0 <= VEH.KNOB_OPEN_S then VEH.knobSend(c, e.knob, "contact", id, {t = round2(st.t - e.t0), margin = VEH.n2(e.margin)}) end
  end
  st.knobEv = nil
  local K = st.knobLead
  st.knobLead = nil
  if K and st.t - K.t0 <= VEH.KNOB_CONTACT_S and VEH.knobLeadOwn(K, K.id) then
    VEH.knobSend(c, "lead_confirm_s", "contact", K.id, {life = round2(st.t - K.t0)})
  end
end
-- Whether path sample p's side sg (-1 left, 1 right) is widened by its flat
-- extent (fearless/line roomFloors: p.rmL0, p.rmR0 its room without it).
function VEH.widenedAt(p, sg)
  if type(p) ~= "table" then return false end
  local r, r0
  if sg < 0 then r, r0 = p.rmL, p.rmL0 else r, r0 = p.rmR, p.rmR0 end
  return num(r) and num(r0) and r > r0 + 1e-6 or false
end
function VEH.hitStep(k, pr, dev, mixed, s)
  local map, path = st.edgeMap, st.path
  if not (map and k and path and type(path.pts) == "table" and num(k.rx) and num(k.ry) and num(k.fx)
    and num(k.fy)) then return false end
  local d, rise = VEH.damageNow(), false
  if d then
    local h = st.hitDmg
    if not h or d < h.d then
      st.hitDmg = {t = st.t, d = d}
    elseif d - h.d >= VEH.HIT_DAMAGE then
      rise, st.hitDmg = true, {t = st.t, d = d}
    elseif st.t - h.t > VEH.HIT_WINDOW_S then
      st.hitDmg = {t = st.t, d = d}
    end
  end
  if rise and st.enc then st.enc.crash = true end -- (q131 B3: the encounter summary's crash)
  if rise then st.knobHitT = st.t end -- (q137b: a young lead's confirmation read by VEH.knobLead)
  if not (rise or mixed) then return false end
  local dm, pts = st.dims, path.pts
  local front = dm and num(dm.front) and dm.front or 3.6
  local rear = dm and num(dm.rear) and dm.rear or 1
  -- per side the body corner farthest beyond the given edge on an actively widened sample
  local best = {}
  for _, q in ipairs(EV.corners(k.rx, k.ry, k.fx, k.fy, front, rear, halfWidth())) do
    local cp = P.project(path, q.x, q.y, pr and pr.i or nil)
    local p = cp and pts[cp.i]
    if p and num(cp.lat) and num(cp.hw) and num(cp.tx) and num(cp.ty) then
      local o = cp.lat + devAt(path, cp)
      local sg = o >= 0 and 1 or -1
      local out = abs(o) - cp.hw
      if out > 0 and (VEH.widenedAt(p, sg) or VEH.widenedAt(pts[cp.i + 1], sg))
        and not (best[sg] and best[sg].out >= out) then
        best[sg] = {out = out, x = q.x, y = q.y, nx = sg * cp.ty, ny = -sg * cp.tx}
      end
    end
  end
  local pick = nil
  if mixed then
    pick = mixed == "right" and 1 or -1
  elseif best[1] or best[-1] then
    pick = (best[1] and not (best[-1] and best[-1].out > best[1].out)) and 1 or -1
  end
  local b = pick and best[pick]
  if not b then return false end
  local side = pick > 0 and "right" or "left"
  st.hitTs, st.hits = st.hitTs or {}, st.hits or {}
  if st.hitTs[side] and st.t - st.hitTs[side] < VEH.HIT_DT then return false end
  for _, h in ipairs(st.hits) do
    if h.side == side and (h.x - b.x) ^ 2 + (h.y - b.y) ^ 2 < VEH.HIT_SEP * VEH.HIT_SEP then return false end
  end
  st.hitTs[side] = st.t
  st.hits[#st.hits + 1] = {x = b.x, y = b.y, side = side}
  EDGE.record(map, b.x, b.y, b.nx, b.ny, false, "hit", s, side)
  return true
end

-- A static obstacle the scan confirmed (fearless_vobstacle: obs.x, obs.y)
-- beyond the given edge on a side the current line widens there by a flat
-- extent (fix round A 7: a pole in the widened band, between the outer
-- survey's normals): a bad edge record (reason "pole") at it, which vetoes
-- the widening within SWEEP (bad wins), and the edge check's rebuild due at
-- once. The stop for it stays as it is (obstacleStep) until the rebuilt
-- line's scan no longer sees it. One record per POLE_SEP m.
VEH.POLE_SEP = 1.0 -- m
function VEH.poleStep(obs)
  local map, path, run = st.edgeMap, st.path, st.edgeRun
  if not (map and run and path and type(path.pts) == "table" and obs and num(obs.x) and num(obs.y)) then return false end
  local cp = P.project(path, obs.x, obs.y)
  local p = cp and path.pts[cp.i]
  if not (p and num(cp.lat) and num(p.hw) and num(cp.tx) and num(cp.ty)) then return false end
  local o = cp.lat + devAt(path, cp)
  local sg = o >= 0 and 1 or -1
  if abs(o) <= p.hw or not (VEH.widenedAt(p, sg) or VEH.widenedAt(path.pts[cp.i + 1], sg)) then return false end
  st.poles = st.poles or {}
  for _, q in ipairs(st.poles) do
    if (q.x - obs.x) ^ 2 + (q.y - obs.y) ^ 2 < VEH.POLE_SEP * VEH.POLE_SEP then return false end
  end
  st.poles[#st.poles + 1] = {x = obs.x, y = obs.y}
  local side = sg > 0 and "right" or "left"
  EDGE.record(map, obs.x, obs.y, sg * cp.ty, -sg * cp.tx, false, "pole", cp.s, side)
  run.buildT = -math.huge
  return true
end

-- After a failed rebuild with an unprocessed bad record, veto the whole
-- widened line. Only a failure needs to inspect the line's samples.
function VEH.failedWiden()
  if st.widenVeto then return true end
  local run, map, path = st.edgeRun, st.edgeMap, st.path
  if not (run and map and map.bad > run.buildBad and path) then return false end
  for _, p in ipairs(path.pts) do
    if VEH.widenedAt(p, -1) or VEH.widenedAt(p, 1) then
      st.widenVeto = true
      return true
    end
  end
  return false
end

-- The widest p.twide (path widenTurns) within reach m of the car's place
-- pr on the driving path, or nil: the car is on a wide turn's band.
function VEH.turnOn(pr, reach, path)
  path = path or st.path
  local pts = path and path.pts
  if not (pts and pr and pr.i) then return nil end
  reach = reach or ((st.dims and st.dims.front or 3.6) + 1)
  local w = nil
  for dir = -1, 1, 2 do
    local i = dir < 0 and pr.i or pr.i + 1
    while pts[i] and abs(pts[i].s - pr.s) <= reach do
      if pts[i].twide then w = max(w or 0, pts[i].twide) end
      i = i + dir
    end
  end
  return w
end

-- The run's tracking p95 at planned speed v (fearless/line trackP95 by
-- speed, 0.4.3 C2; v nil: the whole window's) for line.bounds opts.trackAt.
-- env: the p95's monotone envelope by speed (LN.trackP95Env: the bounds'
-- allowance at a planned speed above the local one is never the smaller,
-- Codex 0.4.4 P4 review #9); else the p95 at v itself (the lane mode's
-- narrow test, as before P4).
function VEH.trackAtFn(env)
  local w = st.trackWin
  if env then return function(v) return LN.trackP95Env(w, v) end end
  return function(v) return LN.trackP95(w, v) end
end

-- A bound sample's planned speed for the tracking allowance (line.bounds
-- opts.speedAt): the current plan's local limit (speed profile vLimit, no
-- braking ramp, so never under the speed the car will drive there) at the
-- sample's place on the current driving path; nil off it (beyond its
-- ends, or SPEED_AT_OFF to its side) or without a plan: the run's whole p95.
-- The highest limit within SPEED_AT_REACH m of that place (VEH.vMaxNear):
-- spatially smooth, never under the local one. The local limit alone made
-- the allowance follow the previous line's own node kinks (a kink's lower
-- limit, at a polluted p95 by speed, gave ~2.25 m bounds beside ~0.75 m
-- ones: the anchor's held line beside clamped samples kinked again, a
-- self-feeding phantom curve on a straight, 0.4.4 P4).
-- localOnly: the local limit itself (the lane mode's narrow test: a
-- neighbour's higher limit narrows the bounds, never marks a lane narrow).
-- With the envelope (VEH.trackAtFn(true)) the allowance at the highest
-- limit is never under the local one's: never a wider bound than the
-- local limit's (Codex 0.4.4 P4 review #9).
VEH.SPEED_AT_OFF = 6
VEH.SPEED_AT_REACH = 15 -- m
function VEH.speedAtFn(localOnly)
  local path, prof = st.path, st.prof
  local vl = path and prof and prof.vLimit
  if not (vl and path.pts and path.n) then return function() return nil end end
  local hint, top = nil, nil
  return function(p)
    if not (p and num(p.x) and num(p.y)) then return nil end
    local pr = P.project(path, p.x, p.y, hint, p.z)
    hint = pr and pr.i
    local s0, s1 = path.pts[1].s, path.pts[path.n].s
    if not (pr and pr.i and pr.s > s0 and pr.s < s1 and pr.dist <= VEH.SPEED_AT_OFF) then return nil end
    if localOnly then
      top = vl
    else
      top = top or VEH.vMaxNear(path, vl, VEH.SPEED_AT_REACH)
    end
    local a, b = top[pr.i], top[min(pr.i + 1, path.n)]
    a, b = num(a) and a or nil, num(b) and b or nil
    return a and b and max(a, b) or a or b
  end
end

-- Per sample of path: the highest finite vl[j] of the samples within reach
-- m of s (nil where there is none).
function VEH.vMaxNear(path, vl, reach)
  local pts, out = path.pts, {}
  for i = 1, path.n do
    local s, m = pts[i].s, nil
    local j = i
    while j >= 1 and s - pts[j].s <= reach do
      if num(vl[j]) then m = max(m or vl[j], vl[j]) end
      j = j - 1
    end
    j = i + 1
    while j <= path.n and pts[j].s - s <= reach do
      if num(vl[j]) then m = max(m or vl[j], vl[j]) end
      j = j + 1
    end
    out[i] = m
  end
  return out
end

-- The road's own room (0.4.3 C1, docs/briefs/v0.4.3-corridor1.md): the
-- edge map's kerb laterals (fearless/edge kerbLaterals) for fearless/line's
-- room, and stage 1's corridor narrowed to it (line.corridor, path.build
-- opts.corridorAt): on a lane narrower than the car + 2 CENTRE the line
-- stays on the road, and the radar's band off the walls beside it. The
-- third value (0.4.3 5j-A): the outer survey beyond hw (fearless/edge
-- outerLaterals: a kerb face widens the room, a flat shoulder the passage
-- cap's clearance).
-- noFlat (fix round A 4): no L3a flat extent (the lane mode's empty
-- corner on the whole road's bounds). The flat extent's window along the
-- road covers the body's farther end (st.dims front / rear).
function VEH.kerbsFn(noFlat)
  local map = st.edgeMap
  local d = st.dims
  local o = {reach = d and num(d.front) and num(d.rear) and max(d.front, d.rear) or nil,
    noFlat = noFlat == true or st.widenVeto}
  return function(ps) return EDGE.roomLaterals(map, ps, o) end
end

function VEH.corridorFn()
  local hw, kerbs = halfWidth(), VEH.kerbsFn()
  return function(ps, u) return LN.corridor(ps, u, hw, PATH_CORRIDOR, kerbs) end
end

-- The passage cap (0.4.3 C1): on a sample with a given width (fearless/
-- line room's p.rmL, p.rmR: the road's own room, TRACK_LOW included; a
-- side's p.clL / p.clR in its place where a flat shoulder beyond the room
-- was surveyed, 0.4.3 5j-A) the
-- centred clearance g = min(rmL, rmR) between the car's side and the
-- road's edge or a kerb caps the speed, whatever the line's dev (a cut
-- that uses the room does not slow the car): style.squeezeV up to
-- squeezeGap, none from passFreeGap, linear in between up to passFastV
-- (VEH.passageV; nil keys: no cap). Ranges on the path's s, cached on the
-- path: path.passage = {caps = {{sA, sZ, v}, ...} or nil, g = {[i] = g}};
-- rebuildProfile places them like the lane caps.
function VEH.passageV(g, sty)
  local g0, v0, g1, v1 = sty.squeezeGap, sty.squeezeV, sty.passFreeGap, sty.passFastV
  if not (num(g) and num(g0) and num(v0) and num(g1) and num(v1) and g1 > g0) or g >= g1 then return nil end
  if g <= g0 then return v0 end
  return v0 + (g - g0) / (g1 - g0) * (v1 - v0)
end

-- m/s: neighbouring samples whose caps round down to the same step share a range
VEH.PASS_STEP_V = 0.5
function VEH.passage(path)
  if type(path) ~= "table" or type(path.pts) ~= "table" then return nil end
  if path.passage then return path.passage end
  local sty, caps, gs, cur = VEH.style(), {}, {}, nil
  for i, p in ipairs(path.pts) do
    local v = nil
    if num(p.rmL) and num(p.rmR) and num(p.s) then
      gs[i] = min(p.clL or p.rmL, p.clR or p.rmR)
      v = VEH.passageV(gs[i], sty)
    end
    if v then
      v = math.floor(v / VEH.PASS_STEP_V) * VEH.PASS_STEP_V
      if cur and cur[3] == v then
        cur[2] = p.s
      else
        cur = {p.s, p.s, v}
        caps[#caps + 1] = cur
      end
    else
      cur = nil
    end
  end
  path.passage = {caps = #caps > 0 and caps or nil, g = gs}
  return path.passage
end

-- The passage cap's log (the drive step): the least gap over the stopping
-- distance ahead of the car (pr: its projection on st.path; v m/s; aStop
-- m/s^2, at least PASS_REACH_MIN m) and its cap -> st.passCap = {v, gap}
-- for st.plan's pcap / pgap, and a passage_cap event when it starts,
-- changes by more than MEET_CAP_LOG_DV or ends.
VEH.PASS_REACH_MIN = 10
function VEH.passageLog(c, pr, v, aStop)
  local ps = st.path and VEH.passage(st.path)
  local gm = nil
  if ps and ps.caps and pr and num(pr.i) and num(pr.s) then
    local pts, a = st.path.pts, num(aStop) and aStop > 1 and aStop or 5
    local reach = pr.s + max(VEH.PASS_REACH_MIN, v * v / (2 * a))
    for i = max(1, pr.i), #pts do
      if pts[i].s > reach then break end
      local g = ps.g[i]
      if g and (not gm or g < gm) then gm = g end
    end
  end
  local vm = gm and VEH.passageV(gm, VEH.style())
  local old = st.passCap
  if vm then
    if not (old and abs(old.logV - vm) <= VEH.MEET_CAP_LOG_DV) then
      c.send("passage_cap", st.runId, {cap = round2(vm), gap = round2(gm)})
      st.passCap = {v = vm, gap = gm, logV = vm}
    else
      old.v, old.gap = vm, gm
    end
    return
  end
  if old then c.send("passage_cap", st.runId, {free = true, gap = gm and round2(gm) or nil}) end
  st.passCap = nil
end

-- Width memory (0.4.2 9a): a window's short holes filled from their
-- neighbours, its given widths remembered, its points without one filled
-- from what the run remembers (fearless/window fillHoles, remember,
-- fillFrom) before anything reads them (the line, the edge check, lineState).
-- The memory reaches a window's length around the car. Returns the number
-- of points filled.
function VEH.hwPrep(pts)
  if not st or type(pts) ~= "table" then return 0 end
  st.hwMem = st.hwMem or WIN.newMemory()
  local n = WIN.fillHoles(pts, WIN.HOLE_MAX)
  local k = kinematics()
  local v = k and max(num(k.u) and k.u or 0, 0) or 0
  WIN.remember(st.hwMem, pts, k and k.rx, k and k.ry, WIN.length(v) + WIN.BACK)
  return n + WIN.fillFrom(st.hwMem, pts)
end

-- m: the driving path at the car moving more than this between two paths is
-- a jump (learn's hold, JUMP_HOLD_S); the anchors keep it within cm.
VEH.JUMP_LAT = 0.3
-- Whether the full road's line has no road width at the car: path's sample
-- at the rear axle carries hwGiven false (lineState's hw_missing).
function VEH.hwMissingAt(path)
  local k = path and path.pts and kinematics()
  local pr = k and P.project(path, k.rx, k.ry, nil, k.z)
  local p = pr and path.pts[pr.i]
  return p ~= nil and p.hwGiven == false
end

-- s: the run's tracking (fearless/line trackSample) takes no samples for
-- this long after a line jump (st.jumpT) or a line-state change (st.lineT,
-- lineState): the car is then off its new line by the jump, not by its
-- tracking. A play test's hw_missing centre -> full left the car 3 m off
-- its restored line; the samples raised the p95 0.2 -> 1.94 m for the
-- window's 20 s and fed a phantom curve on a straight (0.4.4 P4).
-- A burst of changes (each within TRACK_HOLD_S of the one before) holds
-- for at most TRACK_HOLD_MAX_S from its first change (st.holdT0): a line
-- state flapping every 0.5 s restarted the hold each time and froze the
-- p95 window (no sample, old ones never aging out, Codex 0.4.4 P4 review
-- #10); past the cap the tracking samples again while it flaps on.
VEH.TRACK_HOLD_S = 2
VEH.TRACK_HOLD_MAX_S = 3.5
-- 0.4.7 (d2 fix 1): the frames whose lateral error is not the driver's own
-- law tracking a line, kept out of the tracking window (LN.trackSkip).
-- "slow": below TRACK_VMIN. A car standing at a wait keeps the offset from
-- a line rebuilt meanwhile (16:25: 0.72-0.88 m at v 0 for 5 s, the window's
-- p95 0.2 -> 0.98 m), and trackP95 by speed hands v = 0 samples to every
-- speed class; 3 m/s is above the log's creeps (junction 2 m/s, guard
-- waits 0-2.4) and below any speed with a tracking class of its own (the
-- low-speed floor is TRACK_FLOOR). "guard": the vehicle guard brakes or
-- holds (st.vehBrake, st.trafficWait). "after": TRACK_HOLD_S after the
-- last slow or guard frame, the drive-off converging on the line from
-- wherever the car stood (16:25:27: 1.2-1.6 m at 3-13 m/s). "turn": a
-- junction turn record within TRACK_TURN_R of the rear axle (its arc and
-- probes own the line there). nil: the frame is sampled.
-- (0.4.12 game test 5.12.) pr, lim, vPlan (the frame's projection, speed
-- limit and planned speed; optional): "stop": braking hard for a vehicle
-- (lim "vehicle", the planned speed under TRACK_STOP_F of the car's) that
-- is not the guard's (ge 168-170: v 0 at 41 m/s after the guard let go, the
-- line 2.3 m aside: the p95 0.72 -> 2.29 m, a 7.6 m road's own half counted
-- narrow and narrow_stop stopped the car from 35 m/s). "pass": a pass in
-- prep or probe (st.passObs: no record yet, the "man" skip not on).
-- "return": after a manoeuvre (an evasion record, a pass or its prep) ended,
-- until the car is within TRACK_RET_LAT of its line, at most
-- TRACK_RET_MAX_S (ge 630: a pass ended "back" at dev -2.4, the path rebuilt
-- to the lane, the return sampled -1.2 .. -4.48 m, the p95 0.03 -> 4.21 m;
-- the evader's record ends at once, before the car is back on its line).
VEH.TRACK_VMIN = 3 -- m/s
VEH.TRACK_TURN_R = 25 -- m
VEH.TRACK_STOP_F = 0.5
VEH.TRACK_RET_LAT = 0.5 -- m
VEH.TRACK_RET_MAX_S = 10 -- s
-- s: (0.4.12 review 3) the return ends only after the car stayed within
-- TRACK_RET_LAT of its line this long: right after a pass the line is
-- anchored to the old one, so one reading 0.1 m off ended the skip while
-- the lateral return was still ahead (its 1.5 m entered the window). A
-- frame without a projection keeps the state (adds no time, re-review 4);
-- TRACK_RET_MAX_S still ends it
VEH.TRACK_RET_SETTLE_S = 0.5
-- m: (0.4.12 re-review 4) the settling, once started within TRACK_RET_LAT,
-- breaks only on a reading beyond this (hysteresis: readings oscillating
-- 0.45 / 0.55 m kept the skip to the TRACK_RET_MAX_S backstop); its time
-- (st.trackRetOk, s) counts only frames with a projection (one 0.10 m
-- reading and 0.5 s without a projection ended it, the next 1.50 m entered
-- the window)
VEH.TRACK_RET_BREAK = 0.8
function VEH.trackSkip(k, pr, lim, vPlan)
  local t = st.t
  local dtR = num(t) and num(st.trackRetPrevT) and max(0, t - st.trackRetPrevT) or 0
  st.trackRetPrevT = t
  local slow = not (k and num(k.speed) and k.speed >= VEH.TRACK_VMIN)
  local guard = st.vehBrake ~= nil or st.trafficWait ~= nil
  local stop = not slow and lim == "vehicle" and num(vPlan) and vPlan < VEH.TRACK_STOP_F * k.speed
  if (slow or guard or stop) and num(t) then st.trackQuietT = t end
  if (active() or st.pass ~= nil or st.passObs ~= nil) and num(t) then st.trackRetT, st.trackRetOk = t, nil end
  if guard then return "guard" end
  if slow then return "slow" end
  if stop then return "stop" end
  if st.passObs ~= nil and not active() then return "pass" end
  if num(t) and num(st.trackQuietT) and t - st.trackQuietT < VEH.TRACK_HOLD_S then return "after" end
  if num(st.trackRetT) then
    local lat = pr and num(pr.lat) and abs(pr.lat) or nil
    if lat and lat > VEH.TRACK_RET_BREAK then
      st.trackRetOk = nil
    elseif lat and num(st.trackRetOk) then
      st.trackRetOk = st.trackRetOk + dtR
    elseif lat and lat < VEH.TRACK_RET_LAT then
      st.trackRetOk = 0
    end
    if not num(t) or t - st.trackRetT >= VEH.TRACK_RET_MAX_S
      or (num(st.trackRetOk) and st.trackRetOk >= VEH.TRACK_RET_SETTLE_S - 1e-9) then
      st.trackRetT, st.trackRetOk = nil, nil
    else
      return "return"
    end
  end
  for _, r in ipairs(st.turns or {}) do
    if (r.vx - k.rx) ^ 2 + (r.vy - k.ry) ^ 2 <= VEH.TRACK_TURN_R ^ 2 then return "turn" end
  end
  return nil
end

-- The tracking window's make-up on the plan record: trk_n (samples in it),
-- trk_p95 (its p95 envelope over every speed, m), trk_skip (why -> skipped
-- slots among the last TRACK_WINDOW_S of slots), trk_why (this frame's skip),
-- trk_age (s: the time span the kept samples cover, LN.trackSpan).
function VEH.trackLog(plan, why)
  local w = st.trackWin
  if not (plan and w) then return end
  plan.trk_n, plan.trk_p95, plan.trk_why = w.n, round2(LN.trackP95Env(w)), why
  plan.trk_age = round2(LN.trackSpan(w))
  local sk = nil
  for r, n in pairs(w.skip or {}) do
    sk = sk or {}
    sk[r] = n
  end
  plan.trk_skip = sk
end

function VEH.trackHeld()
  local t = st and st.t
  if not num(t) then return false end
  local j, l = st.jumpT, st.lineT
  local last = num(j) and j or nil
  if num(l) and (not last or l > last) then last = l end
  -- (a gap of TRACK_HOLD_S between the changes seen: a new burst)
  if st.holdLast and last and last - st.holdLast >= VEH.TRACK_HOLD_S then st.holdT0 = nil end
  st.holdLast = last
  if not last or t - last >= VEH.TRACK_HOLD_S then
    st.holdT0 = nil
    return false
  end
  st.holdT0 = st.holdT0 or last
  -- a logged jump (st.jumpT) holds for its whole TRACK_HOLD_S whatever the
  -- burst's cap says: the car is off its new line by the jump (Codex
  -- re-review, P3e: a jump past a flapping burst's cap let 14 samples in,
  -- p95 0.10 -> 1.34 m); the cap is the line-state flips' only
  return t - st.holdT0 < VEH.TRACK_HOLD_MAX_S or (num(j) and t - j >= 0 and t - j < VEH.TRACK_HOLD_S)
end
-- After a failed line choice the driving path is kept for at most KEEP_MAX
-- windows in a row (~2 s at GE's 0.5 s; a lasting failure takes the
-- centre line at the car), and only while it reaches the anchor's reach +
-- max(KEEP_MARGIN, the window's braking distance, fearless/window DECEL)
-- ahead of the car: its end must not bind the speed profile.
VEH.KEEP_MAX = 4
VEH.KEEP_MARGIN = 50 -- m
-- 1/m: the most the centre line at the car bends to leave the driving
-- path's place (centreAtCar: 1.25 m/s^2 at 25 m/s)
VEH.FADE_K = 0.002

function VEH.aimPoint(path, pr, v, evading)
  return C.pursuitPoint(path, pr.s, v, evading and C.EVADE_LOOKAHEAD_MAX
    or (VEH.turnOn(pr, nil, path) and VEH.TURN_LOOK) or nil)
end

VEH.BLEND_SHARE = 0.35
VEH.BLEND_RESERVE = 0.4 -- s
VEH.BLEND_MAX = 1.5 -- s
VEH.LANE_ENTRY_TTC = 3 -- s
VEH.LANE_ENTRY_LIMIT_MAX = 3 -- s
VEH.LANE_ENTRY_LAT = 2.45 -- m/s², nominal v² * curvature at level 100; a non-urgent change scales it by the level (q165)
-- (q165) a lead entry stays immediate when the lead is closer than this to contact (pass preparation)
VEH.LANE_ENTRY_LEAD_TTC = 3.5 -- s
-- (q165b) lateral jerk at level 100 for a curvature-limited lane change, scaled by the level like the lateral
-- acceleration: a pass out stepped the steering +0.06 -> -0.39 in one frame (ay rang -10 -> +6 in 0.7 s, ~50 m/s^3).
-- 12 stops that step; 6 and 8 delayed the narrow-road oncoming meetings of test_vown_lane (10 and up pass).
VEH.LANE_ENTRY_JERK = 12 -- m/s^3
-- (q165b) a lane line that just began is not given up for the full road within this time (sight_gate -> clear ->
-- oncoming stepped the line three times in 1.7 s)
VEH.LANE_FULL_HOLD = 3 -- s

-- (q165b) The curvature request's change per frame, limited to jerk * dt / v^2 against the previous frame's request.
-- Nothing without a previous request, a jerk, a usable speed or a frame time.
function VEH.kCmdJerkLimit(kCmd, prev, jerk, v, dt)
  if not (num(kCmd) and num(prev) and num(jerk) and num(v) and num(dt)) or v <= 1 or dt <= 0 or jerk <= 0 then
    return kCmd
  end
  local step = jerk * dt / (v * v)
  return clamp(kCmd, prev - step, prev + step)
end

-- (q165b) The lane line that began less than LANE_FULL_HOLD ago stays; a sharp solo turn, a pass or an evasion
-- (VEH.passBusy), an evasion still being decided or an obstacle already seen (its candidates may need the full
-- road) and the safety direction (full -> lane) are never held.
function VEH.laneFullHold(mode, soloTurn)
  if mode ~= "full" or soloTurn or st.laneMode ~= "lane" or not st.laneModeT or VEH.passBusy() then return mode end
  if (st.ev and st.ev.cur ~= nil) or st.obstacle ~= nil then return mode end -- (Codex review)
  return st.t - st.laneModeT < VEH.LANE_FULL_HOLD and "lane" or mode
end
-- The aim-point blend delayed the move and raised the lateral peak at 45-68 fps in the 51B traces.
VEH.AIM_BLEND_OTHER = false

function VEH.aimBlendBlocked()
  -- Keep the driven line immediate from the first evasion decision, including its probes.
  return st.mode ~= "drive" or (st.ev and (st.ev.cur ~= nil or st.ev.rec ~= nil))
    or st.narrowStop ~= nil or st.cornerWait ~= nil or (st.vehBrake and st.vehBrake.action == "brake")
    or (st.meetCap and st.meetCap.src == "gap_lo")
end

function VEH.blendAim(tp, blend)
  if blend and not blend.curvatureLimit then
    local x = clamp((st.t - blend.t0) / blend.T, 0, 1)
    local w = 1 - x * x * (3 - 2 * x)
    tp.x, tp.y = tp.x + blend.dx * w, tp.y + blend.dy * w
  end
  return tp
end

-- Leave the curvature needed for a bend available. Use the line before the
-- lane change, since the new line's curvature already includes the shift.
function VEH.laneEntryLimitFits(path, pr, v, duration, lat)
  lat = lat or VEH.LANE_ENTRY_LAT
  local endS = pr.s + v * duration + C.lookahead(v)
  for i = pr.i, #path.pts do
    local p = path.pts[i]
    if p.s > endS then break end
    if abs(p.k) * v * v > lat then return false end
  end
  return true
end

-- (q165) Whether a lane change may use the curvature limit: not an urgent one, and not one with the meeting car
-- closer than the time it needs. The oncoming entry and the pass back keep their rule (LANE_ENTRY_TTC, an oncoming
-- car must be seen); a lead entry stays immediate under LANE_ENTRY_LEAD_TTC; the others (sight gate, stopped,
-- crossing, pass out, a line's other jump of 1 m) under LANE_ENTRY_TTC. A recovery, a crawl and the evasion's own
-- paths are never limited.
VEH.LANE_LIMIT_SKIP = {recover = true, crawl = true, crawl_end = true, evade_rebuild = true, evade_return = true,
  obstacle = true, parked = true, last_resort = true}
function VEH.laneLimitOk(kind, why, ttc0, noOncoming, urgent, jump)
  if urgent or kind == "evade" then return false end
  if (kind == "lane_entry" and why == "oncoming") or kind == "pass_back" then
    return noOncoming or (ttc0 ~= nil and ttc0 >= VEH.LANE_ENTRY_TTC)
  end
  if not kind and (jump < 1 or VEH.LANE_LIMIT_SKIP[why]) then return false end
  local minTtc = kind == "lane_entry" and why == "lead" and VEH.LANE_ENTRY_LEAD_TTC or VEH.LANE_ENTRY_TTC
  return ttc0 == nil or ttc0 >= minTtc
end

function VEH.maneuverSend(c, row)
  if row and c and c.send then c.send("maneuver", st.runId, row) end
end

function VEH.maneuverClose(c)
  if st.maneuver then VEH.maneuverSend(c, VEH.MAN.trackClose(st.maneuver, st.t)) end
end

function VEH.maneuverSample(c, k)
  local track = st.maneuver
  if track and track.row then
    VEH.maneuverSend(c, VEH.MAN.trackStep(track, st.t, k.vx, k.vy, k.fx, k.fy, st.maneuverSteer))
  end
end

-- Use the earliest meeting on the road centre. A nearer lead can hide
-- that meeting from lane mode, and the pass's driving path can end short of it.
-- Clear requires a good picture with no oncoming tracks.
function VEH.passBackMeeting(v)
  if not VEH.picOk() then return nil end
  local traffic = st.traffic
  local ownAge = max(0, traffic.clock - traffic.okT)
  local ownHalf = (st.dims.front + st.dims.rear) / 2
  local bestDist, bestTtc, bestId
  local noOncoming = true
  for id, tr in pairs(traffic.tracks) do
    if tr.class == "oncoming" then noOncoming = false end
    local dist, ttc = VEH.oncMeeting(tr, v, ownAge, ownHalf)
    if ttc and (not bestTtc or ttc < bestTtc) then bestDist, bestTtc, bestId = dist, ttc, id end
  end
  return bestDist, bestTtc, bestId, noOncoming
end
-- One oncoming track's bumper distance and closing time on the road centre (VEH.passBackMeeting's measure); nil when
-- it is no oncoming track, is behind the own car or does not close. ownAge/ownHalf default to the current picture.
function VEH.oncMeeting(tr, v, ownAge, ownHalf)
  local traffic = st.traffic
  if not (tr and tr.class == "oncoming" and traffic and num(tr.ds) and num(tr.speed) and num(tr.cosPsi)) then
    return nil
  end
  ownAge = ownAge or max(0, traffic.clock - traffic.okT)
  ownHalf = ownHalf or (st.dims.front + st.dims.rear) / 2
  local oncoming = max(0, -tr.speed * tr.cosPsi)
  local age = num(tr.t) and max(0, traffic.clock - tr.t) or 0
  local ds = tr.ds - v * ownAge - oncoming * age
  local half = ownHalf + (num(tr.len) and tr.len or 4.5) / 2
  if ds >= -half and v + oncoming > 0 then
    local dist = max(0, ds - half)
    return dist, dist / (v + oncoming)
  end
  return nil
end

function VEH.passBackLimitBlocked(v)
  if st.vehBrake or st.trafficWait or st.gapRoomOn then return true end
  local _, ttc, _, noOncoming = VEH.passBackMeeting(v)
  if not noOncoming and (not ttc or ttc < VEH.LANE_ENTRY_TTC - VEH.BLEND_RESERVE) then return true end
  local lead = st.lead
  return lead and (lead.gap <= (VEH.style().minGap or 4)
    or (st.comfortV and st.comfortV < v - VEH.COMFORT_MOVE))
end

-- Along-path distance and closing time at the switch. Traffic tracks supply
-- bumper gaps for contact; lane mode supplies the range to the meeting car.
function VEH.maneuverTarget(k, pr, kind, target, dist)
  if kind == "pass_back" then return VEH.passBackMeeting(max(0, k.u)) end
  local tracks = st.traffic and st.traffic.tracks
  local tr = tracks and tracks[target]
  local closing = nil
  if tr and num(tr.speed) and num(tr.cosPsi) then
    closing = k.u - tr.speed * tr.cosPsi
    if kind ~= "lane_entry" and num(tr.x) and num(tr.y) then
      local q = P.project(st.path, tr.x, tr.y, pr.i, tr.z)
      local half = (num(tr.len) and tr.len or 4.5) / 2
      local ahead = q.s >= pr.s
      dist = ahead and q.s - pr.s - st.dims.front - half or pr.s - q.s - st.dims.rear - half
      if not ahead then closing = -closing end
    end
  elseif kind == "evade" and not target then
    closing = k.u -- The static scan hit.
  end
  dist = num(dist) and max(0, dist) or nil
  return dist, dist and closing and closing > 0 and dist / closing or nil
end

-- Keep the learning hold based on displacement under the car. The summary
-- measures the separate displacement at the pursuit target.
function VEH.jumpCheck(old, new, c, why, kind, target, dist, urgent)
  if not st or old == new then return end
  local blend = st.aimBlend
  st.aimBlend = nil
  if not (old and new) or type(old.pts) ~= "table" or type(new.pts) ~= "table" then return end
  local k = kinematics()
  if not k then return end
  local a, b = P.project(old, k.rx, k.ry, nil, k.z), P.project(new, k.rx, k.ry, nil, k.z)
  st.jumpLat = abs(a.lat - b.lat)
  if st.jumpLat > VEH.JUMP_LAT then st.jumpT = st.t end
  -- The reframe calls setDrive without a context: its aims span different world frames.
  if not c or st.man or st.mode ~= "drive" then return end
  if not kind and st.lineNow == "lane" and (st.drivenLine == "full" or st.drivenLine == "centre") then
    local meet = st.laneMeet
    kind, why = "lane_entry", meet and meet.class or st.maneuverLineWhy or why
    target, dist = meet and meet.id, meet and meet.gap
  end
  local v = max(k.u, 0)
  local oldPr = st.hint and P.project(old, k.rx, k.ry, st.hint, k.z) or a
  local oldAim = VEH.aimPoint(old, oldPr, v, st.maneuverEvading)
  local newAim = VEH.aimPoint(new, b, v, active())
  if not (oldAim and num(oldAim.x) and num(oldAim.y) and newAim and num(newAim.x) and num(newAim.y)) then return end
  local jump = VEH.MAN.aimJump(oldAim.x, oldAim.y, newAim.x, newAim.y, k.fx, k.fy)
  if (jump > 1 or st.jumpLat > VEH.JUMP_LAT or a.tx * b.tx + a.ty * b.ty < math.cos(LOST_HEADING))
    and not VEH.headingLost(old, oldPr, k.fx, k.fy, k.speed) then
    st.headingBefore = {path = old, t = st.t}
  end
  local dist0, ttc0, meeting, noOncoming = VEH.maneuverTarget(k, oldPr, kind, target, dist)
  target = meeting or target
  local T = 0
  -- (q165) every non-urgent lane change gets the curvature limit (see VEH.laneLimitOk); a lead entry stays immediate
  -- only when the lead is close (pass preparation), the other urgent moves (evade, guard) stay quick.
  if kind ~= "evade" and not VEH.aimBlendBlocked() then
    if not kind and st.lineNow == "lane" and blend and blend.curvatureLimit then
      -- A refresh of the lane path keeps the original deadline.
      st.aimBlend = blend
      -- (q165b, Codex review) an urgent refresh keeps the curvature cap but not the jerk limit
      if urgent then blend.jerk = nil end
    elseif VEH.laneLimitOk(kind, why, ttc0, noOncoming, urgent, jump) then
      local duration = (noOncoming or not ttc0) and VEH.LANE_ENTRY_LIMIT_MAX
        or min(ttc0 - VEH.BLEND_RESERVE, VEH.LANE_ENTRY_LIMIT_MAX)
      local lat = VEH.LANE_ENTRY_LAT * VEH.LV.of(st.level).laneShare -- (q165) the level scales it
      if VEH.laneEntryLimitFits(old, oldPr, v, duration, lat) then
        T = duration
        -- (q165b) no jerk limit on a pass's own moves: a rate limit inside the tracking loop lagged the return and
        -- raised its lateral peak (test_vown_pass Q51C at 60 and 68 fps), and the delayed move out or back cost the
        -- tight passes their margin (X-C1 contact at J 15-25, M4 gap return at 12)
        st.aimBlend = {curvatureLimit = kind or "line_other", t0 = st.t, T = T, lat = lat,
          jerk = kind ~= "pass_back" and kind ~= "pass_out" and why ~= "lead"
            and VEH.LANE_ENTRY_JERK * VEH.LV.of(st.level).laneShare or nil}
      end
    elseif VEH.AIM_BLEND_OTHER and not urgent then
      -- Carry the remaining offset into a replacement so the target is continuous.
      VEH.blendAim(oldAim, blend)
      local dx, dy = oldAim.x - newAim.x, oldAim.y - newAim.y
      if dx * dx + dy * dy >= 0.3 ^ 2 then
        T = ttc0 and clamp(VEH.BLEND_SHARE * ttc0 - VEH.BLEND_RESERVE, 0, VEH.BLEND_MAX)
          or ((not kind or kind == "line_other") and VEH.BLEND_MAX or 0.8)
        if T > 0 then st.aimBlend = {dx = dx, dy = dy, t0 = st.t, T = T} end
      end
    end
  end
  if not kind and jump < 0.5 then return end
  st.maneuver = st.maneuver or {}
  VEH.maneuverSend(c, VEH.MAN.trackOpen(st.maneuver, {
    kind = kind or "line_other", why = why or "path", target = target,
    t0 = st.t, v0 = k.speed, ttc0 = ttc0, dist0 = dist0, aim_jump = jump, blend_t = T,
  }, k.vx, k.vy, st.maneuverSteer, st.maneuverSteerT))
end

-- The anchor's reach ahead of the car at speed v (anchorFor).
function VEH.anchorReach(v) return max(ANCHOR_MIN, C.lookahead(v) + v * ANCHOR_TIME_S) end

-- Whether a failed line choice keeps the driving path (see buildWindow; opts:
-- windowOpts'): not the lane mode's (its failure is the lane's, lane_slow),
-- the driving path is the window's (not an evasion's), fewer than KEEP_MAX
-- kept in this run of failures and it reaches far enough (st.keepN).
function VEH.keepOk(opts)
  if opts.lineMode == "lane" or not st.path or st.path ~= st.win or (st.keepN or 0) >= VEH.KEEP_MAX then return false end
  local k = kinematics()
  if not k then return false end
  local v = max(num(k.u) and k.u or 0, 0)
  local pr = P.project(st.path, k.rx, k.ry, nil, k.z)
  if st.path.length - pr.s < VEH.anchorReach(v) + max(VEH.KEEP_MARGIN, v * v / (2 * WIN.DECEL)) then return false end
  st.keepN = (st.keepN or 0) + 1
  return true
end

-- A failed line choice (why: path.line.why) counted in its run of failures
-- (st.missN); ok: a line choice that did not fail ends the run with one
-- line_keep event (n: the failures, kept: the windows that kept the driving
-- path, why: the last failure's reason).
function VEH.missStep(c, failed, why)
  if failed then
    st.missN, st.missWhy = (st.missN or 0) + 1, why
    return
  end
  if not st.missN then return end
  if c then c.send("line_keep", st.runId, {n = st.missN, kept = st.keepN or 0, why = st.missWhy, win = st.seq}) end
  st.missN, st.missWhy, st.keepN = nil, nil, nil
end

-- The centre path (path.build without bounds: path) moved onto the driving
-- path at the car: each sample ahead of the car shifted by the driving
-- path's offset from it there, times a weight fading from 1 to 0 (a half
-- cosine) over the anchor's reach or the length that keeps the fade's bend
-- under FADE_K, whichever is longer; behind the car the driving path's
-- offset as well (where it reaches; else the offset at the car).
-- Following the driving path's offset (not a constant one) keeps its
-- heading too: a line crossing the centre at an angle, shifted by its
-- offset alone, left the car aimed off its new path (0.9 m in 0.5 s); a
-- constant one behind the car put a node kink at the car when the driving
-- path was itself a fade (0.05 rad: k 0.026 on a straight, 0.4.4 P4).
-- Beyond the driving path's end its last offset holds; before its start
-- its first offset goes on along its first heading (a constant offset
-- there kinked the fade at the old start, k 0.29 behind the rear axle with
-- a skewed driving path, Codex P4 review #8). With bounded (the window's
-- line build, its samples' blo / bhi; hw_missing) the fade is shortened so
-- that it lies within the bounds of every sample with a road width (hwGiven
-- not false), down to the length that keeps its bend under HW_FADE_K: it
-- reaches them that soon and never crosses them beyond (it used to cross a
-- known 1.7 m bound by 0.36 m 20 m ahead, Codex P4 review #7). path as it
-- is without a driving path or a car.
VEH.HW_FADE_K = 0.01 -- 1/m
function VEH.centreAtCar(path, bounded)
  local old = st.path
  if not (path and old and old.pts) then return path end
  local k = kinematics()
  if not k then return path end
  local po = P.project(old, k.rx, k.ry, nil, k.z)
  local q = P.pointAt(old, po.s)
  local pc = P.project(path, q.x, q.y, nil, q.z)
  local d0, s0 = pc.lat, pc.s
  if abs(d0) < 1e-3 and abs(pc.tx * q.ty - pc.ty * q.tx) < 1e-3 then return path end
  local v = max(num(k.u) and k.u or 0, 0)
  local len = max(VEH.anchorReach(v), math.pi * sqrt(abs(d0) / (2 * VEH.FADE_K)))
  local off = VEH.oldOffsetFn(path, old)
  -- (each pass in increasing s with its own closure: its projection hint)
  if bounded and bounded.pts then len = VEH.fadeInBounds(path, bounded, off, s0, d0, len) off = VEH.oldOffsetFn(path, old) end
  local last = d0
  return P.shift(path, function(s)
    if s <= s0 then return off(s) or d0 end
    local t = (s - s0) / len
    if t >= 1 then return 0 end
    last = off(s) or last
    return last * 0.5 * (1 + math.cos(math.pi * t))
  end) or path
end

-- The driving path old's offset (right-positive) from path at path's s,
-- for s in increasing order: before old's start its first offset along its
-- first heading (a straight extension, so no kink at the start); nil past
-- its end.
function VEH.oldOffsetFn(path, old)
  local a = old.pts[1]
  local pa = P.project(path, a.x, a.y, nil, a.z)
  local b = P.pointAt(old, min(2, old.length))
  local pb = P.project(path, b.x, b.y, pa.i, b.z)
  local slope = pb.s - pa.s > 0.5 and (pb.lat - pa.lat) / (pb.s - pa.s) or 0
  local hint = nil
  return function(s)
    if s <= pa.s then return pa.lat + (s - pa.s) * slope end
    local p = P.pointAt(path, s)
    local pr = P.project(old, p.x, p.y, hint, p.z)
    hint = pr.i
    if pr.s < old.length - 1e-6 then return -pr.lat end
    return nil
  end
end

-- The fade's length (VEH.centreAtCar) shortened so that, from s0 with the
-- offsets off(s), it lies within bounded's bounds at each of path's samples
-- with a road width; not under the length whose bend is HW_FADE_K.
function VEH.fadeInBounds(path, bounded, off, s0, d0, len)
  local floorLen = math.pi * sqrt(abs(d0) / (2 * VEH.HW_FADE_K))
  if floorLen >= len then return len end
  local bp, j, out = bounded.pts, 1, len
  for _, p in ipairs(path.pts) do
    if p.s > s0 + len then break end
    if p.s > s0 then
      while j < #bp and abs(bp[j + 1].s - p.s) <= abs(bp[j].s - p.s) do j = j + 1 end
      local q = bp[j]
      local o = off(p.s)
      if o and q.hwGiven ~= false and num(q.blo) and num(q.bhi) and abs(q.s - p.s) < 1 then
        local dev = num(p.dev) and p.dev or 0
        local lim = o > 0 and q.bhi - dev or q.blo - dev
        -- (only a bound between the centre and the offset can be met)
        if o * lim > 0 and abs(lim) < abs(o) then
          local tMin = math.acos(2 * abs(lim) / abs(o) - 1) / math.pi
          if tMin > 1e-6 then out = min(out, (p.s - s0) / tMin) end
        end
      end
    end
  end
  return max(floorLen, out)
end

-- The window's back part along the route the car came by (0.4.3 5a,
-- WIN.joinBack): GE starts a window on the straight extension of its first
-- segment, which leaves the road behind a node kink or after a snapped <->
-- line flip (the anchored rebuild's curvature spike at the car, a full
-- brake). The old route is the current window's raw source route
-- (st.win.srcPts: GE's or a joined/faded one), never the driving line; the
-- car's rear axle gates the join (WIN.joinBack opts.car). Before
-- VEH.routeFade, same scope (not while evading).
function VEH.backJoin(pts)
  local src = st and st.win and st.win.srcPts
  if type(src) ~= "table" or src == pts then return pts end
  local k = kinematics()
  return WIN.joinBack(pts, src, k and {car = {x = k.rx, y = k.ry}} or nil)
end

-- A sideways route jump faded into the old route (0.4.2 play test B):
-- BeamNG.Earth swaps its route's source by speed (map nodes / its OSRM
-- line, not on the road), and the new raw route lies 0.6-2.7 m beside the
-- old one; beyond PATH_CORRIDOR the anchor's clamp moved the line under the
-- car and the profile saw an S-bend (full braking). When the new route at
-- the car lies more than PATH_CORRIDOR and at most ROUTE_SHIFT_MAX from the
-- current window's (st.win.srcPts, already faded itself: fades never stack,
-- each compares with the route driven now), parallel to it (ROUTE_SHIFT_DOT
-- over ROUTE_SHIFT_CHORD m ahead of the car on both) and on its level
-- (ROUTE_SHIFT_DZ), a copy of pts moved by that offset along the new
-- route's right normal, less ROUTE_SHIFT_STEP toward it, times a weight:
-- 1 up to the anchor's reach ahead of the car (anchorFor: the old line held
-- there must stay within the corridor of the faded route, or the anchor's
-- clamp moves it, the kink the fade is for), then a half cosine to 0 over
-- the anchor's reach or the length that keeps the fade's bend under FADE_K
-- (as VEH.centreAtCar), whichever is longer. The step (under JUMP_LAT)
-- makes a lasting shift die out window by window (a faded window's pts
-- carry routeFaded: the next ones fade on down to the step, so no rest is
-- left to the anchor's clamp either when the route moves back): an old
-- route is never kept for good. pts itself otherwise: a turn, a route
-- change or a route far to the side is a different route, not a jump.
-- The old route is the raw one, not the driving line: that may cut a bend
-- metres off the centre, and fading the road toward it would move the
-- road's edges with it.
VEH.ROUTE_SHIFT_MAX = 4 -- m
VEH.ROUTE_SHIFT_DOT = 0.98
VEH.ROUTE_SHIFT_CHORD = 20 -- m
VEH.ROUTE_SHIFT_DZ = 3 -- m
VEH.ROUTE_SHIFT_STEP = 0.15 -- m per window toward the new route
function VEH.routeFade(pts)
  local src = st and st.win and st.win.srcPts
  if type(pts) ~= "table" or #pts < 2 or type(src) ~= "table" or #src < 2 or src == pts then return pts end
  local k = kinematics()
  if not k then return pts end
  local ro = {hw = PATH_HW, smoothIter = 0, smoothZIter = 0}
  local raw, old = P.build(pts, ro), P.build(src, ro)
  if not (raw and old) then return pts end
  local po = P.project(old, k.rx, k.ry, nil, k.z)
  if po.s <= 1e-6 or po.s >= old.length - 1e-6 then return pts end
  local q = P.pointAt(old, po.s)
  local pc = P.project(raw, q.x, q.y, nil, q.z)
  local d, s0 = pc.lat, pc.s
  -- a fade begins beyond the corridor; once on (src.routeFaded) it goes on
  -- down to the step, else the rest would be left to the anchor's clamp
  local thr = src.routeFaded and VEH.ROUTE_SHIFT_STEP or PATH_CORRIDOR
  if abs(d) <= thr or abs(d) > VEH.ROUTE_SHIFT_MAX then return pts end
  if s0 <= 1e-6 or s0 >= raw.length - 1e-6 or abs(P.pointAt(raw, s0).z - q.z) > VEH.ROUTE_SHIFT_DZ then return pts end
  -- parallel: the chords ahead of the car on both, each at least half long
  local L = VEH.ROUTE_SHIFT_CHORD
  local ra, rb = P.pointAt(raw, s0), P.pointAt(raw, s0 + L)
  local ob = P.pointAt(old, po.s + L)
  local rx, ry, ox, oy = rb.x - ra.x, rb.y - ra.y, ob.x - q.x, ob.y - q.y
  local rl, ol = sqrt(rx * rx + ry * ry), sqrt(ox * ox + oy * oy)
  if rl < L / 2 or ol < L / 2 or (rx * ox + ry * oy) / (rl * ol) < VEH.ROUTE_SHIFT_DOT then return pts end
  local v = max(num(k.u) and k.u or 0, 0)
  local hold = VEH.anchorReach(v)
  local len = max(hold, math.pi * sqrt(abs(d) / (2 * VEH.FADE_K)))
  -- the step toward the new route (a lasting shift dies out window by window)
  d = d - (d > 0 and 1 or -1) * VEH.ROUTE_SHIFT_STEP
  local out, hint = {}, nil
  for key, val in pairs(pts) do if type(key) ~= "number" then out[key] = val end end
  out.routeFaded = true
  for i, p in ipairs(pts) do
    local pr = P.project(raw, p.x, p.y, hint, p.z)
    hint = pr.i
    local a, w = pr.s - s0 - hold, 0
    if a <= 0 then
      w = 1
    elseif a < len then
      w = 0.5 * (1 + math.cos(math.pi * a / len))
    end
    local o = d * w
    local cp = {}
    for key, val in pairs(p) do cp[key] = val end
    cp.x, cp.y = p.x + o * pr.ty, p.y - o * pr.tx
    -- (fix round A 2: a shifted point's material extents are another
    -- place's: no L3a widening during a fade)
    if o ~= 0 then cp.mxL, cp.mxR, cp.sxL, cp.sxR, cp.wl, cp.wr = nil, nil, nil, nil, nil, nil end
    out[i] = cp
  end
  return out
end

function VEH.costMeter()
  local drive = G("fearless_vdrive")
  return drive and drive.cost
end

-- The worst cost frame's situation tag (fearless/cost m.situation): the
-- driving state and what plans are active. Called once per 10 s row at most.
function VEH.situation()
  if not st then return nil end
  local parts = {tostring(st.mode)}
  if st.pass then parts[#parts + 1] = "pass" end
  if active() then parts[#parts + 1] = "evade" elseif st.ev then parts[#parts + 1] = "decide" end
  if st.lead then parts[#parts + 1] = "lead" end
  if st.obsStopS then parts[#parts + 1] = "obstacle" end
  if st.laneMode and st.laneMode ~= "full" then parts[#parts + 1] = "lane" end
  if st.traffic then parts[#parts + 1] = "traffic" end
  return table.concat(parts, "|")
end

function VEH.costClock()
  local cost = VEH.costMeter()
  return (cost and cost.clock or os.clock)()
end

-- A late lane entry in a tight bend may put the pursuit target across the
-- road. Keep the current line and use the meeting's stop on it.
function VEH.deferLaneEntry(path, c)
  local meet, old = st.laneMeet, st.path
  if not (path and path.line and path.line.ok and path.lineMode == "lane" and st.laneEntry
    and st.drivenLine ~= "lane" and meet and meet.class == "oncoming" and old) then return false end
  local k = kinematics()
  if not k or k.speed > 8 then return false end
  local v = max(k.u, 0)
  local pr = P.project(old, k.rx, k.ry, st.hint, k.z)
  local _, ttc = VEH.maneuverTarget(k, pr, "lane_entry", meet.id, meet.gap)
  if not ttc or ttc >= 2 then return false end
  local before = VEH.aimPoint(old, pr, v)
  local after = VEH.aimPoint(path, P.project(path, k.rx, k.ry, nil, k.z), v)
  if not (before and after) then return false end
  local tight = abs(P.pointAt(old, pr.s).k) >= 1 / 12
  for i = pr.i + 1, old.n do
    local p = old.pts[i]
    if tight or p.s > pr.s + C.lookahead(v) + 3 then break end
    tight = abs(p.k) >= 1 / 12
  end
  local jump = VEH.MAN.aimJump(before.x, before.y, after.x, after.y, k.fx, k.fy)
  if not tight or jump <= 1 then return false end
  st.lateMeet = {id = meet.id, gen = meet.gen, stop = P.pointAt(old, pr.s + VEH.meetStopAhead(meet, v))}
  st.laneMode, st.laneEntry, st.lineGate, st.profDirty = "full", nil, nil, true
  if st.laneL then st.laneL.mode = "full" end
  c.send("lane_hold", st.runId, {id = meet.id, why = "late_corner", aim_jump = round2(jump), ttc = round2(ttc)})
  return true
end

function VEH.buildWindow(pts, c, atCar, mayKeep, reframe)
  if type(pts) ~= "table" then return nil end
  local t0 = VEH.costClock()
  local opts, lineFn, trackMin = windowOpts(pts, atCar, reframe)
  opts.bounds = lineFn
  local path = P.build(pts, opts)
  -- (0.4.5 PG fix 3: a wide turn whose band the built line's envelope
  -- leaves: rebuilt once without it, VEH.turnMiss)
  if path and VEH.turnMiss(c, path) then
    -- (D fix 5, Codex review) the miss stays the record's (r.noWide):
    -- reset at once, the accepted record waited and rebuilt for it forever
    path = P.build(pts, opts)
  end
  if not path then VEH.failedWiden() return nil end
  if c and VEH.deferLaneEntry(path, c) then return st.win, true end
  local why = nil
  if path and path.line then VEH.missStep(c, not path.line.ok, path.line.why) end
  if path and path.line and not path.line.ok then
    why = "solve_fail"
    if VEH.failedWiden() then
      if mayKeep then return st.win, true end
      return nil
    end
    if mayKeep and VEH.keepOk(opts) then
      -- The driving path stays; count the build to avoid a rebuild every frame.
      if st.edgeRun then EDGE.built(st.edgeRun, st.t, st.edgeMap, (edgeReach())) end
      return st.win, true
    end
    -- (the centre on the raw route's frame, as before the corner arcs: stage
    -- 1's corridor around an arc whose apex is the room would reach past it)
    opts.bounds, opts.anchor, opts.cornerArc = nil, nil, nil
    path = P.build(pts, opts)
    if not reframe then path = VEH.centreAtCar(path) end
  elseif path and opts.bounds and opts.lineMode ~= "lane" and VEH.hwMissingAt(path) then
    -- no road width at the car (lineState's hw_missing): the line's bounds
    -- there are fearless/line's CENTRE, and the anchor covers a sample only
    -- within them + ANCHOR_REACH, so a driving path farther out was left
    -- free and the line jumped onto the centre under the car (a play test:
    -- 2.3-3 m at 26 m/s, 0.4.4 P4). The centre faded in from the driving
    -- path at the car instead, as after a failed line choice (within the
    -- line's bounds where the road has widths).
    opts.bounds, opts.anchor, opts.cornerArc = nil, nil, nil
    if reframe then path = P.build(pts, opts)
    else path = VEH.centreAtCar(P.build(pts, opts), path) end
  end
  if not path then return nil end
  if opts.lineMode == "lane" and path.turns == nil then path.turns = VEH.lanePlanTurns(pts) end
  local turnN = st.turnN
  VEH.turnAfterBuild(c, path)
  if st.turnN ~= turnN then VEH.winDump(c, pts, "turn") end
  VEH.cornerLog(c, path, opts)
  path.ms = (VEH.costClock() - t0) * 1000
  path.trackMin = opts.bounds and trackMin or nil
  -- (the log's: the bounds' allowance by speed is the p95's envelope, at
  -- most its value over the whole window, VEH.trackAtFn)
  path.trackEnv = opts.bounds and LN.trackP95Env(st.trackWin) or nil
  path.srcPts = pts -- the edge check's rebuilds and its probe's window
  path.lineMode = opts.bounds and opts.lineMode or nil
  path.laneTag = path.lineMode == "lane" and not why and VEH.laneTag() or nil -- (only a lane solve that succeeded)
  path.laneEndS = path.laneTag and opts.entry and opts.entry.sLane
  path.laneKey = opts.laneKey -- (what its lane bounds were built with: VEH.laneStep)
  if not why and opts.bounds then
    -- (a line off the probed strip is not driven: its road build, or the driving path kept)
    local kept
    path, kept = VEH.meetAfterBuild(c, pts, opts, path)
    if kept then VEH.failedWiden() return st.win, true end
  end
  path.zone = not why and VEH.zoneLine(path, opts.zoneO) or nil
  VEH.laneBuilt(opts, why)
  if st.edgeRun then EDGE.built(st.edgeRun, st.t, st.edgeMap, (edgeReach())) end
  st.widenVeto = nil
  lineState(path, why, c)
  return path
end

local function buildWindow(pts, c, ...)
  return VEH.measure(c.cost, "window_build", VEH.buildWindow, pts, c, ...)
end

-- The line for pts within the constraints list (fearless/cons bounds on
-- the line mode's: the evasion corridor and the obstacles' cuts), anchored
-- to the driving path. A failed solve is a failure (nil, why): with
-- constraints there is no unbounded fallback (0.3.6 8.4 decision 2).
-- path.ms: the build time; path.srcPts: pts.
local function solveCons(pts, list, decide)
  if type(pts) ~= "table" or #pts < 2 then return nil, "pts" end
  local t0 = VEH.costClock()
  local opts, lineFn, trackMin = windowOpts(pts)
  -- standing still (an evasion decided after DECIDE_HOLD): the line may
  -- leave the car's place at once, no continuity to keep under it
  local k = kinematics()
  local a = opts.anchor
  local candidate = list[#list]
  if decide and a and k and candidate and candidate.crawl then
    -- Hold the actual rear axle through the first sample, then steer out at crawl speed.
    opts.anchor = startAnchor(st.path or st.win, k, a.carS, 8) or a
    a = opts.anchor
    a.fromS, a.untilS = a.carS, a.carS + 0.5
    opts.step = 0.5
  elseif a and k and max(k.u, 0) < STILL_V then
    a.untilS = a.fromS + ANCHOR_STILL
    -- Keep a sample inside the short anchor before steering out from the held queue.
    if (decide and st.obstacle and (st.obstacle.standing or st.obstacle.queueSqueeze))
      or (st.ev and st.ev.rec and st.ev.rec.standing) then
      opts.step = ANCHOR_STILL
    end
  end
  -- A decision's solve: the continuity anchor (the window cadence's: the
  -- look-ahead + 0.6 s) ends DECIDE_FREE_S of travel before the first
  -- obstacle's influence interval, at least the reaction distance after
  -- the car: else a late obstacle within it can never be passed (every
  -- line held at the old one over the cut: "anchor"; 0.3.6 8.4 (b)).
  if decide and a and k then
    local sCut = CN.cutStart(pts, list, st.dims)
    local v = max(k.u, 0)
    if sCut then
      a.untilS = min(a.untilS, max(a.fromS + max(ANCHOR_STILL, v * CN.REACT), sCut - v * DECIDE_FREE_S))
    end
  end
  local fn, res = CN.bounds(lineFn, list, st.dims, max(LN.TRACK_FLOOR, trackMin or 0), {edgeMap = st.edgeMap})
  opts.bounds = fn
  local path = P.build(pts, opts)
  if not path then return nil, "build" end
  if not (path.line and path.line.ok) then
    -- a parked car's pass in the lane mode: the constraints widen the lane's
    -- bounds over the pass; should that fail, the full road's (0.4.0 10.4:
    -- the oncoming lane's reservation, not the lane bound, decides)
    if opts.lineMode == "lane" and not st.consFull and VEH.trafficList(list, decide) then
      st.consFull = true
      local p2, w2, i2 = solveCons(pts, list, decide)
      st.consFull = nil
      return p2, w2, i2
    end
    return nil, res.why or (path.line and path.line.why) or "solve", res.info
  end
  path.ms = (VEH.costClock() - t0) * 1000
  path.trackMin = trackMin
  path.trackEnv = LN.trackP95Env(st.trackWin)
  path.srcPts = pts
  path.lineMode = opts.lineMode
  path.zone = VEH.zoneLine(path, opts.zoneO)
  return path
end

-- The evader's decision solve (fearless/evader ctx.solve).
local function solveDecide(pts, list)
  return VEH.measure(VEH.costMeter(), "constraint_solve", solveCons, pts, list, true)
end

-- The driving profile's speed.profile opts for the evasion's checks
-- (fearless/evader ctx.popts, cons feasible / passTime): the learned
-- limits of this frame, the shoulder's grip on the whole profile when
-- shoulder (its braking envelope too: stopMax caps the stopping
-- capability, cons stopOf), the scan's top speed.
local function evadePopts(shoulder)
  local g = gripCtx(st.profile)
  if shoulder then g.shoulder = shoulderLimit() end
  local vMax = st.scanOn and min(V_MAX, st.radarV or V_MAX) or V_MAX
  -- an overtake's candidate or live record: the pass's acceleration as its
  -- plan (VEH.passAccel: the acceptance's sight need on it)
  local pass = VEH.passCand()
  -- (0.4.8 N3: and its racing share on a loose surface, dirLimit's g.race;
  -- N5: not while a live pass drops back, VEH.passPower "back")
  if pass and VEH.passPower() ~= "back" then g.race = true end
  local function aAccel(v)
    local a = dirLimit(g, "accel", v)
    if pass then a = VEH.passAccel(v, a, g.shoulder) end
    return a
  end
  return {aLat = function(v) return (dirLimit(g, "lat", v)) end, aAccel = aAccel,
    aBrake = function(v) return (dirLimit(g, "brake", v)) end, vMax = vMax,
    stopMax = shoulder and shoulderStop(g.stop, g.mu) or nil}
end

-- The "keep" log of a rejected path while evading (once per reason).
local function keepLog(c, rec, why, seq)
  if rec.keepWhy == why then return end
  rec.keepWhy = why
  c.send("evade", st.runId, {phase = "keep", id = rec.id, win = seq or st.seq, reason = why, cons = #rec.list})
end

-- A window's path while evading (0.3.6 8.4 decision 2): solved within the
-- active constraints and validated from the car's place (the footprints'
-- clearance, the road edge, the braking envelope, off the line mode's
-- bounds only where ground-probed); an accepted path takes its own braking
-- headroom (evader retarget: rec.aNeed for the speed profile). Returns path
-- or nil, why.
local function consWindow(pts, c)
  local rec = active()
  local path, why = VEH.measure(c.cost, "constraint_solve", solveCons, pts, rec.list)
  if not path then return nil, why end
  local k = kinematics()
  if not k then return nil, "kinematics" end
  local s = P.project(path, k.rx, k.ry, nil, k.z).s
  for _, cn in ipairs(rec.list) do
    if cn.queueSqueeze and VEH.resInterval(path, s, cn) then return nil, "divider" end
    -- (q134b re-review) a flipped old constraint's line stays on the own half on every later window too
    if cn.flipped and VEH.resInterval(path, s, cn, true) then return nil, "flip_divider" end
  end
  local po, v, stopA = evadePopts(rec.shoulder), max(k.u, 0), stopCap()
  po.caps = CN.caps(path, rec.list, st.dims) -- a squeeze's speed cap (0.4.3)
  local ok, vwhy = CN.validate(path, rec.list, st.dims, {from = s, feasible = {popts = po,
    sCar = s, v = v, stopA = stopA, react = CN.REACT}})
  if not ok then return nil, vwhy end
  -- off the line mode's bounds only on the ground the decision probed
  if not EVR.probeCovers(rec, path) then return nil, "probe" end
  local fit, fwhy = EVR.retarget(rec, path, po, s, v, stopA)
  if not fit then return nil, fwhy end
  if st.edgeRun then EDGE.built(st.edgeRun, st.t, st.edgeMap, (edgeReach())) end
  st.widenVeto = nil
  lineState(path, nil, c)
  rec.keepWhy = nil
  return path
end

-- The rear axle on the window (k: kinematics).
local function onWindow(k)
  local pw = P.project(st.win, k.rx, k.ry, st.winHint, k.z)
  st.winHint = pw.i
  return pw
end

local function evadeIo(c)
  local ob, id = OB(), st.runId
  return {
    probe = function(key, line, opts) return ob.groundProbe(id, key, line, opts) end,
    result = function(key) return ob.groundResult(id, key) end,
    cancel = function(key) ob.groundCancel(id, key) end,
    send = function(f)
      if VEH.PK.trackOf(f.id) ~= nil then
        f.src = "traffic" -- a parked car (10.4)
      elseif VEH.PS.trackOf(f.id) ~= nil then
        f.src = "pass" -- an overtake (10.5)
      end
      c.send("evade", id, f)
      VEH.standEvade(c, f)
      VEH.knobEvade(c, f)
      VEH.dbgEvade(f)
      VEH.obsSampleEvade(f)
    end,
  }
end

-- One frame of evasion while driving (pr: the rear axle on the driving
-- path). Returns true when the driving path changed. The commitment drives
-- the evader's validated local solution at once and solves the whole
-- window within the constraints (kept when it does not validate). While
-- constraints are active a further obstacle is decided with them (0.3.6
-- 8.4 decision 4); each leaves the list once the car has passed it
-- (cons.passed), and with none left the pending window drives.
function VEH.evadeSweep(line)
  local _, _, left, right = VEH.turnEnv(line)
  local half = st.dims.halfWidth
  for i, p in ipairs(line) do
    p.sl, p.sr = left[i] - half + CN.SWEPT_PAD, right[i] - half + CN.SWEPT_PAD
  end
end

local function evasionStep(c, k, pr)
  local ev, io = st.ev, evadeIo(c)
  local d = st.dims
  local pw = (st.path == st.win) and pr or onWindow(k)
  local prev = ev.rec
  local ctx = {win = st.win, seq = st.seq, sCar = pw.s, v = max(k.u, 0), obs = st.obstacle,
    dt = num(c.simDt) and c.simDt or 0, car = d, aBrake = stopCap(), list = prev and prev.list or nil,
    pose = {x = k.rx, y = k.ry, z = k.z, fx = k.fx, fy = k.fy, rear = d.rear}, solve = solveDecide, popts = evadePopts}
  -- the commitment's switch of the driving path (timed by the evader: the
  -- commit frame); the whole window within the constraints follows in the
  -- next frame (a window solve costs 10-15 ms, rec.rebuildMs)
  ctx.commit = function(rec)
    local obs = ctx.obs
    local pass = st.passPend and st.passPend.id == rec.id and VEH.PS.trackOf(rec.id) ~= nil
    setDrive(rec.path, c, pass and "pass_start" or rec.lastResort and "last_resort"
      or (obs.src == "traffic" and "parked") or "obstacle", pass and "pass_out" or "evade", obs.track, obs.d)
    -- (E3 fix 4: the commit is the decision - the evader's start event comes after it)
    if st.obsSmp and not st.obsSmp.sent then st.obsSmp.evade, st.obsSmp.why = "start", nil end
    VEH.obsSampleEnd(c, "evaded")
    st.obsStopS, st.obstacle, st.obsSmp, st.obsGhost, st.obsLast = nil, nil, nil, nil, nil
    rec.rebuild = true
    rec.standing = ctx.obs and ctx.obs.standing or nil
    VEH.committed(c, rec)
  end
  -- a parked car's pass: the oncoming lane's reservation and sight (10.4)
  if st.obstacle and st.obstacle.src == "traffic" then
    ctx.accept = function(cons, sol) return VEH.accept(c, cons, sol) end
    if k.speed < VEH.PK.CRAWL_V then
      ctx.crawlV = VEH.PK.CRAWL_V
      ctx.sweep = VEH.evadeSweep
    end
    -- a standing car may be squeezed past slowly (0.4.3, style squeezeGap / squeezeV)
    local sty = VEH.style()
    ctx.sideGap = sty.sideGap or 0.5
    if num(sty.squeezeGap) and num(sty.squeezeV) then ctx.squeeze = {gap = sty.squeezeGap, v = sty.squeezeV} end
    ctx.escalate = VEH.escalate(c, k, st.obstacle)
  elseif st.obstacle and st.obstacle.src == "pass" then
    -- an overtake: the reservation, sight and the moving footprints (10.5)
    local obs, cur = st.obstacle, ev.cur
    -- Before the solve, map the same corridor onto the live window. Once
    -- the solve begins, its probe and its work share that window.
    if obs.win ~= st.win and not st.passPlan.standing then
      local back = P.pointAt(obs.win, obs.probe.sBack)
      local sBack = P.project(st.win, back.x, back.y, nil, back.z).s
      if abs(sBack - obs.probe.sBack) > VEH.PASS_SHORT_TOL then
        if not (cur and (cur.work or cur.cands)) then
          local plan = VEH.passView(st.passPlan, st.win)
          -- (a near plan's probe keeps its cells beyond the road and the window its own want asks, as at the start)
          local probe = VEH.PS.probe(st.win, {s = pw.s, front = d.front}, plan,
            {now = st.t, shoulder = obs.shoulderPass, near = plan.nearReach,
              reach = VEH.nearWinNeed(plan, pw, ctx.v)})
          obs.win, obs.probe, obs.reanchored, obs.reach = st.win, probe.probe, true, probe.reach
        end
        ctx.probeWin = obs.win
      end
    end
    ctx.accept = function(cons, sol) return VEH.passAccept(c, cons, sol, pw, ctx.v) end
    -- (q117) a pass of a moving lead alone, started from close behind it (fearless/evader COMMIT_LAT_PASS,
    -- SPEED_SLACK_PASS: the line out starts at once, the probe's age puts the car beside it); a gap return's start,
    -- a standing or a distant lead keeps the strict commit
    local ld, pp = st.lead, st.passPlan
    ctx.close = (pp and not pp.gap and ld and ld.id == pp.id and num(ld.gap) and num(ld.vL) and ld.vL >= VEH.CLOSE_PASS_VL
      and ld.gap <= VEH.CLOSE_PASS_T * ctx.v + VEH.CLOSE_PASS_G) or nil
    -- (0.4.6 L) the front's distance to the pass's divider on a candidate's
    -- path from s (passAccept's R.div): a reuse with ground between the own
    -- bound and a moved probe waits for its own probe's verdict before it
    ctx.divDist = function(path, s)
      local plan = st.passPlan
      if not (plan and d) then return nil end
      local a0 = VEH.passInterval(path, s, VEH.passView(plan, path))
      return a0 and a0 - (s + d.front) or nil
    end
  end
  -- (no commitment on a bad or pre-back-off picture, VEH.planPic, 0.4.4 P1i 1)
  local accept = ctx.accept
  ctx.accept = function(cons, sol, po)
    if not VEH.planPic() then return false, "picture" end
    -- (q134b re-review) any decision whose solution passes a flipped old constraint (also a new static
    -- obstacle's, decided while an escalated flip is active) keeps its line on the own half of the road
    if VEH.flipCrosses(cons, sol) then return false, "flip_divider" end
    if accept then return accept(cons, sol, po) end
    return true
  end
  local rec = EVR.step(ev, ctx, io)
  if rec then return true end
  rec = ev.rec
  if not rec then return false end
  if rec.rebuild then
    rec.rebuild = nil
    local t0 = VEH.costClock()
    local w, why = consWindow(st.win.srcPts, c)
    rec.rebuildMs = (VEH.costClock() - t0) * 1000
    if w then
      st.win, st.winHint = w, nil
      setDrive(w, c, "evade_rebuild")
      return true
    end
    keepLog(c, rec, why)
  end
  EVR.track(rec, EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth), pr.lat)
  if not rec.pastS1 then
    -- the harder entry braking (aNeed) holds until the front reaches the obstacle
    local s1 = P.project(st.path, rec.s1.x, rec.s1.y, nil, k.z).s - d.front - EV.FACE_GAP
    if pr.s >= s1 then rec.pastS1, st.profDirty = true, true end
  end
  -- a last-resort pass brakes until the front is past the obstacle
  for _, cn in ipairs(rec.list) do
    if cn.lastResort and pr.s + d.front >= P.project(st.path, cn.back.x, cn.back.y, nil, k.z).s then
      cn.lastResort, st.profDirty = nil, true
    end
  end
  local obs = st.obstacle
  if obs and not ev.cur then
    rec.stops = rec.stops or {}
    if not rec.stops[obs.id] then
      rec.stops[obs.id] = true
      io.send({phase = "stop", id = obs.id, evading = rec.id, win = st.seq, d = obs.d, lat = obs.lat})
    end
  end
  -- a constraint's cut leaves once passed and back on the road (a shoulder
  -- pass keeps its shoulder grip and off-road allowance until then); its
  -- corridor once the driving path at the car is back within the line
  -- mode's own bounds (evader.prune)
  if abs(pw.lat + devAt(st.win, pw)) + d.halfWidth > pw.hw then return false end
  ctx.path, ctx.home, ctx.t = st.path, EVR.atHome(st.path, pr), st.t
  local ended, changed = EVR.prune(ev, ctx, io)
  if not ended then
    if changed then st.profDirty = true end
    return false
  end
  if not ev.cur then io.cancel(nil) end
  local pend = st.pending
  st.pending = nil
  -- the newest window, or the current one's line (the driving path may be
  -- the local solution) anchored to the driving path
  local pts = pend and pend.pts or (st.path ~= st.win and st.win.srcPts) or nil
  local win = pts and buildWindow(pts, c)
  if not win then return false end
  st.win, st.winHint = win, nil
  st.winEnd = {win = win, t = st.t} -- anchored to the car's place (VEH.passEndWin)
  if pend then st.goalW = validGoal(pend.goalDist) end
  setDrive(st.win, c, "evade_return")
  return true
end

-- Rebuilds the current window from its own points (the edge map changed;
-- anchored to the window as any new one is). Returns true when the driving
-- path changed. pr: the rear axle on the old driving path. The new speed
-- profile starts at the old one's planned speed there (st.profV0) when the
-- car is under it, not at the car's: the rebuild is the map's, not a new
-- plan, and must not pull the plan under the car down to the car's own
-- speed (a mid-curve slide, a car lagging its plan while it accelerates:
-- test_vown_countersteer's kick, test_vown's reach at the scan's cap; 0.3.6
-- 8.3). An old plan more than edge.CONT_DV under the car is not its plan:
-- the car's speed then (edge.rebuildV0, in driveStep).
local function rebuildWindow(c, pr)
  if VEH.crawlOn() then return false end -- (q107)
  local pts = st.win and st.win.srcPts
  -- (only a profile of this path: a new window's is rebuilt this frame)
  local vOld = pr and st.prof and st.path and not st.profDirty and (SP.at(st.path, st.prof, pr.s)) or nil
  local w, kept = nil, false
  if pts then w, kept = buildWindow(pts, c, nil, true) end
  if not w or kept then return false end
  st.win, st.winHint = w, nil
  if st.edgeRun then st.edgeRun.rebuilds = st.edgeRun.rebuilds + 1 end -- (q107: none with the centre line, a crawl's end)
  setDrive(w, c, "edge_rebuild")
  st.profV0 = num(vOld) and vOld or nil
  return true
end

-- The lane mode's window rebuild (as rebuildWindow, which counts the edge
-- check's rebuilds: no edge run with the menu's centre line).
function VEH.laneRebuild(c, pr)
  if VEH.crawlOn() then return false end -- (q107)
  local pts = st.win and st.win.srcPts
  local vOld = pr and st.prof and st.path and not st.profDirty and (SP.at(st.path, st.prof, pr.s)) or nil
  local w, kept = nil, false
  if pts then w, kept = buildWindow(pts, c, nil, true) end
  if not w or kept then return false end
  st.win, st.winHint = w, nil
  setDrive(w, c, "lane_rebuild")
  st.profV0 = num(vOld) and vOld or nil
  return true
end

-- The meeting the lane mode plans (st.laneMeet) from lanemode's nearest
-- meeting and its nearest oncoming one (0.4.4 P1a, the 28.11. face-off on a
-- 3.2 m road: following a lead at ~24 m, the lead's meeting always won and
-- no narrow meeting was planned for the oncoming car behind it until the
-- lead squeezed past, too late for anything but the guard's emergency
-- stop): a lead's meeting gives way to a narrow oncoming meeting (the
-- shoulder strip and its probe, else the narrow stop, in time); the lead
-- keeps its own following (leadStep) and is kept in st.laneLead.
-- An oncoming car that stopped (onc class "stopped", lanemode) wins only as
-- the current accepted meeting (VEH.meetStripKeep: its strip and gen), so
-- its strip and slow cap stay (Codex review of P1a, finding 5).
-- A stopped one nearest hides no moving oncoming car behind it (onc.next,
-- Codex re-review of P1c): its narrow meeting wins when the stopped one is
-- not eligible or when it comes first (the nearer meeting needs action first).
function VEH.laneMeetPick(meet, onc)
  st.laneLead = nil
  -- (Codex second re-review, P1g) a stopped car nearest without its accepted
  -- strip hides no moving narrow meeting behind it either (onc.next): that one
  -- needs action first (leadStop and the guard still stop for the stopped car,
  -- and it is picked again once its strip is accepted)
  -- (Codex review B, P1k item 6) a zero-speed oncoming car standing on its
  -- own side (lanemode's still) as a stopped one: the moving one behind it
  -- (onc.next) is planned
  local bare = meet ~= nil and (meet.class == "stopped" or meet.still == true) and not VEH.meetStripKeep(meet)
  if not (meet and (meet.class == "lead" or bare) and onc) then return meet end
  local pick = onc ~= meet and onc.narrow and (onc.class == "oncoming" or VEH.meetStripKeep(onc)) and onc or nil
  local nx = onc.next
  if nx and nx ~= meet and nx.narrow and nx.class == "oncoming"
    and (pick == nil or (pick.still and not VEH.meetStripKeep(pick)) or nx.ds < pick.ds) then
    pick = nx
  end
  if not pick then return meet end
  st.laneLead = meet
  meet.t = st.t
  return pick
end

-- The full road is available only if an unseen oncoming car leaves enough
-- time to reach the middle of the own side.
function VEH.fullLineGate(k, prev)
  local T, win = st.traffic, st.win
  local own = T and T.ego
  if not (win and own and st.dims) then return nil end
  -- A pass owns the line while it runs.
  if st.pass then return nil end
  -- A missing picture or sight sample is not clear = 0: keep the last decision.
  if not VEH.picOk() then return prev end
  local lf, lb = own.lf, own.lb
  if st.twoWay and not (num(lf) and num(lb)) then lf, lb = 1, 1 end
  local rhd = st.rhd == true
  local hw = min(own.hw, LN.hwMax(own))
  local div = LN.divider(lf, lb, hw, rhd)
  if not div then return nil end
  local lane = ((rhd and -hw or hw) + div) / 2
  -- Also budget the move from the road centre before releasing a lane hold.
  local dd = max(abs(own.d - lane), abs(lane))
  local v, style = max(k.u, 0), VEH.style()
  local defaults = VEH.STYLE.fearless
  local need = (v + (style.vAssume or defaults.vAssume))
    * ((style.laneReturnReact or defaults.laneReturnReact) + VEH.LM.returnTime(dd, style))
    + (style.laneReturnMargin or defaults.laneReturnMargin)
  -- (a scan still without its first result only knows a lower bound)
  local sight, partial = VEH.sightScan(k, nil, need)
  if not sight and not (partial and partial >= need) then return prev end
  local clear = min(VEH.LM.sight(v, style), sight or partial)
  -- Where the route itself ends within the sight (the goal is on this window,
  -- so routeRange is the route's end, not just the window's) no unseen
  -- oncoming car can come. A window that merely ends early proves nothing.
  if st.goalW and T.routeRange and T.routeRange <= clear then return nil end
  if clear < need then return {need = need, clear = clear} end
end

-- Close to a turn the road-limited radius cannot fit, use its full-width
-- plan and the wide arc's TURN_V cap. Traffic that can reach the swept
-- area still gets the lane and its meeting stop.
VEH.TURN_ARC_HOLD = 3 -- s: the full line held on a wide arc after the window that drove it
function VEH.soloSharpTurn(k, pr)
  if st.line ~= "full" or not pr or not VEH.picOk() or not st.dims then return false end
  local path = st.path
  local ext = st.dims.front + st.dims.rear
  for _, tw in ipairs(path and path.turns or {}) do
    if tw.line and num(tw.k) and num(tw.kMax) and tw.k > tw.kMax then
      local a, b = VEH.turnSpan(tw, path, pr)
      if a and a <= VEH.CORNER_PRE and b >= -ext and VEH.cornerClear(b + ext, k.u, a - ext) then return true end
    end
  end
  -- The next window can drop the corner while the car is still on its exit
  -- run, or (73a) on the wide arc itself: the rest of the bend from the car
  -- can fit the road's arc within kMax, and a lane switch mid-bend jumps the
  -- aim (q66).
  for _, r in ipairs(st.turns or {}) do
    if r.wideOn and r.line then
      local p = r.line[#r.line]
      local x, y = p.x - k.rx, p.y - k.ry
      local b = x * r.d2x + y * r.d2y
      local on = abs(b) <= ext and abs(x * r.d2y - y * r.d2x) <= ext and k.fx * r.d2x + k.fy * r.d2y >= VEH.TURN_LEG_COS
      -- (Codex review) the arc and its exit run only (not the entry run: a
      -- fork going straight), and only VEH.TURN_ARC_HOLD s after a window
      -- last drove it
      local fresh = st.t - (r.tDriven or -math.huge) <= VEH.TURN_ARC_HOLD
      for j = r.arcI0 or 1, #r.line - 1 do
        if on or not fresh then break end
        local q, q2 = r.line[j], r.line[j + 1]
        local tx, ty = q2.x - q.x, q2.y - q.y
        local len = sqrt(tx * tx + ty * ty)
        if len > 1e-6 then
          tx, ty = tx / len, ty / len
          local qx, qy = k.rx - q.x, k.ry - q.y
          local along = qx * tx + qy * ty
          on = along >= 0 and along <= len and abs(qx * ty - qy * tx) <= st.dims.halfWidth + 1
            and k.fx * tx + k.fy * ty >= VEH.TURN_LEG_COS
        end
      end
      if on and VEH.cornerClear(max(b + ext, 0), k.u, 0) then return true end
    end
  end
  return false
end

-- At each new observation (10 Hz, after leadStep): the lane switch
-- (fearless/lanemode step, its meeting in st.laneMeet), the window rebuilt
-- at once when the mode changes where lanes are known (st.laneEntry: on
-- the way into the lane), the lane speed caps. No switch while evading or
-- in a profiling move. Returns true when the driving path changed.
-- An evader returning to the lane can hand its path back to the lane solver.
function VEH.laneStep(c, k, pr)
  local rec = active()
  if st.man or rec and not VEH.evLaneBack(rec) then return false end
  local hold = st.lateMeet
  if hold then
    local tr = st.traffic and st.traffic.tracks[hold.id]
    if tr and VEH.trackGen(hold.id) == hold.gen and (tr.class == "oncoming" or tr.class == "stopped")
      and not VEH.meetPassed(tr, pr, true) and not (rec and VEH.recOwns(rec, hold.id)) then
      return false
    end
    st.lateMeet, st.profDirty = nil, true
  end
  local timer = VEH.timer()
  st.laneL = st.laneL or VEH.LM.new()
  local d = st.dims
  -- a narrow road's stop made for an oncoming car (VEH.narrowStop) keeps the
  -- lane while that car is oncoming: slowed for it, the car's laneSight may
  -- no longer reach it (lanemode's hold would end the stop's lane bounds)
  local ns = st.narrowStop
  local nTr = ns and st.traffic and st.traffic.tracks and st.traffic.tracks[ns.id]
  if nTr and nTr.class == "oncoming" and st.laneL.mode == "lane" then st.laneL.lastT = st.t end
  -- (q106) and an early return's lane until the pass is done: the free line drifts back across the road slowly
  if st.pass and st.pass.early and not st.pass.done and st.laneL.mode == "lane" then st.laneL.lastT = st.t end
  local mode, _, meet, onc = VEH.LM.step(st.laneL, st.traffic, st.path, {s = pr.s, v = max(k.u, 0),
    halfLen = d and (d.front + d.rear) / 2 or nil}, VEH.laneSightStyle(), st.t)
  meet = VEH.laneMeetPick(meet, onc)
  if meet then meet.t, meet.gen = st.t, VEH.trackGen(meet.id) end
  st.laneMeet = meet
  VEH.twoWayStep(meet, onc)
  -- The lane memory and a lead that is pulling away can keep a stopped
  -- car on the short-radius line after the oncoming car has passed.
  local soloTurn = (not meet or (meet.class == "lead" and num(meet.vO) and meet.vO > max(k.u, VEH.TURN_V)))
    and not onc and VEH.soloSharpTurn(k, pr)
  if soloTurn then mode = "full" end
  st.lineGate = mode == "full" and not soloTurn and VEH.fullLineGate(k, st.lineGate) or nil
  if st.lineGate then mode = "lane" end
  mode = VEH.laneFullHold(mode, soloTurn) -- (q165b)
  local changed = mode ~= (st.laneMode or "full")
  if changed and mode == "lane" then st.laneModeT = st.t end -- (q165b)
  st.laneMode = mode
  -- (0.4.7) the lane wanted but the window not lane-eligible (no lane
  -- counts, the road not assumed two-way): a line_ne event (why
  -- "not_eligible") when that starts, its own name so that the line events
  -- stay the line's changes; value the line driven, two_way st.twoWay's car
  local ne = mode == "lane" and st.win ~= nil and not VEH.laneEligible(st.win.srcPts) or nil
  if ne and not st.laneNE then
    c.send("line_ne", st.runId, {value = st.lineNow, why = "not_eligible", mode = st.line, win = st.seq,
      id = meet and meet.id, meet = meet and num(meet.ds) and round2(meet.ds) or nil,
      two_way = st.twoWay and st.twoWay.id or nil})
  end
  st.laneNE = ne
  VEH.lanePickStep(c, k, pr)
  VEH.meetStep(c, k, pr)
  VEH.swerveStep(c, k, pr)
  VEH.laneCapsStep(c, k)
  -- (veh_ms: the switch and its caps; a rebuild's time is the window's path_ms)
  st.vehMs = (st.vehMs or 0) + VEH.stopTimer(timer)
  if changed then st.laneEntry = mode == "lane" end
  -- the window's lane bounds no longer what it was built with (the mode,
  -- the lane eligibility or the narrow hug changed, plan 8.5): rebuilt now
  -- (a window not from buildWindow, e.g. an evasion's: on a mode change
  -- where the lane is eligible)
  if not st.win then return false end
  local key, built = VEH.laneKey(st.win.srcPts), st.win.laneKey
  if rec then
    -- (the way back into the own lane: the record ends at the next evasion
    -- step, fearless/evader prune without a return end, and the new window
    -- is built in the lane anchored to the driving path, as at a "returned";
    -- a rebuild within the corridor failed its braking envelope, "speed")
    if key ~= (built or "off") and key ~= "off" then
      for _, cn in ipairs(rec.list) do cn.retEnd = nil end
    end
    return false
  end
  -- (an open corner that a car now reaches, Codex review M1: rebuilt at
  -- once, on the way back into the lane, VEH.cornerShut)
  local shut = built ~= nil and VEH.cornerShut(st.win, k)
  if built then
    if key == built and not shut then return false end
    if not changed then st.laneEntry = key ~= "off" end
  elseif not (changed and VEH.laneEligible(st.win.srcPts)) then
    return false
  end
  if not VEH.laneRebuild(c, pr) then return false end
  VEH.laneCapsStep(c, k) -- (the new window's way in)
  return true
end

-- Whether the active record rec is on its way back into the own lane
-- (0.4.7 int-047): every constraint passed (fearless/evader prune:
-- returning), on a road without lane counts (st.win's points) with an
-- oncoming car tracked (a road with them, or none: the corridor's way back
-- onto the line mode's bounds as before).
function VEH.evLaneBack(rec)
  local list = rec and rec.list
  if not list or #list == 0 or not st.win or VEH.hasLanes(st.win.srcPts) then return false end
  for _, cn in ipairs(list) do
    if not cn.returning then return false end
  end
  for _, tr in pairs(st.traffic and st.traffic.tracks or {}) do
    if tr.class == "oncoming" then return true end
  end
  return false
end

-- Whether a corner of the car (k: kinematics) is beyond the road's edge
-- from the raw route (the edge guard, decision 6; 0.4.3 5j-A: the room's
-- edge on the corner's side and segment, fearless/edge cornerEdge, its
-- bend sweep and GUARD_TOL, fearless/edge overEdge), and that corner's side
-- ("left" | "right").
local function cornerOver(k)
  local d = st.dims
  if not d then return false end
  for j, q in ipairs(EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)) do
    local pq = P.project(st.win, q.x, q.y, st.winHint, k.z)
    local p = st.win.pts[pq.i]
    local o = pq.lat + devAt(st.win, pq)
    -- (on a wide turn's probed band, 0.4.5 PG: over only beyond it)
    local b = VEH.turnBandAt(st.win, pq)
    if p and p.hwGiven ~= false and num(pq.hw) and pq.hw > 0
      and EDGE.overEdge(o, pq.hw, EDGE.cornerEdge(p, st.win.pts[pq.i + 1], o), p.k, j <= 2 and d.front or d.rear)
      and not (b and o >= b.tbL and o <= b.tbR) then
      return true, o > 0 and "right" or "left"
    end
  end
  return false
end

-- The edge guard's centre line is temporary (0.4.3 L1 item 4b):
-- st.edgeCentre = {side (the corner's that set it), odo (the odometer at
-- the last bad cell of that side)}; after EDGE_CLEAN_M without one the line
-- goes back to the full road (lineWhy "edge_clean"; the edge map's per-side
-- caps stay). A centre line from the menu (st.lineWhy not edge_unclear)
-- stays. Returns true when it switched.
function VEH.edgeCleanStep(events)
  local ec = st.edgeCentre
  if not ec then return false end
  if st.line ~= "centre" or st.lineWhy ~= "edge_unclear" then
    st.edgeCentre = nil
    return false
  end
  for _, e in ipairs(events) do
    if not ec.side or e.side == ec.side then ec.odo = st.odo or 0 end
  end
  if (st.odo or 0) - ec.odo < VEH.EDGE_CLEAN_M then return false end
  st.line, st.lineWhy, st.edgeCentre = "full", "edge_clean", nil
  return true
end

-- A mixed contact on side `side` (decision 5): a bad record (reason
-- "mixed") at that side's edge point beside the car: the raw route's point
-- under the rear axle (pr: on the driving path, dev: its offset from the
-- raw route) + the probe's edge offset.
local function markMixed(k, pr, dev, side, s)
  local o = pr.lat + dev
  local rx, ry = pr.ty, -pr.tx
  local sg = side == "right" and 1 or -1
  local p = st.path.pts[pr.i]
  local e = min(pr.hw, LN.hwMax(p)) - LN.EDGE_MARGIN
  local bx, by = k.rx - o * rx, k.ry - o * ry
  EDGE.record(st.edgeMap, bx + sg * e * rx, by + sg * e * ry, sg * rx, sg * ry, false, "mixed", s, side)
end

-- One driving frame of the edge check (0.3.6 8.3; k: kinematics, pr: the
-- rear axle on the driving path): a new window's probe, the mixed contact,
-- the edge events, the edge guard and the window's rebuild when the map
-- changed. Returns true when the driving path changed.
local function edgeStep(c, k, pr)
  local run, map, ob = st.edgeRun, st.edgeMap, OB()
  if not (run and pr and st.win) then return false end
  st.odo = (st.odo or 0) + max(k.u, 0) * (num(c.simDt) and c.simDt or 0)
  local dev = devAt(st.path, pr)
  st.devMax = max(st.devMax or 0, abs(dev))
  if ob and ob.edgeWindow and st.win.srcPts and st.win.srcPts ~= st.edgePts then
    st.edgePts = st.win.srcPts
    ob.edgeWindow(st.runId, st.edgePts, map)
  end
  local reach, res = edgeReach()
  local carS = res and res.carS
  -- the line's own frames: not a manoeuvre's (it leaves the line on purpose)
  local free = st.lineNow ~= "centre" and not active()
  local lrn = LRN()
  local surfs = lrn and lrn.contactSurfaces and (lrn.contactSurfaces(st.runId)) or nil
  -- (0.4.6) the road's own surface class: a loose road's mixed contact is
  -- its own patch, not its edge (EDGE.mixedCounts)
  EDGE.roadStep(run, surfs, L.surfaceClass, st.odo)
  local mixedSide = nil
  if free and surfs then
    local p = st.path.pts[pr.i]
    local bound = p and num(p.blo) and num(p.bhi) and (dev > 0 and p.bhi or -p.blo) or nil
    if bound and EDGE.mixedCounts(run, surfs, L.surfaceClass) then
      local side = EDGE.mixedStep(run, st.t, dev, bound)
      if side then markMixed(k, pr, dev, side, carS) end
      mixedSide = side
    end
  end
  -- (L3a) a hit or a mixed contact beyond the given edge: the hit memory
  VEH.hitStep(k, pr, dev, mixedSide, carS)
  -- (L3a) the window's widened spans, once a build
  if st.path ~= st.widenLogged then
    st.widenLogged = st.path
    VEH.widenLog(c, st.path)
  end
  -- one event per new bad cell; inAnchor: within the reach the next
  -- window's anchor holds (its line cannot move off it: decision 4)
  local events = EDGE.drainCellEvents(map, run)
  if #events > 0 then
    local v = max(k.u, 0)
    local hold = max(ANCHOR_MIN, C.lookahead(v) + v * ANCHOR_TIME_S)
    for _, e in ipairs(events) do
      local ahead = (num(e.s) and num(carS)) and e.s - carS or nil
      local inAnchor = e.reason == "mixed" or (ahead ~= nil and ahead < hold)
      if inAnchor then run.inAnchor = (run.inAnchor or 0) + 1 end
      c.send("edge", st.runId, {x = round2(e.x), y = round2(e.y), s = num(e.s) and round2(e.s) or nil,
        side = e.side, reason = e.reason, margin = round2(run.extra[e.side] or 0),
        ahead = ahead and round2(ahead) or nil, anchor = inAnchor, win = st.seq,
        -- the hazard's height and its located face (0.4.3 C2; no behaviour)
        dz = num(e.dz) and round2(e.dz) or nil, face = num(e.face) and round2(e.face) or nil})
    end
  end
  if active() then return false end
  if not st.widenVeto and VEH.edgeCleanStep(events) then return rebuildWindow(c, pr) end
  if st.line ~= "full" and not st.widenVeto then return false end
  local over, side = false, nil
  -- (a wide turn's band: the probed ground beyond the edge counts as the
  -- road's, cornerOver; 0.4.5 PG)
  if free and not st.widenVeto then over, side = cornerOver(k) end
  if free and not st.widenVeto and EDGE.guardStep(run, st.t, over) then
    -- the road's edge is not where its width says: the centre until the
    -- probe has seen EDGE_CLEAN_M of that side clean (VEH.edgeCleanStep), a
    -- new window at once (lineState sends the "line" event)
    st.line, st.lineWhy = "centre", "edge_unclear"
    st.edgeCentre = {side = side, odo = st.odo or 0}
    return rebuildWindow(c, pr)
  end
  if not st.widenVeto and EDGE.rebuildDue(run, st.t, map, reach, st.odo) then
    if rebuildWindow(c, pr) then return true end
  end
  if st.widenVeto then
    -- Keep braking on the old line until the edge guard's centre fallback builds.
    st.line, st.lineWhy = "centre", "edge_unclear"
    st.edgeCentre = {odo = st.odo or 0}
    return rebuildWindow(c, pr)
  end
  return false
end

-- (self-tune (c), docs/self-tune-plan.md 9) Applied thresholds are fixed
-- for the run, changing only at the next start.
function VEH.tuned(name, default)
  local tune = st and st.tune
  local value = type(tune) == "table" and rawget(tune, name)
  if num(value) then return value end
  return default
end

-- (q137, docs/briefs/q137_crash_knobs.md) The knobs that most directly decide whether the own car runs into
-- traffic or an obstacle, with the values in force this run (style, module constants, VEH.tuned): logging
-- groundwork for learning them later from crash / near labels. Nothing reads this back; it changes no behaviour.
function VEH.crashKnobs()
  local sty, f = VEH.style(), VEH.n2
  return {
    -- the vehicle guard and following
    react = f(VEH.GD.REACT), lead_confirm_s = f(VEH.GD.LEAD_CONFIRM_S), min_gap = f(sty.minGap),
    obs_delay = f(sty.obsDelay), follow_t = f(sty.followT), lead_decel_max = f(sty.leadDecelMax),
    guard_lat0 = f(sty.guardLat0), guard_horizon = f(sty.guardHorizon),
    -- a pass and the oncoming lane
    side_gap = f(sty.sideGap), pass_side_gap = f(sty.passSideGap), oncoming_gap = f(sty.oncomingGap),
    reserve_tail = f(sty.reserveTail), pass_gap = f(sty.passGap), pass_divider_t = f(sty.passDividerT),
    -- a standing car, the squeeze and the evader
    stuck_wait = f(sty.stuckWait), squeeze_gap = f(sty.squeezeGap), squeeze_v = f(sty.squeezeV),
    evade_margin = f(EV.MARGIN), edge_extra = f(CN.EDGE_EXTRA), edge_extra3 = f(CN.EDGE_EXTRA3), escalate_s = table.concat(VEH.ESCALATE_S, "/"),
    stand_wait_s = f(VEH.tuned("stand_wait_s", VEH.STAND_WAIT_S)), standoff_s = f(VEH.tuned("standoff_s", VEH.STANDOFF_S)),
    -- crossing cars and narrow meetings
    cross_stop_gap = f(VEH.CR.STOP_GAP), cross_gap = f(sty.crossGap), cross_pad = f(sty.crossPad),
    meet_gap = f(sty.meetGap), narrow_meet = f(sty.narrowMeet),
  }
end

-- One "crash_knobs" log record when the knobs' values differ from the last one logged this run (the first call of a
-- run always logs): why = "start" at the run's start; a value learned and applied mid-run would call it again.
function VEH.crashKnobsLog(c, why)
  local knobs, keys = VEH.crashKnobs(), {}
  for key in pairs(knobs) do keys[#keys + 1] = key end
  table.sort(keys)
  local parts = {}
  for i, key in ipairs(keys) do parts[i] = key .. "=" .. tostring(knobs[key]) end
  local sig = table.concat(parts, ";")
  if st.knobSig == sig or not (type(c) == "table" and c.send) then return end
  st.knobSig = sig
  knobs.why, knobs.tuned = why, st.tune ~= nil and 1 or 0
  c.send("crash_knobs", st.runId, knobs)
end

function M.start(r, _, opts, c)
  local w = window(opts)
  -- a profiling move's path is its exact geometry (fearless_vprofile): the
  -- corridor smoothing would pull M3's circle up to its corridor inwards, so
  -- the car would start off its line (and on a smaller circle)
  local popts = type(opts.maneuver) == "table" and {hw = PATH_HW, smoothIter = 0, smoothZIter = 0}
    or {hw = PATH_HW, corridor = PATH_CORRIDOR, corridorZ = PATH_CORRIDOR_Z}
  local path = P.build(w.pts, popts)
  if not path then return false, "no_route" end
  path.srcPts = w.pts -- the evasion's local solve (a full start replaces it below)
  if st then
    VEH.maneuverClose(c)
    VEH.passDecisionRunEnd(c)
  end
  st = newState(r, path, w)
  local kp, g0p, ks = PR.steerStart(st.profile, nil)
  local steer = st.profile and st.profile.steer
  local lock = type(steer) == "table" and steer.lock
  local g0Prior = num(opts.g0) and opts.g0 > 0 and opts.g0 or g0p or st.G0
  if PR.validSteerLock(lock, g0Prior) then st.kLock = lock end
  -- (self-tune (c), docs/self-tune-plan.md 9) The tuned values GE sent with the start (opts.tune),
  -- validated: {[param] = number inside its safe range, tuned = {...}}, fixed for the whole run
  -- (a value changes only at the next start). nil: an old GE sent none (the defaults apply).
  st.tune = opts.tune ~= nil and VEH.TN.sanitize(opts.tune) or nil
  -- (q103) The level (30-150 %) decides the experiments: above 100 % st.explore is on with the level's share and sight
  -- scales; an explicit opts.explore (tests) overrides them.
  st.level = VEH.LV.valid(opts.level) or VEH.LV.DEFAULT
  st.rng = type(opts.rng) == "function" and opts.rng or math.random
  local explore = opts.explore
  if type(explore) ~= "table" then explore = VEH.LV.of(st.level).explore end
  if type(explore) == "table" and num(explore.p) then
    st.explore = {p = clamp(explore.p, 0, 1), rng = st.rng, optK = explore.optK, kMin = explore.kMin, kMax = explore.kMax,
      meetings = {}, passFlex = {}}
  end
  VEH.passnetStart(c)
  VEH.powerLoad(r.profile) -- (L1) the car's envelope from its profile
  st.geo.centreLat = M.centreLat()
  st.passageOf = VEH.passage -- rebuildProfile's passage caps (above VEH's declaration)
  st.calmOf = VEH.calmOf -- and the calm side's limits (q103 phase 3)
  st.hiGrip = VEH.hiGrip -- and the permanent bend share above 100 % (q162)
  st.turnCapsOf = VEH.turnCaps -- and its wide turns' caps
  VEH.hwPrep(w.pts) -- the first window's width memory (0.4.2 9a)
  -- the menu cap before the first window: its bounds read it (searching)
  st.cap = validCap(opts.cap) or CAP_MAX
  st.frozen = r.profileFrozen == true
  -- the driving line: the full road unless the start asks for the centre;
  -- the first window's line is anchored to the car's own lateral place
  -- (startAnchor), so it starts under the car and leaves it smoothly
  -- a profiling move (fearless_vprofile, docs/v0.3.7-profiling-plan.md 3.1):
  -- its target in st.man (vprofile updates it every frame), on the centre line
  st.man = type(opts.maneuver) == "table" and opts.maneuver or nil
  st.line = (opts.line == "centre" or st.man) and "centre" or "full"
  st.lineNow = st.line
  if st.line == "full" then
    -- the run's edge map and state (0.3.6 8.3): the first window's edges
    -- are probed before it is built (one start frame); without a caster it
    -- starts at the centre and its rebuilds widen it
    st.edgeMap, st.edgeRun, st.odo, st.devMax = EDGE.newMap({outer = true}), EDGE.newRun(), 0, 0
    local k0, cast = kinematics(), OB() and OB().caster and OB().caster()
    local ahead = k0 and EDGE.probeStart(w.pts, st.edgeMap, cast, k0.x, k0.y, k0.speed)
    -- the start anchor's centre path (startAnchor: st.win) within a narrow
    -- road's own room as the windows' stage 1 (0.4.3 C1): its corridor
    -- PATH_CORRIDOR held the first line beyond the road's room
    local cp = P.build(w.pts, {hw = PATH_HW, corridor = PATH_CORRIDOR, corridorZ = PATH_CORRIDOR_Z,
      corridorAt = VEH.corridorFn()})
    if cp then cp.srcPts, path, st.path, st.win = w.pts, cp, cp, cp end
    local lp = buildWindow(w.pts, c, true)
    if lp then path, st.path, st.win = lp, lp, lp end
    -- the build's coverage is the start probe's (no coverage rebuild in the pull-away)
    if lp and ahead then EDGE.built(st.edgeRun, st.t, st.edgeMap, ahead) end
  end
  st.drivenLine = st.lineNow
  st.scanOn = opts.obstacles ~= false
  if opts.countersteer == false then st.slide = nil end
  if OB() then
    OB().begin(r.id, path, {latMode = "path", enabled = opts.obstacles ~= false, probes = opts.evasion ~= false,
      centreLat = st.geo.centreLat})
  end
  st.rhd = w.rhd == true -- the lane mode's driving side (line.bounds opts.rhd)
  if VT() then VT().begin(r.id, w.pts, {rhd = st.rhd}) end
  st.ev = (opts.evasion ~= false and st.scanOn and OB()) and EVR.new() or nil
  st.dims = bodyDims()
  local k = kinematics()
  if not k then
    st = nil
    return false, "no_kinematics"
  end
  local pr = project(k)
  if abs(pr.lat + devAt(st.path, pr)) > pr.hw + OFFROAD_MARGIN then
    st = nil
    return false, "off_route"
  end
  if k.speed >= CALIB_SPEED then st.mode = "drive" end
  -- the profile's steering: K (re-chosen once the start surface is known),
  -- G0 for a moving start only (a sweep measures it)
  if kp then st.K, st.kLearn, st.kSurf, st.kSeed = kp, C.newUndersteer(kp, K_LOAD_X), ks, true end
  if g0p and st.mode == "drive" then st.G0 = g0p end
  -- a profiling move after the first: G0 already measured, no standstill sweep
  if num(opts.g0) and opts.g0 > 0 then st.G0, st.mode = opts.g0, "drive" end
  if not (VG() and VG().begin(r.id, c)) then pcall(function() G("controller").mainController.setGearboxMode("arcade") end) end
  st.proving = true
  -- the run's body geometry once (the next PC log confirms the centre's offset per car)
  if type(c) == "table" and c.send then
    c.send("geometry", r.id, {centre_lat = VEH.n2(st.geo.centreLat), wheelbase = VEH.n2(st.geo.wheelbase),
      half_width = VEH.n2(st.dims.halfWidth)})
    -- (L1: the opposing-lane log is active this run, VEH.oppStep; a run
    -- without a crossing then reads 0 s, not unknown)
    c.send("opp", r.id, {phase = "on"})
    VEH.crashKnobsLog(c, "start")
  end
  driveStep(c, k, 0)
  return true
end

function M.proof(r, c)
  if c.mode ~= "disabled" then return "foreign" end
  if not st or st.runId ~= r.id then return "fail", "driver_lost" end
  local fresh = st.fresh == true
  for _, ch in ipairs(CHANNELS) do
    if not ((c.ownWrites[ch] or 0) > 0) then fresh = false end
  end
  if fresh then r.proofFrames = r.proofFrames + 1 else r.proofFrames = 0 end
  local k = kinematics()
  if not k then return "fail", "no_kinematics" end
  local done = r.proofFrames >= PROOF_FRAMES
  st.proving = not done
  driveStep(c, k, c.simDt, r)
  if done then return "started" end
  return nil
end

-- The radar's vMax for the profile: a fall of more than RADAR_DOWN or a rise
-- of more than RADAR_UP m/s rebuilds it (not every frame). A live frame in
-- which the scan did not run must not raise it: its data is stale.
local function radarStep(c, lim)
  st.scanLim = lim
  -- the reach the latest scanned frame checked: a failed scan stops within it
  if lim and lim.scanned and not lim.failed then st.scanReach = lim.reach end
  local v, old = radarMax(lim), st.radarV
  if old and lim and c.live and not lim.scanned then v = min(v, old) end
  if not old or v < old - RADAR_DOWN or v > old + RADAR_UP then st.radarV, st.profDirty = v, true end
end

-- Parked cars and the oncoming lane's reservation (docs/v0.4-traffic-plan.md 5, 10.4, 10.9) ----
-- A parked car ahead (fearless/parked probe, at each new observation) is a
-- synthetic obstacle for the evader beside the radar's (the nearer one
-- decides). Its pass is accepted (ctx.accept) when it stays in the own lane
-- or the oncoming lane's interval is free (fearless/reserve check) and seen
-- far enough (sightStep, every frame while needed); a held reservation is
-- checked again at each observation until the body crosses the divider
-- (or the stop before the parked car no longer fits), else the pass is
-- given up (evader abort, retried) and the car waits behind it.

-- The track ids of the committed parked-car passes (and the cars beside
-- them in their probes) for guard.leadStop, or nil: true for a parked car,
-- "pass" (no lead in any class) for a standing car gone round (0.4.3).
function VEH.parkSkip()
  local rec = st.ev and st.ev.rec
  if not rec then return nil end
  local out = nil
  -- the committed overtake's passed cars (10.5)
  local ps = st.pass
  if ps then
    out = {}
    for _, id in ipairs(ps.plan.ids) do out[id] = "pass" end
  end
  for _, cn in ipairs(rec.list or {}) do
    local tid = VEH.PK.trackOf(cn.id)
    if tid ~= nil then
      out = out or {}
      -- the car gone round: no lead whatever its class (a standing lead,
      -- fearless/parked's "same" or "other" blocker; 0.4.3), as a parked one
      local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[tid]
      out[tid] = (tr and tr.class ~= "parked") and "pass" or true
      -- the members (cars beside it in its probe; the car itself among them)
      -- never turn a "pass" back into true (a parked-only skip)
      for _, m in ipairs(st.pkMembers and st.pkMembers[cn.id] or {}) do
        if out[m] == nil then out[m] = rec.standing and "pass" or true end
      end
    end
  end
  return out
end

-- Whether a constraints list (or the decision of a parked car) holds a
-- parked car's pass: its solve may fall back to the full road's bounds.
function VEH.trafficList(list, decide)
  local src = decide and st.obstacle and st.obstacle.src
  if src == "traffic" or src == "pass" then return true end
  for _, cn in ipairs(list or {}) do
    if VEH.PK.trackOf(cn.id) ~= nil or VEH.PS.trackOf(cn.id) ~= nil then return true end
  end
  return false
end

-- The driving-line view's record (fearless_vdraw; display only, nothing
-- here reads it back): the latest candidate of kind ("evade", "meet",
-- "pass") in st.dbg[kind] = {t, ok (accepted / committed), reason, id,
-- line (world points {x, y, z}, or nil)}.
function VEH.dbgCand(kind, ok, reason, id, line)
  st.dbg = st.dbg or {}
  st.dbg[kind] = {t = st.t, ok = ok == true, reason = reason, id = id, line = line}
end

-- An evader decision (its "start" or "reject" event f) for the view: the
-- committed record's probe line, or a rejected decision's best line.
function VEH.dbgEvade(f)
  if f.phase ~= "start" and f.phase ~= "reject" then return end
  local ev = st.ev
  local rec, cur = ev and ev.rec, ev and ev.cur
  local line = rec and rec.id == f.id and rec.probeLine or nil
  if not line and cur and cur.id == f.id then
    local cd = cur.cands and cur.cands[1] or cur.work and cur.work.sols and cur.work.sols[1]
    line = cd and cd.line
  end
  VEH.dbgCand(f.src == "pass" and "pass" or "evade", f.phase == "start", f.phase == "start" and "go"
    or f.reasons or f.reason, f.id, line)
end

-- The veh_guard wait's reason for the car id that holds the car.
function VEH.waitReason(id)
  local cw = st.cornerWait
  if cw and (cw.id == id or id == "corner") and not cw.go then return "corner" end
  -- a crossing car yielded to (also one that stopped in the way: the car ahead's stop may bind)
  -- (0.4.12 review 6: of the track's current generation only)
  local gen = VEH.trackGen(id)
  local cd = st.crossPrev and st.crossPrev[id]
  if cd and cd.action == "yield" and gen ~= nil and cd.gen == gen then return "crossing" end
  local ns = st.narrowStop
  if ns and ns.bind and ns.id == id then return "narrow" end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  -- a parked car, or one standing in the way (fearless/parked's blocker, 0.4.2 9b: the probe's)
  local pk = st.pkObs
  if tr and (tr.class == "parked" or (pk and pk.track == id)) then return "parked" end
  -- a car once planned as crossing (it may stand in the way now: "stopped")
  local cs = st.crossSeen and st.crossSeen[id]
  if gen ~= nil and cs == gen then return "crossing" end
  return nil
end

-- 10.4 decision 7, 0.4.2 9b (docs/v0.4.2-meet-plan.md 8.6, 8.7): a meeting
-- with an oncoming car on a narrow two-way road (lanemode meet.narrow) whose
-- room on the own side (VEH.narrowRoom: from the lane build's accepted
-- bounds, 0 on a blocked sample) is narrower than the car + 2 NARROW_SPARE:
-- the stop (rear axle s) style.minGap before the first narrow sample ahead
-- or, when that no longer fits the braking or the car is already in the
-- narrow stretch, before the meeting (VEH.meetStopAhead; kept on the
-- odometer: the meeting point closes in on a slowing car), the car at its
-- edge (VEH.narrowHug); kept for that car; nil when it fits or no stop fits
-- (10.3's narrowMeet then), or once a committed manoeuvre owns that car
-- (VEH.recOwns: the evader passes it standing in the way, 0.4.2 9b B2). A stop once made stays while its car is
-- oncoming or stopped and not passed, also through lanemode's hold (no
-- meet: the slowed car's laneSight no longer reaches it), and the one
-- before the narrow stretch is found again on every path (its s is the path's).
-- The room needed beside a car holding its lane takes style.narrowSpare
-- (VEH.meetSpare). The stop keeps at least minGap + MEET_STOP_PAD to the
-- oncoming car's front at the decision (VEH.meetStopAhead, VEH.meetStopMax:
-- never nose to nose, 0.4.3 L2), the car pulled to its outer bound (the
-- "hug" lane, VEH.narrowHug); it ends as soon as the car's rear is past the
-- own front (VEH.meetPassed, 0.4.3 L1: not when the meet record drops),
-- and no new one is made for that car while its meeting lives
-- (st.narrowPassId). Over an accepted shoulder strip one test makes and
-- releases it (VEH.stripGives, 0.4.4 P1h: the strip's line driven and no
-- blocked sample counted); a "strip" release marks the meeting
-- (st.narrowStripMark: same car, same strip) and a new stop for it needs
-- the room short for STRIP_HYST (P1j: unless that wait loses the stop
-- before the narrow stretch), a release the strip's room (or, on that
-- meeting, the room fitting) as long or a stop that old. A held stop's
-- search reaches as far as its making's (ns.reachOdo, P1j).
function VEH.narrowStop(pr, v)
  local stopS = VEH.narrowStopFor(pr, v)
  -- (Codex third review, P1j) laneMeetPick's switch from a stopped car
  -- (st.laneLead) to a moving one behind it never moves the stop held for
  -- the stopped car past that stop (A's 25 m stop became B's 36.3 m one):
  -- while the stopped car is still the lead and held for (NARROW_HOLD, not
  -- passed), its stop stays, the nearer stop wins (st.narrowCap)
  local cap = st.narrowCap
  if cap and (st.narrowWhy == "owned" or st.laneMode ~= "lane") then st.narrowCap, cap = nil, nil end
  -- (Codex review B, P1k item 4) the cap and the stop it restored (ns.capped)
  -- end once the stopped car needs no stop (VEH.narrowCapFree: gone, passed,
  -- or its own room fitting for STRIP_HYST): B's shoulder opening kept A's
  -- 25 m stop 100 rounds, and B leaving dropped the cap but not the stop
  local ns = st.narrowStop
  local held = cap and cap.stop or (ns and ns.capped and ns) or nil
  if held then
    local why = VEH.narrowCapFree(pr, held)
    if why then
      st.narrowCap, cap = nil, nil
      if st.narrowStop == held then st.narrowStop, st.narrowWhy, stopS = nil, why, nil end
    end
  end
  if cap then
    local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[cap.id]
    local lead = st.laneLead
    if not (lead and lead.id == cap.id and tr and VEH.NARROW_HOLD[tr.class]) or VEH.meetPassed(tr, pr) then
      st.narrowCap = nil
    else
      local capS = pr.s + (cap.odo - (st.odo or 0))
      if stopS == nil or capS < stopS then
        cap.stop.s, cap.stop.capped = capS, true
        st.narrowStop, st.narrowWhy = cap.stop, nil
        return capS
      end
    end
  end
  return stopS
end

-- (69b) Whether a narrow stop keeps waiting for the car of track tr: its
-- class is held (NARROW_HOLD), or it turned "parked" (5 s standing,
-- traffic.PARK_STILL_S) while it faces us (cosPsi under BO.FACING_COS) and
-- stands within NARROW_PARK_REACH ahead, not passed: the standoff of a
-- narrow road must not vanish with the class (the stop "gone" gave the
-- evader the car, which rejected the wall's base, and no back-off).
function VEH.narrowHolds(tr)
  if not tr then return false end
  if VEH.NARROW_HOLD[tr.class] then return true end
  return tr.class == "parked" and num(tr.cosPsi) and tr.cosPsi < VEH.BO.FACING_COS
    and num(tr.ds) and tr.ds > 0 and tr.ds < VEH.NARROW_PARK_REACH
end

-- (P1k item 4) Whether the stopped car of a narrow stop the pick's cap held
-- (st.narrowCap's stop, or the stop it restored) needs that stop no longer:
-- its why ("gone": no track of a held class; "passed"; "fits": the room
-- beside it - narrowSpan from a meeting at its place, ds ahead, at least as
-- far as the stop's making reached - fitting the car + 2 meetSpare, or the
-- accepted strip giving it, for STRIP_HYST), else nil (also while its place
-- is unknown: kept as before). own (narrowKeep: its car not the live
-- meeting): the room on its own samples (narrowSpan's own: another car's
-- accepted strip neither narrows the samples read nor widens them).
function VEH.narrowCapFree(pr, ns, own)
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[ns.id]
  if not VEH.narrowHolds(tr) then return "gone" end
  if VEH.meetPassed(tr, pr) then return "passed" end
  local d = st.dims
  if not (d and st.path and st.path.pts and num(tr.ds)) then return nil end
  local mA = {id = ns.id, s = pr.s + tr.ds, gap = tr.ds, vO = 0, len = tr.len}
  local reach = num(ns.reachOdo) and pr.s + (ns.reachOdo - (st.odo or 0)) or nil
  local first, room, _, blk = VEH.narrowSpan(pr, mA, d, tr, false, nil, reach, own, true)
  local need = VEH.meetNeed(d, VEH.meetSpare(tr), VEH.meetExploreLog(ns.id, ns.gen))
  if first and room < need and not VEH.stripGives(ns.id, blk) then
    ns.capFreeT = nil
    return nil
  end
  ns.capFreeT = ns.capFreeT or st.t
  return st.t - ns.capFreeT >= VEH.STRIP_HYST - 1e-9 and "fits" or nil
end

-- (0.4.6) A held narrow stop ns while the live meeting is another oncoming
-- car (narrowStopFor): the other car's stop decided as without ns, ns on
-- its own car as when lanemode holds it (VEH.narrowAway: not live); the
-- nearer stop wins and is kept (st.narrowStop), the other one dropped
-- (ns released "nearer" when the other's wins; a stop of the other car
-- that loses is never made). Returns the stop's s or nil. (Codex 0.4.6
-- review A2) ns first takes its own car's release checks whichever car is
-- live (VEH.narrowCapFree: gone, passed, or its room fitting for
-- STRIP_HYST): the line giving both cars room kept A's stop while B was
-- live; released, the other car's stop is decided as without ns. (Codex
-- 0.4.6 re-check A2') ns's room on its own car's samples (narrowCapFree's
-- own): B's accepted strip read B's widened samples alone, A's short room
-- fitted and A's stop was released after STRIP_HYST, made again as soon
-- as A was live.
function VEH.narrowKeep(pr, v, ns)
  local why = VEH.narrowCapFree(pr, ns, true)
  if why then
    st.narrowStop = nil
    local s = VEH.narrowStopFor(pr, v)
    st.narrowWhy = why
    return s
  end
  VEH.narrowBusy = true
  st.narrowStop = nil
  local okA, sNew = pcall(VEH.narrowStopFor, pr, v)
  local new = st.narrowStop
  st.narrowStop, VEH.narrowAway = ns, true
  local okB, sHeld = false, nil
  if okA then okB, sHeld = pcall(VEH.narrowStopFor, pr, v) end
  local held = st.narrowStop
  VEH.narrowBusy, VEH.narrowAway = nil, nil
  if not okA then error(sNew, 0) end
  if not okB then error(sHeld, 0) end
  if new and num(sNew) and not (held and num(sHeld) and sHeld <= sNew) then
    st.narrowStop = new
    if held then st.narrowWhy = "nearer" end
    return sNew
  end
  st.narrowStop = held
  return held and sHeld or nil
end

-- (0.4.6) The own side's bound terms at the narrow sample that limits a
-- made stop's room (narrowSpan's at = {p, open}) for the made event:
-- rs the sample's s ahead of the rear axle, rb its own bound (car centre),
-- he the narrowed half-width, tk the tracking allowance, ex the extra
-- margin taken off there (the run's mixed-contact extra, the search's),
-- cp the edge probe's cap (nil: accepted or none), zo the meeting zone
-- open, bk the sample blocked, ea the envelope's add over the oncoming
-- car's body (near vs its tracked side), rcl the road's surface class, fl
-- the own bound at the CENTRE floor (0.4.7).
function VEH.narrowTerms(pr, at, near, tr)
  local p = at and at.p
  if not p then return nil end
  local rhd = st.rhd == true
  local function r2(x) return num(x) and round2(x) or nil end
  local o = {rs = r2(p.s - pr.s), rb = r2(rhd and (num(p.blo) and -p.blo or nil) or (not rhd and p.bhi or nil)), he = r2(p.bhe), tk = r2(p.btk),
    ex = r2(rhd and p.bexL or p.bexR), cp = r2(rhd and p.bcpL or p.bcpR), zo = at.open, bk = p.blocked == true or nil}
  if tr and num(tr.d) and num(near) then
    local w = (num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID) / 2
    o.ea = r2(rhd and (tr.d - w) - near or near - (tr.d + w))
  end
  o.rcl = st.edgeRun and st.edgeRun.roadCls or nil
  -- (0.4.7) fl: the own bound at line.CENTRE's floor (the room's own side
  -- pinched to the centre: an allowance or margin larger than the road)
  o.fl = num(o.rb) and o.rb <= LN.CENTRE + 0.01 or nil
  return o
end

VEH.NARROW_STOP_TOL = 0.1 -- m of shortfall allowed before making a new stop
-- (q78) The slow band: a narrow meeting whose margins' room falls up to
-- NARROW_SLOW_TOL short of the slow need (2 hw + 2 style.narrowSpare) is
-- driven past at style.narrowSlowV, the car at its edge (st.narrowSlow), not
-- stopped for, as long as the oncoming body physically fits beside the own
-- one (VEH.narrowSlowFits). A held stop's release into the slow pass needs
-- the room within NARROW_SLOW_REL of the need for NARROW_SLOW_HOLD s.
VEH.NARROW_SLOW_TOL = 0.4  -- m: the room's shortfall (from the slow need) the slow pass takes
VEH.NARROW_SLOW_REL = 0.3  -- m: a held stop is released into the slow pass at this shortfall or less
VEH.NARROW_SLOW_HOLD = 0.5 -- s: the release's room held that long
VEH.NARROW_SLOW_V = 8      -- m/s: narrowSlowV without a style value
-- m: the body gap the slow pass needs beside the oncoming car on the hard
-- bound: more than a standoff's SQUEEZE_HARD_GAP, since the car moves and its
-- hug sits short of the road's edge (~0.25 m at hw 2.3); 0.25 m of spare
-- ended in contact (test_vown_parked, narrow road)
VEH.NARROW_SLOW_GAP = 0.3

function VEH.narrowSlowV()
  local v = VEH.style().narrowSlowV
  return num(v) and v or VEH.NARROW_SLOW_V
end

function VEH.meetNeed(d, spare, explore)
  local body = 2 * d.halfWidth
  local need = body + 2 * spare
  return explore and max(body, need - explore.m) or need
end

-- (q109) Data mode's view of what the undrawn rules do at room: "stop" (a narrow stop: the room short of
-- the need, no slow pass, no strip giving it), "slow" (the slow pass band: its cap is kept under a draw)
-- or nil (neither). held: a stop is held (its release has no stop tolerance and the slow release's own).
function VEH.meetRuleBand(pr, d, tr, m, room, blk, held)
  if room >= VEH.meetNeed(d, VEH.meetSpare(tr)) - (held and 0 or VEH.NARROW_STOP_TOL) then return nil end
  local tol = held and VEH.NARROW_SLOW_REL or VEH.NARROW_SLOW_TOL
  if room >= VEH.narrowSlowNeed(d) - tol and VEH.narrowSlowFits(pr, d, tr) then return "slow" end
  return not VEH.stripGives(m.id, blk) and "stop" or nil
end

-- The room the slow pass needs by the margins: the car + 2 style.narrowSpare
-- (always: the non-holding car's extra risk is in its envelope already).
function VEH.narrowSlowNeed(d)
  local spare = VEH.style().narrowSpare
  return VEH.meetNeed(d, num(spare) and spare or VEH.NARROW_SPARE)
end

-- Whether the oncoming car of track tr physically fits beside the own car:
-- the road's edge to its near side at t = 0 (VEH.squeezeHardRoom, no
-- margins) at least the car + NARROW_SLOW_GAP.
function VEH.narrowSlowFits(pr, d, tr)
  if not tr then return false end
  local r = VEH.squeezeHardRoom(pr, d, tr)
  return r ~= nil and r >= 2 * d.halfWidth + VEH.NARROW_SLOW_GAP
end

-- The slow pass's state for narrowStopFor: st.narrowSlow = {id, gen} lives
-- until its car is passed, gone or a new generation, the lane mode left, or
-- its body no longer physically fits (then a stop is decided anew). m: the
-- live meeting, tracks, pr, d as there.
function VEH.narrowSlowKeep(pr, d, tracks)
  local sl = st.narrowSlow
  if not sl then return nil end
  local tr = tracks and tracks[sl.id]
  if not (tr and sl.gen == VEH.trackGen(sl.id) and d and st.laneMode == "lane" and not st.man)
    or VEH.meetPassed(tr, pr, true) or not VEH.narrowSlowFits(pr, d, tr) then
    -- (passed: no new decision for the car while its meeting lives, as a stop's)
    if tr and d and VEH.meetPassed(tr, pr, true) then st.narrowPassId = sl.id end
    st.narrowSlow, sl = nil, nil
  end
  -- the car stands (a standoff): the standing car's squeeze decides, as for a held stop
  -- (VEH.narrowStill); a room that does not fit it ends the slow pass, a stop is made as before
  if sl and VEH.narrowStill(pr, d, sl) then
    st.narrowSlow, sl = nil, nil
  elseif sl and sl.blocker then
    st.narrowNoSlow, st.narrowSlow, sl = {id = sl.id, gen = sl.gen}, nil, nil
  end
  return sl
end

-- Starts the slow pass for the meeting m (log: narrow_stop phase "slow").
function VEH.narrowSlowStart(m, room, need, near)
  st.narrowSlow = {id = m.id, gen = m.gen or VEH.trackGen(m.id), t0 = st.t}
  st.narrowNote = {phase = "slow", id = m.id, room = room, need = need, near = near}
end
-- The narrow stop itself (VEH.narrowStop without the pick's cap).
function VEH.narrowStopFor(pr, v)
  local m, d, ns = st.laneMeet, st.dims, st.narrowStop
  st.narrowOwnV = v
  local rec = st.ev and st.ev.rec
  local tracks = st.traffic and st.traffic.tracks
  -- (Codex review of a5f4203, 1) a meeting picked before its car respawned
  -- under the same id (leadStep runs before laneStep) is another car's: no
  -- stop from it, and a stop carries its meeting's generation
  if m and m.gen ~= nil and m.gen ~= VEH.trackGen(m.id) then m = nil end
  -- (q78) a squeeze past a car that has stood lives on while that car is not passed, even when
  -- the live meeting moves to a car queued behind it (the pick switch dropped the squeeze and
  -- decided a stop anew for the standing car's own meeting): its pass mark stays with it
  local sq = st.narrowSqueeze
  local sqKeep = false
  if sq and d then
    local str = tracks and tracks[sq.id]
    sqKeep = str ~= nil and num(str.stillFor) and str.stillFor > 0 and (sq.gen == nil or sq.gen == VEH.trackGen(sq.id))
      and not VEH.meetPassed(str, pr, true)
  end
  if st.narrowPassId and not (m and m.id == st.narrowPassId) and not (sqKeep and st.narrowPassId == sq.id) then
    st.narrowPassId = nil
  end
  -- (0.4.4 P1h) a strip release's mark lives for its car's meeting on the
  -- same accepted strip (a new probe result is decided anew)
  local sm = st.narrowStripMark
  if sm and not (m and m.id == sm.id and (st.meetLane and st.meetLane.strip or nil) == sm.strip) then
    st.narrowStripMark, sm = nil, nil
  end
  st.narrowPred = nil
  -- (0.4.3 5e) a squeeze lives for its car's meeting or stop until passed
  if sq and (not ((m and m.id == sq.id) or (ns and ns.id == sq.id) or sqKeep)
    or (d and VEH.meetPassed(tracks and tracks[sq.id], pr, true))) then
    st.narrowSqueeze, sq = nil, nil
  end
  if sq and sq.still then
    -- the standing car squeezed past drives again: decided anew, the
    -- still-derived squeeze gone with its squeezeV cap (Codex 5e/5f #9)
    local tr = tracks and tracks[sq.id]
    if not (tr and num(tr.stillFor) and tr.stillFor > 0) then
      if st.narrowPassId == sq.id then st.narrowPassId = nil end
      st.narrowSqueeze, sq = nil, nil
    end
  end
  if ns and d and VEH.meetPassed(tracks and tracks[ns.id], pr) then
    st.narrowPassId, st.narrowStop, ns, st.narrowWhy = ns.id, nil, nil, "passed"
  end
  -- (q86) Maintain the slow pass even when another car needs a stop.
  local sl = VEH.narrowSlowKeep(pr, d, tracks)
  if not ns and m and m.id == st.narrowPassId then return nil end
  -- (no new stop on a path built before the meeting zone opened)
  if not ns and VEH.zonePending() then return nil end
  local id = ns and ns.id or (m and m.id)
  -- a committed manoeuvre round that car (a blocker standing in the way,
  -- fearless/parked, 0.4.2 9b plan 4.3) drives past it: no stop for it
  if not (st.laneMode == "lane" and d and st.path and not st.man) or (rec and VEH.recOwns(rec, id)) then
    st.narrowStop, st.narrowWhy = nil, "owned"
    return nil
  end
  local live = m and m.narrow and m.class == "oncoming" and not VEH.narrowAway
  if ns and not (live and m.id == ns.id) then
    local tr = tracks and tracks[ns.id]
    local lead = st.laneLead
    local capped = false
    if live and lead and lead.id == ns.id and tr and VEH.NARROW_HOLD[tr.class] and num(ns.s) then
      -- (P1j) the pick moved the meeting off the stopped car: its stop is the cap
      st.narrowCap = {id = ns.id, odo = (st.odo or 0) + (ns.s - pr.s), stop = ns}
      capped = true
    end
    -- (0.4.6) the live meeting moved to another oncoming car while the held
    -- stop's car is still oncoming and not passed (the pick alternating
    -- between two cars every observation made and released a stop at
    -- 10 Hz): the held stop stays, the nearer of it and the other car's wins
    if live and not capped and not VEH.narrowBusy and tr and tr.class == "oncoming" then
      return VEH.narrowKeep(pr, v, ns)
    end
    if live or not VEH.narrowHolds(tr) then ns, st.narrowWhy = nil, "gone" end
  end
  if not ns and (not live or (sl and m.id == sl.id)) then
    st.narrowStop = nil
    return nil
  end
  if ns and VEH.narrowStill(pr, d, ns) then return nil end
  local explore
  if live and m.id == id then explore = VEH.meetExplore(id, m.gen or VEH.trackGen(id))
  else explore = VEH.meetExploreLog(id, ns and ns.gen) end
  local need = VEH.meetNeed(d, VEH.meetSpare(tracks and tracks[id]), explore)
  -- (q109) the slow pass band is the rule's also under a draw (its cap is kept, VEH.meetRuleBand)
  local slowNeed = VEH.narrowSlowNeed(d)
  if ns and live then
    -- the room again on every path: a stop decided while the meeting lay
    -- where the edges were not yet probed (the bounds at CENTRE: blocked)
    -- is given up once the probed bounds leave the room (0.4.2 9b A'1)
    -- (Codex third review, P1j) the search reaches at least as far as the
    -- making's did (ns.reachOdo): standing, the meeting's s falls to the
    -- own car and a blocked sample that made the stop must not drop out
    local reach = num(ns.reachOdo) and pr.s + (ns.reachOdo - (st.odo or 0)) or nil
    local _, room, _, blk = VEH.narrowSpan(pr, m, d, tracks and tracks[ns.id], false, nil, reach, nil, true)
    st.narrowPred = {strip = VEH.stripDriven(ns.id), blk = blk}
    -- (0.4.3 5e item 3: a stop made while the room was not known, e.g. on
    -- the samples a strip's probe blocks, ends once the strip's line gives
    -- the room, VEH.stripGives: the making's own test; 0.4.4 P1h) once the
    -- stop or the strip's state is STRIP_HYST old, marked for the meeting.
    -- (P1j) on an accepted strip's meeting a "fits" release takes the same
    -- STRIP_HYST (elsewhere it is at once, as before). (Codex review B, P1k
    -- item 7) a stop made for a blocked room (ns.blk > 0) as "strip" too:
    -- released once the room fits STRIP_HYST or the stop is that old, and
    -- the release marks the meeting (st.narrowStripMark, its strip or none):
    -- one fitting round between blocks released it and the next block made
    -- it again at once
    local fits = room >= need
    if st.explore then
      VEH.meetRuleNote(m.id, m.gen or VEH.trackGen(m.id), "band",
        VEH.meetRuleBand(pr, d, tracks and tracks[ns.id], m, room, blk, true) or false)
    end
    -- (q78) a held stop's room within NARROW_SLOW_REL of the slow need for
    -- NARROW_SLOW_HOLD s with the body physically fitting: released into the
    -- slow pass (the hysteresis below the made stop's NARROW_SLOW_TOL)
    if not sl and not fits and room >= slowNeed - VEH.NARROW_SLOW_REL
      and VEH.narrowSlowFits(pr, d, tracks and tracks[ns.id]) then
      ns.slowT = ns.slowT or st.t
      if st.t - ns.slowT >= VEH.NARROW_SLOW_HOLD - 1e-9 then
        st.narrowStop, st.narrowWhy = nil, "slow"
        VEH.narrowSlowStart(m, room, slowNeed, nil)
        return nil
      end
    else
      ns.slowT = nil
    end
    if fits or VEH.stripGives(ns.id, blk) then
      ns.giveT = ns.giveT or st.t
      local ml = st.meetLane
      local stripMeet = ml ~= nil and ml.id == ns.id and ml.strip ~= nil
      local blkMade = num(ns.blk) and ns.blk > 0
      if (fits and not stripMeet and not blkMade) or st.t - ns.giveT >= VEH.STRIP_HYST - 1e-9
        or st.t - (ns.t0 or st.t) >= VEH.STRIP_HYST then
        if fits then
          if blkMade then st.narrowStripMark = {id = ns.id, strip = ml and ml.strip or nil, t = st.t} end
          st.narrowStop, st.narrowWhy = nil, "fits"
        else
          st.narrowStripMark = {id = ns.id, strip = st.meetLane.strip, t = st.t}
          st.narrowStop, st.narrowWhy = nil, "strip"
        end
        return nil
      end
    else
      -- (the held stop's narrowCapFree clock too: a short room seen live
      -- restarts it)
      ns.giveT, ns.capFreeT = nil, nil
    end
  end
  if ns and ns.odo then
    -- the stop before the meeting: where it was put on the odometer, pulled
    -- in (never out) as the meeting comes closer than planned
    if live then
      ns.odo = min(ns.odo, (st.odo or 0) + max(VEH.meetStopAhead(m, v), v * v / (2 * stopCap())))
    end
    ns.s = pr.s + (ns.odo - (st.odo or 0))
    return ns.s
  end
  local first, room, near, blk, at = VEH.narrowSpan(pr, live and m, d, tracks and tracks[ns and ns.id or m.id], ns ~= nil,
    nil, nil, nil, true)
  local stopS = first and first - VEH.style().minGap - d.front
  if ns then
    -- the stop made: until the car is in the narrow stretch
    if not stopS or stopS < pr.s - d.rear then
      st.narrowStop, st.narrowWhy = nil, "in_narrow"
      return nil
    end
    if ns.maxOdo then stopS = min(stopS, pr.s + (ns.maxOdo - (st.odo or 0))) end
    ns.s = stopS
    return stopS
  end
  st.narrowStop = nil
  local gen = m and (m.gen or VEH.trackGen(m.id))
  if not first then
    if st.explore and live then VEH.meetRuleNote(m.id, gen, "band", false) end
    return nil
  end
  -- (P1k item 7: the mark's re-make needs the room short STRIP_HYST on end)
  local stopNeed = need - VEH.NARROW_STOP_TOL
  if explore then stopNeed = max(2 * d.halfWidth, stopNeed) end
  -- (q109) data mode: what the undrawn rule would do here (stop, the slow pass, or nothing), for the log;
  -- a drawn act that stops no more keeps the slow pass the rule would have started
  local band = st.explore and live and VEH.meetRuleBand(pr, d, tracks and tracks[m.id], m, room, blk, false) or nil
  if st.explore and live then VEH.meetRuleNote(m.id, gen, "band", band or false) end
  if room >= stopNeed then
    if explore and band == "slow" and not sl and not (st.narrowNoSlow and st.narrowNoSlow.id == m.id) then
      VEH.narrowSlowStart(m, room, slowNeed, near)
    end
    if sm then sm.badT = nil end
    return nil
  end
  -- (q78) the slow band: the margins' room short by at most NARROW_SLOW_TOL
  -- of the slow need and the body physically fitting: no stop, driven past
  -- slowly at the car's edge (st.narrowSlow)
  local nn = st.narrowNoSlow
  if nn and nn.id == m.id and nn.gen == (m.gen or VEH.trackGen(m.id)) then
    slowNeed = math.huge
  elseif nn then
    st.narrowNoSlow = nil
  end
  if live and room >= slowNeed - VEH.NARROW_SLOW_TOL
    and VEH.narrowSlowFits(pr, d, tracks and tracks[m.id]) then
    if sm then sm.badT = nil end
    -- (q86) a car queued behind the one passed slowly that fits too: no stop, its slow pass starts once the first is passed
    if not sl then VEH.narrowSlowStart(m, room, slowNeed, near) end
    return nil
  end
  -- (0.4.4 P1h) the accepted strip's line gives the room: no stop (the
  -- release's test); after a strip release for this meeting a new stop
  -- needs the room short on it (a blocked sample) for STRIP_HYST
  local gives = VEH.stripGives(m.id, blk)
  st.narrowPred = {strip = VEH.stripDriven(m.id), blk = blk}
  if gives then
    if sm then sm.badT = nil end
    return nil
  end
  local cap = stopCap()
  local maxS = VEH.meetStopMax(m, pr)
  stopS = min(stopS, maxS)
  if sm then
    -- (Codex third review, P1j) the wait never costs the timely stop: the
    -- 22 m/s car re-blocked 36 m before its stop point waited, and 0.5 s on
    -- neither stop fitted. The re-make waits only while the stop before the
    -- narrow stretch still fits after the wait's rest at v.
    sm.badT = sm.badT or st.t
    local rest = VEH.STRIP_HYST - (st.t - sm.badT)
    if rest > 0 and v * v <= 2 * cap * (stopS - pr.s - v * rest) then return nil end
  end
  local made = {id = m.id, gen = m.gen or VEH.trackGen(m.id), explore = explore, room = room, need = need, near = near, t0 = st.t,
    strip = st.narrowPred.strip, blk = blk,
    reachOdo = (st.odo or 0) + (m.s + VEH.LM.NARROW_REACH - pr.s), terms = VEH.narrowTerms(pr, at, near, tracks and tracks[m.id])}
  if stopS >= pr.s and v * v <= 2 * cap * (stopS - pr.s) then
    made.s, made.maxOdo = stopS, (st.odo or 0) + (maxS - pr.s)
    st.narrowStop = made
    return stopS
  end
  -- too late for the narrow stretch, or in it: before the meeting
  local ahead = VEH.meetStopAhead(m, v)
  if v * v > 2 * cap * ahead then return nil end
  made.s, made.odo = pr.s + ahead, (st.odo or 0) + ahead
  st.narrowStop = made
  return pr.s + ahead
end

-- Whether the accepted shoulder strip of the car id is driven (st.meetLane
-- ok with a strip, the driving path widened onto it: path.meetWide, 0.4.2
-- 9b B3): that meeting needs no stop (a stop held for it ends, 0.4.3 5e
-- item 3; a line leaving the strip is the road build's, whose blocked
-- samples keep the stop).
function VEH.stripDriven(id)
  local ml = st.meetLane
  return ml ~= nil and ml.id == id and ml.state == "ok" and ml.strip ~= nil and st.path ~= nil
    and st.path.meetWide == true
end

-- Whether the accepted strip of the car id gives the room at its meeting
-- (0.4.4 P1h): its line driven (VEH.stripDriven) and none of the samples
-- narrowSpan counts blocked (blk: their number). One test for making and
-- releasing the narrow stop: a blocked sample on an accepted strip's line
-- is no strip's (meet.check passes a line only where every sample needing
-- the shoulder was widened onto it; meet.widen blocks the road-closed ones,
-- e.g. edges not yet probed, on the road's own bound), so its corridor
-- lacks the room beside the oncoming car and the stop stays.
function VEH.stripGives(id, blk)
  return VEH.stripDriven(id) and (blk or 0) == 0
end

-- A narrow stop ns held for a car standing still (0.4.3 5e item 4, case B:
-- 8.5 s standing for an oncoming car that stood too, a mutual yield): once
-- its track's stillFor reaches style.stuckWait the stop is no meeting's.
-- When the room beside it at t = 0 (VEH.squeezeRoom) fits the car + 2
-- style.squeezeGap, the stop is released and the car squeezes past at
-- squeezeV (st.narrowSqueeze still: laneCapsStep's cap range around it, no
-- new stop for it while it stands, st.narrowPassId); else the stop is kept
-- as one for a standing car in the way for fearless/parked's blocker
-- ("other", BLOCK_STILL_S) and the evader, which own it once they commit
-- (VEH.recOwns). The room is read again every step (Codex 5e/5f #7: a
-- refused release is no lock, it goes as soon as the room fits); ns.blocker
-- is the log's and the state's flag only (the "blocker" note once per stop).
-- true when released.
-- (0.4.10 39c review 3) How long (s) the car of track tr has really stood:
-- its stillFor (fearless/traffic: under STILL_V 0.3 m/s, a car pulling away
-- slowly keeps growing it), but only while its speed stays under
-- STANDOFF_V and its place within STANDOFF_MOVE of where it stood
-- (st.stillRef per track and generation, restarted on a move; a first
-- sight trusts stillFor's history). Without a place: stillFor alone.
VEH.STANDOFF_V = 0.1    -- m/s: a car slower stands for the squeeze -- learnable (L2b)
VEH.STANDOFF_MOVE = 0.2 -- m: a standing car moved farther stood no more -- learnable (L2b)
function VEH.stoodFor(tr)
  if not tr then return 0 end
  local still = num(tr.stillFor) and tr.stillFor or 0
  -- (Codex re-review 5: the speed check without a place too)
  local moving = num(tr.speed) and tr.speed >= VEH.STANDOFF_V
  if tr.id == nil then return moving and 0 or still end
  st.stillRef = st.stillRef or {}
  local ref = st.stillRef[tr.id]
  if still <= 0 then
    st.stillRef[tr.id] = nil
    return 0
  end
  local pos = num(tr.x) and num(tr.y)
  if not (ref and ref.gen == tr.gen and ref.still <= still + 1e-9) then
    ref = {gen = tr.gen, x = pos and tr.x or nil, y = pos and tr.y or nil, t0 = moving and st.t or st.t - still}
    st.stillRef[tr.id] = ref
  elseif moving or (pos and ref.x and sqrt((tr.x - ref.x) ^ 2 + (tr.y - ref.y) ^ 2) > VEH.STANDOFF_MOVE) then
    ref.x, ref.y, ref.t0 = pos and tr.x or nil, pos and tr.y or nil, st.t
  elseif pos and not ref.x then
    ref.x, ref.y = tr.x, tr.y
  end
  ref.still = still
  return min(still, st.t - ref.t0)
end

-- (0.4.10 39c) Whether the car of track id and generation gen is a narrow
-- meeting's counterpart now: the live meeting (st.laneMeet) or a narrow
-- stop, squeeze or meeting cap still held for it, each matched on (id, gen)
-- (the generation stamped when that state was made: a respawn under the
-- same id is another car). Not the meet_sample's open record (Codex
-- re-review of 327028d, 1 and 2): it stays open ~3 s after the meeting
-- moved to another car, and kept the release alive for the old car, or
-- gave it to a respawn under its id.
function VEH.guardCounterpart(id, gen)
  if id == nil then return false end
  local function is(x) return x ~= nil and x.id == id and x.gen == gen end
  -- (Codex review of a5f4203, 2) the meeting only while laneStep keeps it
  -- current: during an evasion or a manoeuvre (laneStep's own early return)
  -- st.laneMeet is not refreshed, and an old meeting would release its
  -- car's conflict on the evasion's line
  local rec = active()
  local live = not (st.man or rec and not VEH.evLaneBack(rec))
  return (live and is(st.laneMeet)) or is(st.narrowStop) or is(st.narrowSqueeze) or is(st.meetCap)
end

-- The generation of track id (nil without the track or its gen).
function VEH.trackGen(id)
  local tr = id ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  return tr and tr.gen or nil
end

-- (q109) The meeting draw's share (of all meetings, not e.p) and its act's narrow need cut (m, large: the
-- need falls to the bodies' width, VEH.meetNeed): "rule" (false) 1/3, "slow" 1/3, "go" 1/3.
VEH.MEET_ACT_P = 2 / 3
VEH.MEET_ACT_M = 10

-- (q131 C1) The option knobs the code can apply, in the order the draw picks among them (side: the flip; k: the soft
-- sight boldness 0.8 / 0.6 off today's path), and the open set a learned file without `open` stands for. The
-- knobs reserveTail, gapS and runT wait for their plumbing (package C2).
VEH.OPT_SUPPORTED = {"side", "k"}
VEH.OPT_OPEN_DEFAULT = {"side", "k"}
VEH.OPT_K = {0.8, 0.6}

-- The effective open set: the learned file's `open` cut to the supported knobs (in the supported order), the default
-- without a file `open`. An open set with no supported knob is empty: no option draws.
function VEH.optOpen()
  local open = VEH.passnetState().open
  if type(open) ~= "table" then return VEH.OPT_OPEN_DEFAULT end
  local out = {}
  for _, knob in ipairs(VEH.OPT_SUPPORTED) do
    for _, o in ipairs(open) do
      if o == knob then
        out[#out + 1] = knob
        break
      end
    end
  end
  return out
end

function VEH.exploreDraw(pass)
  local e = st.explore
  local u = e.rng()
  if not pass then
    if u >= VEH.MEET_ACT_P then return false, u end
    local half = VEH.MEET_ACT_P / 2
    return {u = u, act = u < half and "slow" or "go", p = half, m = VEH.MEET_ACT_M}, u
  end
  if u >= e.p then return false, u end
  local open = VEH.optOpen()
  if #open == 0 then return false, u end
  -- (q131 C1) the second draw picks the knob uniformly and, from its remainder, the knob's non-default value
  local draw = e.rng()
  local i = min(#open, 1 + math.floor(draw * #open))
  local r = draw * #open - (i - 1)
  local knob = open[i]
  if knob == "k" then
    local ks = e.optK or VEH.OPT_K
    local nk = #ks
    return {u = u, knob = knob, k = ks[min(nk, 1 + math.floor(r * nk))], p = e.p / #open / nk}
  end
  return {u = u, knob = knob, flip = true, p = e.p / #open}
end

function VEH.passExplore(id)
  local e = st.explore
  if not e then return nil end
  local gen = VEH.trackGen(id)
  if not (e.pass and e.pass.id == id and e.pass.gen == gen) then
    local policy, u = VEH.exploreDraw(true)
    e.pass = {id = id, gen = gen, policy = policy, u = u} -- (u: no experiment, VEH.pmRule)
  end
  return e.pass.policy
end

-- (q109) A separate draw after passExplore, held for this lead's generation across plans and retries.
-- (q151) Drawn lazily among the lengths that fit (fit), in the first plan round of the generation with more than one:
-- explore with PASS_FLEX_P, the wanted length uniform over fit (p = PASS_FLEX_P / #fit), else no want (p = 1 - P).
-- No fit to choose from (one length) and no draw held: nil, the plan's row says void "no_fit".
VEH.PASS_FLEX_P = 1 / 2
VEH.PASS_FLEX = {10, 35, 60}
function VEH.passFlexDraw(id, fit)
  local e, gen = st.explore, VEH.trackGen(id)
  local draw = e.passFlex[id]
  if (not draw or draw.gen ~= gen) and #fit > 1 then
    local n = #fit
    local u, p = e.rng(), VEH.PASS_FLEX_P
    local want
    if u < p then
      p = p / n
      want = fit[min(n, 1 + math.floor(u / p))]
    else
      p = 1 - p
    end
    draw = {gen = gen, want = want, p = p}
    e.passFlex[id] = draw
  end
  if draw and draw.gen == gen then return draw end
  return nil
end

function VEH.meetExplore(id, gen)
  local e = st.explore
  if not (e and id ~= nil) then return nil end
  local record = e.meetings[id]
  if not record or record.gen ~= gen then
    record = {gen = gen, policy = VEH.exploreDraw(false)}
    e.meetings[id] = record
  end
  return record.policy
end

-- (q109) The rule's own act at a meeting (what the rules would do without the draw): the laneCapsStep's
-- graded cap -> "slow", a narrow stop band (VEH.meetRuleBand) -> "stop" or "slow", else "go". Noted
-- by laneCapsStep ("graded") and narrowStopFor ("band", with its time: stale after RULE_FRESH_S).
VEH.RULE_FRESH_S = 0.5
VEH.RULE_RANK = {go = 1, slow = 2, stop = 3}
function VEH.meetRuleNote(id, gen, key, value)
  local e = st.explore
  local record = e and id ~= nil and e.meetings[id]
  if not (record and record.gen == gen) then return end
  record[key] = value
  if key == "band" then record.bandT = st.t end
end

-- The momentary rule act of meeting id (nil outside data mode or without a drawn meeting).
function VEH.meetRule(id, gen)
  local e = st.explore
  local record = e and id ~= nil and e.meetings[id]
  if not (record and record.gen == gen) then return nil end
  local band = record.band and record.bandT and st.t - record.bandT <= VEH.RULE_FRESH_S and record.band or nil
  if band == "stop" then return "stop" end
  return (band == "slow" or record.graded) and "slow" or "go"
end

function VEH.meetExploreLog(id, gen)
  local e = st.explore
  if not e then return nil end
  local record = e.meetings[id]
  return record and record.gen == gen and record.policy or false
end

-- (0.4.10 39c, Codex re-review of 7f22b00) Whether the guard's conflict car
-- id (pr: the own projection) is let go as a narrow meeting's standing
-- counterpart. All of: no pass of the own (a pass's car out in the
-- oncoming lane keeps the guard and its own stand / escape flow); a fresh
-- picture (VEH.picOk and the track's fix within RS.PIC_AGE: a read
-- drop-out's stale place is no stand, review 4); the narrow meeting's
-- counterpart (VEH.guardCounterpart) on a road narrow there by the meeting
-- code's own test (lanemode narrowAt at the car's s: a wide road's car
-- standing at a junction keeps the guard, review 1); facing us
-- (BO.FACING_COS) with its centre in its own half of the road (tr.d on the
-- oncoming side: a car standing in the own lane keeps the guard); really
-- standing GUARD_STAND_S (VEH.stoodFor); and the own car standing
-- GUARD_STAND_S too (its traffic wait, VEH.waitStep, or st.boStand), unless
-- already let go (the latch st.guardStand for this id and track generation:
-- the own car then drives on past it).
-- (self-tune (a), docs/self-tune-plan.md 9.4) GUARD_STAND_S is the vehicle
-- guard's own constant, split from STANDOFF_S (the squeeze decision's,
-- learnable): a safety constant, fixed, never tuned.
VEH.GUARD_STAND_S = 2.0 -- s: the guard's standing time for a release and its latch; safety constant, never tuned
function VEH.guardStanding(id, pr)
  if st.pass or id == nil or not (pr and num(pr.s)) then return false end
  local T = st.traffic
  local tr = T and T.tracks and T.tracks[id]
  if not (tr and num(tr.cosPsi) and tr.cosPsi < VEH.BO.FACING_COS and num(tr.d) and num(tr.ds)) then return false end
  if not (VEH.picOk() and num(tr.t) and T.clock - tr.t <= VEH.RS.PIC_AGE) then return false end
  if not VEH.guardCounterpart(id, tr.gen) or not VEH.LM.narrowAt(st.path, pr.s + tr.ds) then return false end
  if (st.rhd == true and tr.d <= 0) or (st.rhd ~= true and tr.d >= 0) then return false end
  if VEH.stoodFor(tr) < VEH.GUARD_STAND_S then return false end
  local g = st.guardStand
  if g and g.id == id and g.gen == tr.gen then return true end
  local w = st.trafficWait
  local own = max(st.boStand or 0, w and num(w.t0) and st.t - w.t0 or 0)
  return own >= VEH.GUARD_STAND_S
end

-- (0.4.10 39c review 3) Every guard round, whatever it decides: each
-- track's stoodFor kept current (a creep restarts it even while the guard
-- names no conflict for it; refs of gone tracks dropped), and the latch
-- st.guardStand ended when its car is gone or a new generation, moved
-- (stoodFor under GUARD_STAND_S), fully passed (VEH.meetPassed), no longer the
-- narrow meeting's counterpart, or not the guard's conflict for
-- GUARD_STAND_IDLE s. Logged veh_guard {action = "stand_end", id, why, v}.
VEH.GUARD_STAND_IDLE = 1.0 -- s without the guard naming the let-go car: the latch ends
function VEH.guardStandStep(c, pr, v)
  local tracks = st.traffic and st.traffic.tracks or {}
  for _, tr in pairs(tracks) do VEH.stoodFor(tr) end
  if st.stillRef then
    for id in pairs(st.stillRef) do if tracks[id] == nil then st.stillRef[id] = nil end end
  end
  local g = st.guardStand
  if not g then return end
  local tr = tracks[g.id]
  local why = nil
  if not tr or tr.gen ~= g.gen then
    why = "gone"
  elseif VEH.stoodFor(tr) < VEH.GUARD_STAND_S then
    why = "moved"
  elseif VEH.meetPassed(tr, pr, true) then
    why = "passed"
  elseif not VEH.guardCounterpart(g.id, g.gen) then
    why = "ended"
  elseif st.t - (g.t or st.t) >= VEH.GUARD_STAND_IDLE - 1e-9 then
    why = "idle"
  end
  if why then VEH.guardStandEnd(c, why, v) end
end

-- Ends the latch st.guardStand (why: the log's reason).
function VEH.guardStandEnd(c, why, v)
  local g = st.guardStand
  st.guardStand = nil
  if g and type(c) == "table" and c.send then
    c.send("veh_guard", st.runId, {action = "stand_end", id = g.id, why = why, v = num(v) and round2(v) or nil})
  end
end

function VEH.narrowStill(pr, d, ns)
  local sty = VEH.style()
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[ns.id]
  -- (review 3: a car pulling away from a standoff is no still car to squeeze past)
  local still = VEH.stoodFor(tr)
  -- (0.4.10 39c) a standoff: both cars standing STANDOFF_S decides at once
  -- (a calmer style's stuckWait no longer holds a face-off)
  local standoffS = VEH.tuned("standoff_s", VEH.STANDOFF_S)
  local standoff = still >= standoffS and (st.boStand or 0) >= standoffS
  if not (tr and (still >= (sty.stuckWait or 2) or standoff)) then return false end
  if standoff then ns.standoff = ns.standoff or st.t end
  local room = VEH.squeezeRoom(pr, d, tr)
  local need = 2 * d.halfWidth + 2 * (sty.squeezeGap or 0.25)
  local hard = false
  if room < need then
    -- (69a) a standoff on a narrow walled road: the room by the hard
    -- physical bound alone (the road's edge, no tracking allowance nor
    -- comfort margin; a wall may be touched) fitting the car + SQUEEZE_HARD_GAP
    -- is passed on, slowly, as far from the other car as that bound allows
    local hRoom = standoff and VEH.squeezeHardRoom(pr, d, tr) or nil
    local hNeed = 2 * d.halfWidth + VEH.SQUEEZE_HARD_GAP
    if hRoom and hRoom >= hNeed then
      room, need, hard = hRoom, hNeed, true
    else
      if not ns.blocker then st.narrowNote = {phase = "blocker", id = ns.id, room = room, need = need} end
      ns.blocker = true
      return false
    end
  end
  st.narrowSqueeze = {id = ns.id, gen = ns.gen, t = st.t, still = true, standoff = ns.standoff ~= nil, hard = hard or nil}
  st.narrowPassId = ns.id
  if not st.narrowStop or st.narrowStop == ns then st.narrowStop, st.narrowWhy = nil, "still" end
  st.narrowNote = {phase = "squeeze", id = ns.id, room = room, need = need, still = true, hard = hard or nil}
  return true
end

-- (69a) The own side's room (m) beside the standing car of track tr by the
-- HARD physical bound alone: on the driving path's narrow samples from the
-- rear axle to the car's far end the least of the road's edge (p.hw) and the
-- sample's hard limit (p.hlL / p.hlR, the car's outer side) against the car's
-- near side, as VEH.squeezeRoom's geometry but without narrowRoom's tracking
-- allowance, margins and blocks; nil without a sample or a width to read.
function VEH.squeezeHardRoom(pr, d, tr)
  if not (st.path and st.path.pts and num(tr.d) and num(d.halfWidth) and num(pr.s)) then return nil end
  local dpsi = tr.dpsi
  if num(tr.byaw) and tr.pr and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  local near = VEH.MT.inner({d = tr.d, len = num(tr.len) and tr.len or 4.5,
    wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID, dpsi = dpsi, rhd = st.rhd == true,
    halfWidth = 0, lat0 = 0, rate = 0, t = 0, gap = 0})
  if not num(near) then return nil end
  local toS = pr.s + (num(tr.ds) and tr.ds or 0) + (num(tr.len) and tr.len or 4.5) / 2
  local room, rhd = nil, st.rhd == true
  for _, p in ipairs(st.path.pts) do
    if p.s > toS then break end
    if p.narrow and p.s >= pr.s - d.rear and num(p.hw) then
      local outer = p.hw
      local hl = rhd and p.hlL or p.hlR
      if num(hl) then outer = min(outer, hl + d.halfWidth) end
      -- (0.4.19 review: a kerb or edge nearer than the half width, line's p.fxL / p.fxR below 0 where hl is clamped
      -- to 0: the negative room bounds it, as VEH.narrowRoom's fx; not on a sample widened onto a probed shoulder)
      local fx = rhd and p.fxL or p.fxR
      if num(fx) and fx < 0 and not p.mwide then outer = min(outer, fx + d.halfWidth) end
      local r = rhd and near + outer or outer - near
      room = room and min(room, r) or r
    end
  end
  return room
end

-- The own side's least room (m) beside the standing car of track tr at t =
-- 0 (its corners, no uncertainty growth nor mirrors: it stands) on the
-- driving path's narrow samples from the rear axle to its far end
-- (VEH.narrowRoom); huge without one.
function VEH.squeezeRoom(pr, d, tr)
  if not num(tr.d) then return 0 end
  local dpsi = tr.dpsi
  if num(tr.byaw) and tr.pr and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  local near = VEH.MT.inner({d = tr.d, len = num(tr.len) and tr.len or 4.5,
    wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID, dpsi = dpsi, rhd = st.rhd == true,
    halfWidth = 0, lat0 = 0, rate = 0, t = 0, gap = 0})
  local toS = pr.s + (num(tr.ds) and tr.ds or 0) + (num(tr.len) and tr.len or 4.5) / 2
  local room, hlMin, rhd = math.huge, math.huge, st.rhd == true
  for _, p in ipairs(st.path.pts) do
    if p.s > toS then break end
    -- (0.4.10 39c: on the road's own room, narrowRoom's fit: a sample the
    -- meeting or the margins blocked read 0 and the 4.12. standoff, the
    -- cars side by side with 0.7 m beside the own car, stood 24 s)
    if p.narrow and p.s >= pr.s - d.rear then room = min(room, VEH.narrowRoom(p, d.halfWidth, near, nil, nil, nil, true)) end
    -- (39c review 1) the own side's hard limit of every sample of the
    -- stretch (a sample without width data at the kerb has none, its
    -- neighbour's holds: the room never past the least)
    local hl = rhd and p.hlL or p.hlR
    if p.s >= pr.s - d.rear and num(hl) then hlMin = min(hlMin, hl) end
  end
  if hlMin < math.huge then
    room = min(room, rhd and near + hlMin + d.halfWidth or hlMin + d.halfWidth - near)
  end
  return room
end

-- The slow reverse back-off (0.4.4 P1b, the customer's decision 28.11.: the
-- last resort of a narrow-road face-off; game traffic never backs off, the
-- play test's face-off stood ~70 s at a 2.9 m face gap, where a ~1 m
-- sidestep is kinematically impossible and every evader retry failed
-- "edge"). Decided while the own car stands (k.speed < BO.STAND_V for
-- BO.STAND_S) in drive mode with no manoeuvre, pass, crossing stop or guard
-- emergency owning it, when the evader has retried a traffic car for
-- BO.EDGE_S with the reason "edge" (a gap beside it exists, the sidestep
-- does not fit the distance; any other reason: no way past, the car waits
-- and a "skip" says why) and that car stands or crawls (< BO.ONC_V) ahead
-- facing the own car (its heading's cosine to the road under
-- BO.FACING_COS: a car standing the own way is waited for as before) with
-- its face nearer than BO.FACE_NEED, and the own side's shoulder beside
-- it holds ground (VEH.boShoulder: down rays from the road edge out to the
-- passing body's outer side at its face, middle and rear: no ditch, step
-- or missing ground; else no way past, a "skip" no_way:shoulder). The
-- rear must be clear: a valid, recent traffic picture with every car near
-- it known (VEH.boRearTraffic: an unknown one blocks), no
-- tracked car behind within BO.REAR_S + the back-off distance, none behind
-- within BO.REAR_FAR moving faster than BO.REAR_V, and static rays over the
-- body's swept path along the car's own trace (st.boTrace: its rear axle
-- every BO.TRACE_STEP while it drove forwards, the last BO.TRACE_N points:
-- the ground it came over; the window starts only ~8 m behind the car; a
-- jump in it is not trusted) over the distance + BO.RAY_MARGIN (VEH.boRays).
-- Distance d = min(BO.D_MAX, BO.FACE_NEED - face, the trace behind - the rear
-- overhang - BO.RAY_MARGIN).
-- Phases: "select" (reverse: arcade by the brake at a standstill, the own
-- gears and an automatic's selector by fearless_vgear's obs.reverse),
-- "back" (R engaged and no shift under way every frame; ~BO.V, ramped down
-- to the end, braked over BO.V_BRAKE, stopped over BO.V_MAX; steered by
-- pure pursuit on the trace behind the rear axle's projection; the swept
-- path's rays again every BO.RECHECK_S), "stop" (the brakes and the parking
-- brake until it stands, R no longer asked for; the own gears and an
-- automatic hold it until a forward gear is in, "fwd"; none within BO.FWD_S:
-- "held", neutral on the brakes for the rest of the run, event phase
-- "stuck"; then "settle", standing up to BO.SETTLE_S while the evader and
-- the pass planner decide from the standstill; then the normal drive). It
-- stops early when a planner commits, the rear is not known clear, the swept path's
-- rays hit, the car leaves its trace (BO.TRAIL_OFF), the gear or the gear
-- mode changes, the driver's clutch (BO.CLUTCH_IN), the other car moves,
-- the guard brakes, the speed exceeds BO.V_MAX or the run state changes;
-- driver input hands over as always (fearless_vdrive, which takes the car
-- out of R at once: fearless_vgear.leaveReverse). One back-off per
-- face-off (st.boFwdNeed, see P1e below). Event backoff
-- {phase start / stop / skip / stuck, id, why, d (planned at the start,
-- driven at the stop), gap (the face gap), rear ("clear" or what blocked
-- it), gmode; at the stop also v, vhi (the backwards speed now, the
-- highest), gear, and per why: at (ray: the blocked step's distance back),
-- off / trail (trail), gmode_now (gear), shifting, clutch (takeover)}.
-- P1e (Codex's remaining majors): the start needs the own car standing by
-- its signed body speed (BO.STAND_V), the oncoming car below BO.ONC_STILL_V
-- for BO.ONC_STILL_S (same track generation) and the evader's reject of that
-- car recent (BO.REJ_S on the evader's clock, no decision under way); the
-- face gap is bumper to bumper. The planned distance holds the stopping
-- distance too (BO.A_STOP plus one frame), the travel is the larger of the
-- integrated speed and the way back along the trace, a drift off the trace
-- beyond BO.TRAIL_OFF (inside the rays' BO.RAY_PAD) stops it. A crossing
-- stop or an emergency (VEH.boEmerg, the gearbox's own condition) stops a
-- back-off in select / back at once; the evader and the pass planner hold
-- while a back-off runs (VEH.boHold). After a back-off the next one needs
-- the way driven back plus BO.FWD_FREE forwards (one per face-off, whatever
-- the oncoming track's id). Both cars standing for BO.RETRY_S after a
-- back-off ended (also by "other_moves": the other car moved, then stood
-- again, a junction mouth's standoff) lift that lock for another back-off,
-- at most BO.RETRY_MAX per face-off car (id and generation, st.boRet); the
-- way forwards (BO.FWD_FREE) resets the count. Event backoff phase "start"
-- then carries retry = n (1..BO.RETRY_MAX). Event backoff phase "end" {id,
-- d: the whole travel incl. the stop, drift: the largest offset off the trace}.
VEH.BO = {STAND_V = 0.1, STAND_S = 1, EDGE_S = 2, ONC_V = 0.5, ONC_STILL_V = 0.2, ONC_STILL_S = 1, REJ_S = 3,
  FACE_NEED = 11, D_MAX = 10, D_MIN = 2, A_STOP = 2, FWD_FREE = 5, RETRY_S = 6, RETRY_MAX = 3,
  V = 1.0, V_BRAKE = 1.1, V_MAX = 1.5, A_END = 0.3, REAR_S = 30, REAR_FAR = 80, REAR_V = 1, RAY_MARGIN = 2,
  RAY_H = {0.25, 0.65, 1.05, 1.4}, RAY_STEP = 1, RAY_LAT = 0.3, RAY_PAD = 0.3, RECHECK_S = 0.25, LOOK = 4, SEL_S = 3,
  SEL_BRAKE = 0.3, ARC_EPS = 0.02, STOP_V = 0.15, STOP_HOLD = 0.3, FWD_S = 3, BACK_S = 15, STEER_MAX = 0.5,
  TRACE_STEP = 1, TRACE_N = 60, TRACE_JUMP = 5, TRAIL_OFF = 0.25, CLUTCH_IN = 0.05, SH_DZ = 0.15, SH_MARGIN = 0.3,
  SH_PAD = 2, SH_STEP = 0.5, SH_RECHECK = 1, SETTLE_S = 1.5, FACING_COS = -0.5,
  BODY_PAD = 0.4, BODY_STEP = 1, BODY_DT = 0.25, BODY_T = 1, BODY_LEN = 12, BODY_WID = 2.5, BODY_EXTRA = 1,
  -- (69c) a standoff's reverse to a wider spot: up to SO_MAX m back along the trace (TRACE_N is 60: ~1 KB of
  -- {x, y, z} points, a 1 m step), to the nearest point whose room fits both bodies + SO_SPARE and is SO_GAIN
  -- wider than here; the other car anywhere within SO_FACE m ahead; the evader's rejects that mean "no way
  -- past" as well as "edge" (SO_REASONS)
  SO_MAX = 40, SO_FACE = 40, SO_SPARE = 0.3, SO_GAIN = 0.3, SO_AT = 2,
  SO_REASONS = {edge = true, height = true, empty = true, no_gap = true},
  -- (q125 D) a car of the own direction standing close ahead that the pull-out is refused round for the corner
  -- swing ("edge", "anchor", "moved") DIR_S s running: the car backs DIR_D m (at least DIR_MIN; a retry DIR_D / 2 farther each time) and plans again
  DIR_S = 3, DIR_KEEP = 20, DIR_T = 8, DIR_LAT = 1, DIR_PAST = 15, DIR_FACE = 9, DIR_D = 5, DIR_MIN = 3, DIR_REASONS = {edge = true, anchor = true, moved = true}}
-- 0.4.4 P1i 2 (Codex review 3 of 041e65b): the rays' lowest line at 0.12 m
-- (a 0.22 m stone passed under 0.25 m); lower would hit the road's own
-- crossfall and bumps (the trace's z is the path's). Under 0.12 m nothing
-- is seen: a known limit (the body's lowest parts clear it).
-- Known limits (0.4.4 P6b 3, Codex review A of c8f9311), not fixed: an
-- obstacle under the lowest ray (an 8 cm one) and one narrower than the
-- rays' spacing across the body (BO.RAY_LAT: an 8 cm wide, 22 cm high post
-- between two rays) are not seen by the rays.
VEH.BO.RAY_H = {0.12, 0.25, 0.65, 1.05, 1.4}
-- 0.4.4 P1i 4 (Codex review 3 of 041e65b: weak brakes went 10.51 m on a
-- 10 m plan, a 12 % descent on ice reached 5.06 m/s; the 1.5 m/s cap braked
-- after the overshoot): the stopping deceleration of a back-off is
-- VEH.boAStop's (BO.A_STOP at most: BO.STOP_SHARE of stopCap or of the
-- brakes' full pedal measured in this back-off, less gravity's pull along
-- the way back); under BO.A_NET_MIN, or the stop from BO.V_MAX longer than
-- half the plan, no start ("grip") and a running back-off stops; the brake
-- hard past BO.V_BRAKE, the stop at BO.V_STOP (below BO.V_MAX); a speed
-- still rising by BO.RUN_DV over the second half of BO.RUN_S under at
-- least BO.RUN_BRAKE stops it ("runaway"; the first half: the brake's
-- build-up). Measured: windows of BO.MEAS_S under a brake of at least
-- BO.MEAS_BRAKE above BO.MEAS_V (the tyres' deceleration over the mean
-- pedal; never raised within a back-off). 0.4.4 P6b 6 (Codex review A of
-- c8f9311: a 0.30 s pedal lag measured the command before its response,
-- aFull 0, a "grip" stop; under ABS or a grip limit a part pedal scaled up
-- overrates the full one): a window is dropped when the brake falls more
-- than BO.MEAS_DB under its peak since it came on; one begun within
-- BO.MEAS_SETTLE of that reading under BO.MEAS_NONE is the lag, not taken
-- (a lag otherwise only rates the pedal low: the safe side); the full pedal
-- never rated above stopCap.
VEH.BO.V_STOP, VEH.BO.STOP_SHARE, VEH.BO.A_NET_MIN = 1.35, 0.8, 0.5
VEH.BO.RUN_DV, VEH.BO.RUN_S, VEH.BO.RUN_BRAKE = 0.05, 0.8, 0.5
VEH.BO.MEAS_S, VEH.BO.MEAS_BRAKE, VEH.BO.MEAS_V = 0.25, 0.15, 0.25
VEH.BO.MEAS_SETTLE, VEH.BO.MEAS_DB, VEH.BO.MEAS_NONE = 0.3, 0.1, 0.05
VEH.stopCap = stopCap -- (the tests: the cap the measured full pedal stays under)

-- The grade along the way back (+ = the nose up: reversing downhill): the
-- body's pitch, or the trace's mean over the dist behind s0 when steeper.
function VEH.boGrade(s0, dist)
  local fx, fy, dz = vec("getDirectionVector")
  local n3 = fx and sqrt(fx * fx + fy * fy + dz * dz) or 0
  local g = n3 > 1e-6 and dz / n3 or 0
  if num(s0) and num(dist) and dist > 0 then
    local _, _, za = VEH.boPose(s0)
    local _, _, zb = VEH.boPose(s0 - dist)
    if num(za) and num(zb) then g = max(g, (za - zb) / dist) end
  end
  return g
end

-- The back-off's stopping deceleration (m/s^2, VEH.BO above) on grade; bo
-- (or nil before the start) holds the measured full pedal (aFull).
function VEH.boAStop(bo, grade)
  local B = VEH.BO
  local cap = stopCap()
  if bo and num(bo.aFull) then cap = min(cap, bo.aFull) end
  return min(B.A_STOP, B.STOP_SHARE * cap - GRAVITY * (grade or 0))
end

-- The brakes measured in a back-off's "back" (VEH.BO above): bo.brkCmd is
-- the last frame's brake (before the arcade's pedal swap).
function VEH.boBrakeLearn(bo, back, grade, dt)
  local B = VEH.BO
  local b = bo.brkCmd or 0
  -- (the command's settling: bo.bSet the time it has been on, bo.bRef its
  -- peak since; a rise is kept - a lagging response then rates the pedal
  -- low, the safe side - a fall under the peak by MEAS_DB starts it again:
  -- the response of the harder pedal would rate the softer one high)
  if b < B.MEAS_BRAKE or not bo.bRef or b < bo.bRef - B.MEAS_DB then
    bo.bRef, bo.bSet, bo.bw = b, 0, nil
  else
    bo.bRef, bo.bSet = max(bo.bRef, b), bo.bSet + max(dt, 0)
  end
  if b < B.MEAS_BRAKE or back < B.MEAS_V or dt <= 0 then
    bo.bw = nil
    return
  end
  local w = bo.bw
  if not w then
    bo.bw = {t = 0, v0 = back, b = 0, gs = 0, early = bo.bSet < B.MEAS_SETTLE - 1e-9}
    return
  end
  w.t, w.b, w.gs = w.t + dt, w.b + b * dt, w.gs + GRAVITY * grade * dt
  if w.t >= B.MEAS_S then
    -- (the tyres: the speed's fall plus gravity's pull along the way back;
    -- a window begun within MEAS_SETTLE of the brake coming on that reads
    -- under MEAS_NONE is the pedal's lag, not the brakes: not taken)
    local tyre = (w.v0 - back + w.gs) / w.t
    if not (w.early and tyre < B.MEAS_NONE) then
      bo.aFull = min(bo.aFull or math.huge, max(tyre, 0) / (w.b / w.t), stopCap())
    end
    bo.bw = nil
  end
end

-- Whether the speed runs away under a hard brake (VEH.BO above).
function VEH.boRunaway(bo, back, dt)
  local B = VEH.BO
  if (bo.brkCmd or 0) < B.RUN_BRAKE then
    bo.run = nil
    return false
  end
  local r = bo.run
  if not r then
    bo.run = {t = 0}
    return false
  end
  r.t = r.t + dt
  if not r.v and r.t >= B.RUN_S / 2 then r.v = back end
  return r.t >= B.RUN_S and back - (r.v or back) > B.RUN_DV
end

-- An emergency that a back-off yields to (aP: the plan's acceleration, u:
-- the signed forwards speed): the gearbox's emergency (fearless_vgear
-- obs.emergency: a straight stop, the guard's emergency brake, a hard
-- obstacle / lead stop, an obstacle stop braking), the stops ahead only
-- while the car still moves forwards (standing, or reversing away, a stop
-- ahead holds: a car standing past a lead's stop point reads obsHard).
-- 0.4.4 P1i 2: reversing (u below -BO.STAND_V is motion too) an obstacle
-- stop or a hard stop that was not there at the back-off's start (bo.obsS0,
-- bo.hard0: the faced car's own stop) stops it too.
function VEH.boEmerg(aP, u)
  if st.mode == "stop_straight" or (st.vehBrake ~= nil and st.vehBrake.action == "brake") then return true end
  local B, bo = VEH.BO, st.bo
  if bo and num(u) and u < -B.STAND_V
    and ((st.obsStopS ~= nil and not bo.obsS0) or (st.obsHard == true and not bo.hard0)) then return true end
  return (st.obsHard == true or (st.obsStopS ~= nil and (num(aP) and aP or 0) < 0))
    and num(u) and u > B.STAND_V or false
end

-- While a back-off runs (any phase but "settle": standing after it, up to
-- BO.SETTLE_S) the evader and the pass planner hold.
function VEH.boHold() return st.bo ~= nil and st.bo.phase ~= "settle" end

-- The ground's height under (x, y) by a down ray from zRef + 1.5 over 3 m, or nil.
function VEH.boGroundZ(x, y, zRef)
  local o, mk = G("obj"), G("vec3")
  if not (o and mk) then return nil end
  local ok, hit = pcall(o.castRayStatic, o, mk(x, y, zRef + 1.5), mk(0, 0, -1), 3)
  if not (ok and num(hit) and hit < 3 - VEH.RAY_TOL) then return nil end
  return zRef + 1.5 - hit
end

-- Whether the own side's shoulder beside the standing car of track tr holds
-- ground for the passing body (see VEH.BO): at the road's edge, the body's
-- outer side and between, along the car's length +- BO.SH_PAD, each within
-- BO.SH_DZ of the road's centre and of its neighbour. true when it does or
-- the body fits on the road; false (with why) when not.
function VEH.boShoulder(tr)
  local B, win, d = VEH.BO, st.win, st.dims
  if not (win and tr.pr and num(tr.pr.hw) and num(tr.d) and num(tr.x) and num(tr.y)) then return false, "unknown" end
  local rhd = st.rhd == true
  local dpsi = tr.dpsi
  if num(tr.byaw) and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  local near = VEH.MT.inner({d = tr.d, len = num(tr.len) and tr.len or 4.5,
    wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID, dpsi = dpsi, rhd = rhd,
    halfWidth = 0, lat0 = 0, rate = 0, t = 0, gap = 0})
  local sg = VEH.style().squeezeGap or 0.25
  local sgn = rhd and -1 or 1 -- the own side (lateral right-positive)
  if not num(near) then return false, "unknown" end
  -- the passing body's outer side, as a distance out on the own side
  local outer = sgn * (near + sgn * (sg + 2 * d.halfWidth + B.SH_MARGIN))
  local edge = tr.pr.hw
  if outer <= edge then return true end
  -- (Codex P1b review: the car on the driving line by the line's own s, the
  -- line's offset from the route's centre there, stations BO.SH_STEP apart)
  local q = P.project(win, tr.x, tr.y, nil, tr.z)
  if not (q and num(q.s) and num(q.lat)) then return false, "unknown" end
  local lineOff = tr.d - q.lat -- the line's lateral from the route's centre at the car
  local half = (num(tr.len) and tr.len or 4.5) / 2 + B.SH_PAD
  local n = math.ceil(2 * half / B.SH_STEP - 1e-9)
  for i = 0, n do
    local p = P.pointAt(win, q.s - half + 2 * half * i / n)
    local zc = p.z or 0
    local prev = zc
    for _, lat in ipairs({edge, (edge + outer) / 2, outer}) do
      local dl = sgn * lat - lineOff
      local z = VEH.boGroundZ(p.x + p.ty * dl, p.y - p.tx * dl, zc)
      if not z then return false, "no_ground" end
      if abs(z - zc) > B.SH_DZ or abs(z - prev) > B.SH_DZ then return false, "ditch" end
      prev = z
    end
  end
  return true
end

-- boShoulder for track id, kept BO.SH_RECHECK s per track and generation.
function VEH.boShoulderAt(id, tr)
  local cc = st.boShC
  if cc and cc.id == id and cc.gen == tr.gen and st.t - cc.t < VEH.BO.SH_RECHECK then return cc.ok, cc.why end
  local ok, why = VEH.boShoulder(tr)
  st.boShC = {id = id, gen = tr.gen, t = st.t, ok = ok, why = why}
  return ok, why
end

-- The trace: the rear axle (z: the driving path's ground there) once it
-- moved BO.TRACE_STEP from the last point, forwards only. A step longer than
-- BO.TRACE_JUMP (a teleport without a reset) starts a new trace there.
function VEH.boTraceStep(k, pr)
  local tr = st.boTrace or {}
  st.boTrace = tr
  local last = tr[#tr]
  local l2 = last and (k.rx - last.x) ^ 2 + (k.ry - last.y) ^ 2 or nil
  if l2 and l2 < VEH.BO.TRACE_STEP ^ 2 then return end
  if l2 and l2 > VEH.BO.TRACE_JUMP ^ 2 then
    tr = {}
    st.boTrace = tr
  end
  tr[#tr + 1] = {x = k.rx, y = k.ry, z = num(pr.z) and pr.z or k.z or 0}
  if #tr > VEH.BO.TRACE_N then table.remove(tr, 1) end
end

-- The rear axle (k) projected onto the trace (Codex P1b review #3: the
-- search from the car to the newest point pointed ahead of a reversing
-- car): its arc length from the oldest point (the newest segment extended
-- beyond its end: the car stands up to TRACE_STEP past it), the lateral
-- offset and the trace's length; nil and why ("short" under two points,
-- "jump": a segment longer than BO.TRACE_JUMP, a trace not trusted).
function VEH.boTraceProj(k)
  local tr = st.boTrace or {}
  if #tr < 2 then return nil, "short" end
  local best, bs, acc = math.huge, nil, 0
  for i = 1, #tr - 1 do
    local a, b = tr[i], tr[i + 1]
    local dx, dy = b.x - a.x, b.y - a.y
    local l = sqrt(dx * dx + dy * dy)
    if l > VEH.BO.TRACE_JUMP then return nil, "jump" end
    if l > 1e-6 then
      local f = ((k.rx - a.x) * dx + (k.ry - a.y) * dy) / (l * l)
      f = i == #tr - 1 and max(f, 0) or clamp(f, 0, 1)
      local e = (k.rx - a.x - dx * f) ^ 2 + (k.ry - a.y - dy * f) ^ 2
      if e < best then best, bs = e, acc + l * f end
    end
    acc = acc + l
  end
  if not bs then return nil, "short" end
  return bs, sqrt(best), acc
end

-- The trace's point at arc a (clamped to the oldest point, the newest
-- segment extended beyond its end): {x, y, z}.
function VEH.boTraceArc(a)
  local tr = st.boTrace or {}
  if #tr == 0 then return nil end
  if #tr == 1 or a <= 0 then return {x = tr[1].x, y = tr[1].y, z = tr[1].z} end
  local acc = 0
  for i = 1, #tr - 1 do
    local p, q = tr[i], tr[i + 1]
    local l = sqrt((q.x - p.x) ^ 2 + (q.y - p.y) ^ 2)
    if acc + l >= a or i == #tr - 1 then
      local f = l > 1e-6 and (a - acc) / l or 0
      return {x = p.x + (q.x - p.x) * f, y = p.y + (q.y - p.y) * f, z = (p.z or 0) + ((q.z or 0) - (p.z or 0)) * f}
    end
    acc = acc + l
  end
end

-- The point dist (m) back along the trace from the rear axle (k)'s
-- projection on it (behind the car also while it reverses), clamped to its
-- oldest point; and the trace's length behind the car (0 without one).
function VEH.boTraceAt(k, dist)
  local s0 = VEH.boTraceProj(k)
  if not s0 then return {x = k.rx, y = k.ry, z = k.z or 0}, 0 end
  return VEH.boTraceArc(s0 - dist), s0
end

-- The evader's recent retry of a traffic car: its track id and the reason,
-- or nil (Codex P1b review: a stale record is no reject of the obstacle
-- now). Recent: its next attempt (rt.at) at most BO.REJ_S behind the
-- evader's clock. A third value true while a decision is under way (ev.cur:
-- no reject to act on in that frame, the caller keeps its timer).
function VEH.boRetry()
  -- (0.4.10 39c) a narrow stop's standoff with a car the squeeze has no
  -- room beside (VEH.narrowStill's blocker, both standing STANDOFF_S): the
  -- face-off the back-off is the last resort of, as an evader's "edge";
  -- first (review 2: an evader's retry of the same car, its no_gap every
  -- 0.5 s, displaced it for good while both stood)
  local ns = st.narrowStop
  if ns and ns.blocker and ns.standoff and num(ns.id) then return ns.id, "edge" end
  local ev = st.ev
  if not ev then return nil end
  if ev.cur ~= nil then return nil, nil, true end
  local clock = ev.clock
  local function fresh(rt) return num(clock) and num(rt.at) and clock - rt.at <= VEH.BO.REJ_S end
  local function tid(id) return id ~= nil and VEH.PK.trackOf(id) or nil end
  if ev.retry and tid(ev.retry.id) ~= nil and fresh(ev.retry) then return tid(ev.retry.id), ev.retry.reason end
  for id, rt in pairs(ev.retries or {}) do
    if tid(id) ~= nil and fresh(rt) then return tid(id), rt.reason end
  end
  return nil
end

-- The face gap (m) bumper to bumper: ds (body centre to body centre along
-- the route, fearless_vtraffic's ego is the body's centre) less both half
-- lengths; nil when unknown.
function VEH.boFace(tr)
  if not (tr and num(tr.ds) and st.dims) then return nil end
  return tr.ds - (num(tr.len) and tr.len or 4.5) / 2 - (st.dims.front + st.dims.rear) / 2
end

-- What blocks the rear, or nil (Codex P1b review #1: an unknown picture is
-- no free rear; static rays never see cars): "rear_unknown" when the traffic
-- picture is not valid and recent (VEH.picOk) or a tracked car within
-- BO.REAR_FAR (straight distance; also one without a position) has no
-- finite ds or projection; "rear_car" a car behind within BO.REAR_S + dist,
-- "rear_moving" one behind within BO.REAR_FAR faster than BO.REAR_V (a car
-- beside the road over 3 m beyond its edge does not count). Second value:
-- the car's id ("picture" for the picture).
-- P1e (Codex P1b review: a car from the side-rear): the rear zone is every
-- car not ahead of the own body (ds below both half lengths: beside it
-- too); "rear_closing" one in it within BO.REAR_FAR closing on the own car
-- (its velocity towards it) faster than BO.REAR_V, wherever it is beside the
-- road.
-- P1i 2 (Codex review 3: a 12 m truck across the path 5.5 m aside passed
-- the centre's test): then every track but the faced one (skip) is tested
-- by its body (VEH.boRearBody) over the way left (sweep, default dist).
function VEH.boRearTraffic(dist, k, skip, sweep)
  local B = VEH.BO
  if not VEH.picOk() then return "rear_unknown", "picture" end
  local d = st.dims
  local ownHL = d and (d.front + d.rear) / 2 or 2.5
  for id, tr in pairs(st.traffic.tracks or {}) do
    local ds, p = tr.ds, tr.pr
    local known = num(ds) and p and num(p.d) and num(p.hw)
    local dx, dy = k and num(tr.x) and num(k.x) and k.x - tr.x, k and num(tr.y) and num(k.y) and k.y - tr.y
    if not known then
      local far = dx and dy and dx * dx + dy * dy > B.REAR_FAR ^ 2
      if not far then return "rear_unknown", id end
    elseif ds < ownHL + (num(tr.len) and tr.len or 4.5) / 2 then
      local l = dx and dy and sqrt(dx * dx + dy * dy)
      local closing = l and l > 1e-6 and ((num(tr.vx) and tr.vx or 0) * dx + (num(tr.vy) and tr.vy or 0) * dy) / l
      if not l and (tr.speed or 0) > B.REAR_V then return "rear_unknown", id end
      if closing and l < B.REAR_FAR and closing > B.REAR_V then return "rear_closing", id end
      if not (abs(p.d) > p.hw + 3) then
        if -ds < B.REAR_S + dist then return "rear_car", id end
        if -ds < B.REAR_FAR and (tr.speed or 0) > B.REAR_V then return "rear_moving", id end
      end
    end
  end
  return VEH.boRearBody(k, skip, sweep or dist)
end

-- "rear_path" and the track's id when a car's body may meet the own body on
-- the way back (0.4.4 P1i 2), else nil: the own body (BO.BODY_PAD around
-- it) at every BO.BODY_STEP along the trace from the car now over rem +
-- BO.BODY_EXTRA; each track's body rectangle (len x wid on its heading;
-- BO.BODY_LEN x BO.BODY_WID at least when unknown (no number; with
-- tr.dimsKnown false, a default: BO.BODY_LEN each way along its heading),
-- a square over its diagonal on an
-- unknown heading) moved along its velocity every BO.BODY_DT over the
-- back-off's time left (rem at BO.V, the stop from BO.V_MAX at BO.A_STOP,
-- BO.BODY_T more; a moving one widening at fearless/traffic's UNC_LAT_RATE)
-- against the own poses the car can have reached by then (BO.V_MAX). No
-- trace: nil (the trail's check stops).
function VEH.boRearBody(k, skip, rem)
  local B, d, T, TR = VEH.BO, st.dims, st.traffic, VEH.TR
  local s0 = k and VEH.boTraceProj(k)
  if not (s0 and d and T and num(rem)) then return nil end
  local reach = max(rem, 0) + B.BODY_EXTRA
  -- (the stop at the back-off's deceleration, VEH.boAStop: st.boA)
  local H = reach / B.V + B.V_MAX / (num(st.boA) and st.boA or B.A_STOP) + B.BODY_T
  local ohl, ohw, cOff = (d.front + d.rear) / 2 + B.BODY_PAD, d.halfWidth + B.BODY_PAD, (d.front - d.rear) / 2
  local own, s = {}, 0
  while true do
    local px, py, pz, ux, uy = VEH.boPose(s0 - s)
    if not px then return "rear_unknown", "trace" end
    own[#own + 1] = {s = s, b = {x = px + ux * cOff, y = py + uy * cOff, z = pz, yaw = atan2(uy, ux), hl = ohl,
      hw = ohw}}
    if s >= reach - 1e-6 then break end
    s = min(s + B.BODY_STEP, reach)
  end
  local g = {}
  for id, tr in pairs(T.tracks or {}) do
    if id ~= skip and num(tr.x) and num(tr.y) then
      local vx, vy = num(tr.vx) and tr.vx or 0, num(tr.vy) and tr.vy or 0
      local v = sqrt(vx * vx + vy * vy)
      local hl = (num(tr.len) and tr.len or B.BODY_LEN) / 2
      local hw = (num(tr.wid) and tr.wid or B.BODY_WID) / 2
      -- (dimensions fearless/traffic did not read, tr.dimsKnown false: its
      -- defaults are a car's, the body may be a truck's, 0.4.4 P6b 3; and
      -- its centre may be estimated from its front with the default length,
      -- 3.75 m off a truck's: BO.BODY_LEN both ways along its heading covers
      -- the body whichever way it extends from the reported point, P1l 3)
      if tr.dimsKnown == false then hl, hw = max(hl, B.BODY_LEN), max(hw, B.BODY_WID / 2) end
      if tr.dirBad or not num(tr.byaw) then hl = sqrt(hl * hl + hw * hw) hw = hl end
      local dx, dy = tr.x - k.rx, tr.y - k.ry
      if dx * dx + dy * dy <= (reach + 2 * ohl + hl + hw + v * H + 1) ^ 2 then
        local t = 0
        while t <= H + 1e-6 do
          g.x, g.y, g.z, g.yaw = tr.x + vx * t, tr.y + vy * t, tr.z, num(tr.byaw) and tr.byaw or 0
          g.hl, g.hw = hl + TR.UNC_LON * v * t, hw + (v > B.ONC_STILL_V and TR.UNC_LAT_RATE * t or 0)
          local sMax = min(reach, B.V_MAX * t + B.BODY_STEP)
          for _, o in ipairs(own) do
            if o.s > sMax + 1e-6 then break end
            if TR.overlap(o.b, g) then return "rear_path", id end
          end
          t = t + B.BODY_DT
        end
      end
    end
  end
  return nil
end

-- The body's pose with its rear axle at arc a of the trace: x, y, z, the
-- forwards unit heading (from the trace around a).
function VEH.boPose(a)
  local p, q, o = VEH.boTraceArc(a), VEH.boTraceArc(a + 0.5), VEH.boTraceArc(a - 0.5)
  local hx, hy = q.x - o.x, q.y - o.y
  local l = sqrt(hx * hx + hy * hy)
  if l < 1e-6 then return nil end
  return p.x, p.y, p.z or 0, hx / l, hy / l
end

-- Static rays over the body's swept path backwards along the trace from the
-- rear axle (k) over dist + BO.RAY_MARGIN (Codex P1b review #2: three lines
-- checked once left gaps): between body poses every BO.RAY_STEP, the rear
-- face across the body's width + BO.RAY_PAD each side at most BO.RAY_LAT
-- apart and the front corners (a bend's outer swing), at each BO.RAY_H over
-- the trace's ground there. The first pose is the car's own. true when
-- clear; false and the distance back (m) of the blocked step.
function VEH.boRays(k, dist)
  local B, d = VEH.BO, st.dims
  local s0 = VEH.boTraceProj(k)
  if not s0 then return false, 0 end
  local half = d.halfWidth + B.RAY_PAD
  local n = math.ceil(2 * half / B.RAY_LAT - 1e-9)
  local pts = {}
  for i = 0, n do pts[#pts + 1] = {x = -d.rear, y = -half + 2 * half * i / n} end
  pts[#pts + 1] = {x = d.front, y = -half}
  pts[#pts + 1] = {x = d.front, y = half}
  local function body(a, px, py, hx, hy, out)
    for i, b in ipairs(pts) do
      local z = VEH.boTraceArc(a + b.x)
      out[i] = {px + hx * b.x + hy * b.y, py + hy * b.x - hx * b.y, z and z.z or 0}
    end
    return out
  end
  local prev = body(s0, k.rx, k.ry, k.fx, k.fy, {})
  local total, s = dist + B.RAY_MARGIN, 0
  while s < total - 1e-6 do
    s = min(s + B.RAY_STEP, total)
    local px, py, pz, ux, uy = VEH.boPose(s0 - s)
    if not px then return false, s end
    local cur = body(s0 - s, px, py, ux, uy, {})
    for i = 1, #pts do
      local a, b = prev[i], cur[i]
      for _, h in ipairs(B.RAY_H) do
        if VEH.ray(a[1], a[2], a[3] + h, b[1], b[2], b[3] + h) then return false, s end
      end
    end
    prev = cur
  end
  return true
end

-- A "skip" once per car and reason.
function VEH.boSkip(c, id, why, gap)
  st.boSkips = st.boSkips or {}
  -- (the retry count in the key: a retry's later skips are logged again)
  local key = tostring(id) .. ":" .. tostring(why) .. ":" .. tostring(st.boRet and st.boRet.n or 0)
  if st.boSkips[key] then return end
  st.boSkips[key] = true
  c.send("backoff", st.runId, {phase = "skip", id = id, why = why, gap = num(gap) and round2(gap) or nil})
end

-- The gear mode (fearless_vgear: "own" | "auto" | "arcade").
function VEH.boGmode()
  local vg = VG()
  local gs = vg and vg.debugState and vg.debugState()
  return gs and gs.mode or "arcade"
end

function VEH.turnBackoff(c, k, r)
  local B = VEH.BO
  if st.crossStop or VEH.boEmerg(nil, k.u) then return false end
  local s0, off = VEH.boTraceProj(k)
  if not s0 or off > B.TRAIL_OFF then return false end
  local p0 = r.line[1]
  local gap = (p0.x - k.rx) * r.d1x + (p0.y - k.ry) * r.d1y
  local dist = max(B.D_MIN, VEH.turnBlend() + VEH.TURN_PLAN_GAP - gap)
  if dist > min(B.D_MAX, s0 - st.dims.rear - B.RAY_MARGIN) then return false end
  local a = VEH.boAStop(nil, VEH.boGrade(s0, dist))
  if a < B.A_NET_MIN or B.V_MAX * B.V_MAX / (2 * a) > dist / 2 then return false end
  if VEH.boRearTraffic(dist, k) or not VEH.boRays(k, dist) then return false end
  st.boA = a
  st.bo = {phase = "select", turn = r, d = dist, back = 0, backI = 0, s0 = s0, off = 0, t0 = st.t, tp = st.t,
    gmode = VEH.boGmode(), obsS0 = st.obsStopS ~= nil, hard0 = st.obsHard == true, aEff = a}
  c.send("backoff", st.runId, {phase = "start", why = "turn_room", d = round2(dist), gmode = st.bo.gmode})
  return true
end

-- (69c) The drivable width (m) across the road at a trace point (x, y)
-- heading (hx, hy) from the edge map: per side the farthest ok edge point
-- within SO_AT m along the road, widened by a flat outer record's extent
-- (the probed strip), held back by a bad record's place or a kerb's face;
-- nil when a side has no record there (unknown: the search keeps going).
function VEH.boRoomAt(x, y, hx, hy)
  local map = st.edgeMap
  if type(map) ~= "table" or not (num(x) and num(y) and num(hx) and num(hy)) then return nil end
  local rx, ry, total = hy, -hx, 0
  for sg = -1, 1, 2 do
    local nx, ny = sg * rx, sg * ry
    local best, cap = nil, nil
    local function visit(rec, flat)
      if rec.nx * nx + rec.ny * ny <= EDGE.SAME_EDGE then return false end
      local ax, ay = rec.x - x, rec.y - y
      if abs(ax * hx + ay * hy) > VEH.BO.SO_AT then return false end
      local lat = ax * nx + ay * ny
      if rec.ok or flat then
        local ext = lat + (flat and rec.kind == "flat" and num(rec.ext) and rec.ext or 0)
        if flat and rec.kind == "bad" then cap = cap and min(cap, lat) or lat
        elseif flat and rec.kind == "kerb" then cap = cap and min(cap, lat) or lat
        else best = best and max(best, ext) or ext end
      else
        cap = cap and min(cap, lat) or lat
      end
      return false
    end
    EDGE.around(map, x, y, function(rec) return visit(rec, false) end)
    if type(map.outer) == "table" then EDGE.around(map.outer, x, y, function(rec) return visit(rec, true) end) end
    if not best then return nil end
    if cap then best = min(best, cap) end
    total = total + max(best, 0)
  end
  return total
end

-- (69c) How far back along the trace (m) the standoff against track tr is
-- reversed to: the nearest trace point (>= BO.D_MIN back, within BO.SO_MAX and
-- the trace's length behind the rear axle) whose room, along the whole body
-- (the rear end to the nose, arcs ahead of the rear axle's point), fits the own
-- width + the car's + SO_SPARE and is SO_GAIN wider than the room here; a
-- point whose room is unknown is passed over. Returns the distance and the
-- room found there, or nil, why ("trail", "no_path", "no_room").
function VEH.boStandoffTarget(k, tr)
  local B, d = VEH.BO, st.dims
  local s0 = VEH.boTraceProj(k)
  if not (s0 and d) then return nil, "trail" end
  local maxD = min(B.SO_MAX, s0 - d.rear - B.RAY_MARGIN)
  if maxD < B.D_MIN then return nil, "no_path" end
  local need = 2 * d.halfWidth + (num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID) + B.SO_SPARE
  local function roomAt(a)
    local x, y, _, hx, hy = VEH.boPose(a)
    return x and VEH.boRoomAt(x, y, hx, hy) or nil
  end
  local here = roomAt(s0) or 0
  local want = max(need, here + B.SO_GAIN)
  local dist = B.D_MIN
  while dist <= maxD + 1e-6 do
    local a, least = s0 - dist, math.huge
    -- (0.4.19 review: the whole body, from the rear end to the nose, a probe per metre and both ends; the room
    -- at the nose too, a widening that starts ahead of the rear axle is no room for the body)
    local offs = {}
    for off = -d.rear, d.front, 1 do offs[#offs + 1] = off end
    if offs[#offs] < d.front - 1e-6 then offs[#offs + 1] = d.front end
    for _, off in ipairs(offs) do
      local r = roomAt(min(a + off, s0))
      if not r then least = nil break end
      least = min(least, r)
    end
    if least and least >= want then return dist, least end
    dist = dist + 1
  end
  return nil, "no_room"
end

-- (q125 D) Whether the evader's refusals are for a car of the own direction standing close ahead
-- (BO.DIR_FACE) and have run BO.DIR_S s, whichever of BO.DIR_REASONS (the reasons alternate, the clock is
-- the car's, st.boDir; any other reason or another car restarts it). fresh: the evader's retry is recent; the
-- evader retries a standing car's every few seconds, so the clock runs on through BO.DIR_KEEP s without one
-- (boDecide then reads the car and reason of the last).
function VEH.boDirStand(id, reason, tr, fresh)
  local B = VEH.BO
  local face = tr and VEH.boFace(tr)
  local ok = face and face > -1 and face < B.DIR_FACE and B.DIR_REASONS[reason] and (tr.speed or 0) < B.ONC_V
    and num(tr.cosPsi) and tr.cosPsi > -B.FACING_COS
  if not ok then
    st.boDir = nil
    return false
  end
  local d = st.boDir
  if not (d and d.id == id and d.gen == tr.gen) then
    d = {id = id, gen = tr.gen, t0 = st.t}
    st.boDir = d
  end
  if fresh then d.last, d.reason = st.t, reason end
  return st.t - d.t0 >= B.DIR_S
end

-- (q125 D) The car on the road beside the standing one (tr, its id) that closes the way round it, or nil: one ahead
-- of the own body, BO.DIR_LAT m or more aside of the standing car, at most BO.DIR_PAST m beyond it or coming there
-- within BO.DIR_T s. Backing up does not open that way, and the car may come at the own one while it reverses.
function VEH.boDirBusy(id, tr)
  local B, d0 = VEH.BO, tr.pr and tr.pr.d
  for oid, o in pairs(st.traffic.tracks or {}) do
    local p = o.pr
    if oid ~= id and o.class ~= "off" and num(o.ds) and o.ds > 0 and p and num(p.d) and num(p.hw) and abs(p.d) < p.hw + 1
      and not (num(d0) and abs(p.d - d0) < B.DIR_LAT)
      and o.ds < tr.ds + B.DIR_PAST + max(0, -(o.speed or 0) * (num(o.cosPsi) and o.cosPsi or -1)) * B.DIR_T then
      return oid
    end
  end
  return nil
end

-- Whether a back-off starts now (standing in a face-off, see VEH.BO).
function VEH.boDecide(c, k, pr, dt, aP)
  local B = VEH.BO
  -- (standing by the signed body speed too: the gearbox's speed is 0 rolling back)
  st.boStand = max(k.speed, abs(k.u)) < B.STAND_V and (st.boStand or 0) + dt or 0
  local id, reason, busy = VEH.boRetry()
  local tracks = st.traffic and st.traffic.tracks or {}
  local e = st.boEdge
  if busy then
    -- (a decision under way: the reject's timer kept, no start in this frame)
    return
  end
  local fresh, mem = id ~= nil, st.boDir
  if not fresh and mem and st.t - (mem.last or mem.t0) < B.DIR_KEEP then id, reason = mem.id, mem.reason end
  local gen = id ~= nil and tracks[id] and tracks[id].gen or nil
  if not (id ~= nil and e and e.id == id and e.reason == reason and e.gen == gen) then
    st.boEdge = id ~= nil and {id = id, reason = reason, gen = gen, t0 = st.t} or nil
    e = st.boEdge
  end
  -- the oncoming car standing still (BO.ONC_STILL_V) since when, per track and generation
  local tr = id ~= nil and tracks[id] or nil
  local still = st.boOnc
  if tr and (tr.speed or math.huge) < B.ONC_STILL_V then
    if not (still and still.id == id and still.gen == tr.gen) then st.boOnc = {id = id, gen = tr.gen, t0 = st.t} end
  else
    st.boOnc = nil
  end
  still = st.boOnc
  local dir = VEH.boDirStand(id, reason, tr, fresh)
  if not (st.boStand >= B.STAND_S and (dir or e and st.t - e.t0 >= B.EDGE_S)) then return end
  local face = VEH.boFace(tr)
  -- (an oncoming car facing us: a car standing the own way waits as before, bar q125 D's refused pull-out)
  local ns0 = st.narrowStop
  local so = ns0 ~= nil and ns0.id == id and ns0.standoff ~= nil and ns0.blocker == true
  if not dir and not (face and face > -1 and face < (so and B.SO_FACE or B.FACE_NEED - 1) and (tr.speed or 0) < B.ONC_V
    and num(tr.cosPsi) and tr.cosPsi < B.FACING_COS) then return end
  if not (still and st.t - still.t0 >= B.ONC_STILL_S) then return VEH.boSkip(c, id, "other_moves", face) end
  if st.mode ~= "drive" or st.man or active() or st.pass or VEH.crawlOn() or st.crossStop or VEH.boEmerg(aP, k.u)
    or (st.vehBrake and st.vehBrake.action == "brake") then return VEH.boSkip(c, id, "owned", face) end
  if not dir and e.reason ~= "edge" and not (so and B.SO_REASONS[e.reason]) then
    return VEH.boSkip(c, id, "no_way:" .. tostring(e.reason), face)
  end
  local beside = dir and VEH.boDirBusy(id, tr)
  if beside then return VEH.boSkip(c, id, "beside:" .. tostring(beside), face) end
  -- (one back-off per face-off: the next only after the way back plus BO.FWD_FREE forwards)
  -- (BO.RETRY_S standing after the last one ended, both cars: a standoff, one more try, BO.RETRY_MAX at most)
  local retry = nil
  if st.boFwdNeed then
    local ret = st.boRet
    local n = ret and ret.id == id and ret.gen == tr.gen and ret.n or 0
    if not (n < B.RETRY_MAX and num(st.boEndT) and st.t - st.boEndT >= B.RETRY_S and st.boStand >= B.RETRY_S
      and st.t - still.t0 >= B.RETRY_S) then
      return VEH.boSkip(c, id, "used", face)
    end
    retry = n + 1
  end
  -- (0.4.19 review: a standoff reverses to a wider spot behind, it does not need the shoulder ahead)
  local shOk, shWhy = true, nil
  if not so and not dir then shOk, shWhy = VEH.boShoulderAt(id, tr) end
  if not shOk then return VEH.boSkip(c, id, "no_way:" .. tostring(shWhy), face) end
  local s0, why = VEH.boTraceProj(k)
  if not s0 then return VEH.boSkip(c, id, "trail:" .. tostring(why), face) end
  local dist, soRoom = nil, nil
  if so then
    -- (69c) a standoff: back to the nearest wider spot on the trace, or stand as before
    dist, soRoom = VEH.boStandoffTarget(k, tr)
    if not dist then return VEH.boSkip(c, id, "standoff:" .. tostring(soRoom), face) end
  elseif dir then
    dist = min(B.DIR_D * (1 + (retry or 1) / 2 - 0.5), s0 - st.dims.rear - B.RAY_MARGIN)
    if dist < B.DIR_MIN then return VEH.boSkip(c, id, "no_path", face) end
  else
    dist = min(B.D_MAX, B.FACE_NEED - face, s0 - st.dims.rear - B.RAY_MARGIN)
  end
  if dist < B.D_MIN then return VEH.boSkip(c, id, "no_path", face) end
  -- (the grade and the grip hold BO.V_MAX and stop it within half the plan, 0.4.4 P1i 4b)
  local a0 = VEH.boAStop(nil, VEH.boGrade(s0, dist))
  if a0 < B.A_NET_MIN or B.V_MAX * B.V_MAX / (2 * a0) > dist / 2 then return VEH.boSkip(c, id, "grip", face) end
  st.boA = a0
  local rear, rid = VEH.boRearTraffic(dist, k, id)
  if rear then return VEH.boSkip(c, id, rear .. ":" .. tostring(rid), face) end
  if not VEH.boRays(k, dist) then return VEH.boSkip(c, id, "rear_static", face) end
  st.bo = {phase = "select", id = id, d = dist, back = 0, backI = 0, s0 = s0, off = 0, t0 = st.t, tp = st.t,
    face0 = face, gmode = VEH.boGmode(), obsS0 = st.obsStopS ~= nil, hard0 = st.obsHard == true, aEff = a0, so = so or nil,
    dir = dir or nil}
  st.boRet = {id = id, gen = tr.gen, n = retry or 0}
  c.send("backoff", st.runId, {phase = "start", id = id, why = so and "standoff" or dir and "stuck" or "faceoff", d = round2(dist),
    gap = round2(face), rear = "clear", gmode = st.bo.gmode, retry = retry,
    room = soRoom and round2(soRoom) or nil})
end

-- The back-off ends (why; rear: what blocked the rear; x: more numbers for
-- the log): the brakes hold until it stands. The stop's fields: d (driven),
-- gap, rear, gmode, v (the backwards speed now), vhi (the highest), gear.
function VEH.boStop(c, pr, why, rear, x)
  local bo = st.bo
  if bo.phase == "stop" or bo.phase == "fwd" or bo.phase == "held" then return end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[bo.id]
  bo.phase, bo.tp = "stop", st.t
  local rec = {phase = "stop", id = bo.id, why = why, d = round2(bo.back), drift = round2(bo.off or 0),
    gap = num(VEH.boFace(tr)) and round2(VEH.boFace(tr)) or nil, rear = rear or "clear", gmode = bo.gmode,
    v = round2(bo.v or 0), vhi = round2(bo.vHi or 0), gear = electric("gearIndex")}
  for key, val in pairs(x or {}) do rec[key] = num(val) and round2(val) or val end
  c.send("backoff", st.runId, rec)
end

-- The pedals (throttle, brake) for a reverse drive and a brake in the gear
-- mode now: the arcade gearbox swaps them in R (the reverse pedal is the
-- brake), and a brake there keeps a trace (BO.ARC_EPS) on the reverse pedal
-- so the arcade logic never shifts forwards on it (throttle with no brake,
-- vehicleController's arcade shift); the arcade out of R drives nothing
-- (its auto brake and the parking brake hold).
function VEH.boPedals(arcade, gear, drive, brake)
  if arcade and num(gear) and gear < 0 then
    if brake > 0 then return brake, max(drive, VEH.BO.ARC_EPS) end
    return 0, drive
  end
  if arcade then return 0, 0 end
  return drive, brake
end

-- The checks of a back-off that drives (select / back): a stop when one fails.
function VEH.boChecks(c, k, pr, bo, gmode, gear, shifting, back, dt, aP)
  local B = VEH.BO
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[bo.id]
  local rear, rid = VEH.boRearTraffic(0, k, bo.id, max(bo.d - bo.back, 0))
  local s0, off = VEH.boTraceProj(k)
  local cl = electric("clutch_input")
  if not pr or st.mode ~= "drive" or st.man then return VEH.boStop(c, pr, "state") end
  -- (a crossing stop or an emergency wins at once: the stop's full brake)
  if st.crossStop then return VEH.boStop(c, pr, "cross") end
  if VEH.boEmerg(aP, k.u) then return VEH.boStop(c, pr, "emergency") end
  if num(cl) and cl > B.CLUTCH_IN then return VEH.boStop(c, pr, "takeover", nil, {clutch = cl}) end
  if gmode ~= bo.gmode then return VEH.boStop(c, pr, "gear", nil, {gmode_now = gmode}) end
  if rear then return VEH.boStop(c, pr, rear, rear .. ":" .. tostring(rid)) end
  if not s0 or off > B.TRAIL_OFF then return VEH.boStop(c, pr, "trail", nil, {off = s0 and off or nil, trail = s0 and "off" or tostring(off)}) end
  if active() or st.pass then return VEH.boStop(c, pr, "plan") end
  if st.vehBrake and st.vehBrake.action == "brake" then return VEH.boStop(c, pr, "guard") end
  if bo.turn then
    if st.laneL and st.laneL.meetOnc then return VEH.boStop(c, pr, "other_moves") end
  elseif not tr or (tr.speed or 0) > B.ONC_V then
    return VEH.boStop(c, pr, "other_moves")
  end
  -- (a margin under BO.V_MAX; a speed rising under a hard brake stops at once, 0.4.4 P1i 4b, 4d)
  if back > B.V_STOP then return VEH.boStop(c, pr, "speed") end
  if VEH.boRunaway(bo, back, max(dt or 0, 0)) then return VEH.boStop(c, pr, "runaway") end
  -- (0.4.19 review: a standoff's reverse to up to SO_MAX m at BO.V needs the time for that way, not only BACK_S)
  if st.t - bo.t0 > (bo.so and max(B.BACK_S, bo.d / B.V + B.BACK_S) or B.BACK_S) then
    return VEH.boStop(c, pr, "time")
  end
  -- (the plan's limit holds the stop too: the stopping distance at the back-off's
  -- deceleration on the grade, VEH.boAStop, and one frame; 0.4.4 P1i 4a)
  local a = VEH.boAStop(bo, VEH.boGrade())
  bo.aEff, st.boA = a, max(a, B.A_NET_MIN)
  if a < B.A_NET_MIN then return VEH.boStop(c, pr, "grip", nil, {a = a}) end
  if bo.back + back * back / (2 * a) + back * max(dt or 0, 0) >= bo.d then
    return VEH.boStop(c, pr, "done")
  end
  if not bo.turn and not bo.so and not bo.dir and (VEH.boFace(tr) or 0) >= B.FACE_NEED then return VEH.boStop(c, pr, "gap") end
  if bo.phase ~= "back" then return end
  -- (R engaged, no shift under way: a gear change mid-back brakes)
  if not (num(gear) and gear < 0) or shifting then
    return VEH.boStop(c, pr, "gear", nil, {shifting = shifting and 1 or 0})
  end
  if st.t >= (bo.rayT or 0) then
    bo.rayT = st.t + B.RECHECK_S
    local okR, at = VEH.boRays(k, max(bo.d - bo.back, 0))
    if not okR then return VEH.boStop(c, pr, "ray", nil, {at = at}) end
  end
end

-- One frame: nil when no back-off drives, else steer, throttle, brake,
-- parking brake (the writes; C.gate's reverse guard is not applied).
function VEH.backoffStep(c, k, pr, dt, aP)
  if not st.bo then
    if pr and k.u > 0.5 then VEH.boTraceStep(k, pr) end
    -- (the forwards way after a back-off: the next one only past it, VEH.BO)
    -- (the net way: backwards counts against it, 0.4.4 P1i 4c: +1 / -1 m
    -- alternating cleared the lock)
    if st.boFwdNeed then
      st.boFwd = (st.boFwd or 0) + (num(k.u) and k.u or 0) * dt
      if st.boFwd >= st.boFwdNeed then st.boFwdNeed, st.boFwd, st.boRet = nil, nil, nil end
    end
    if pr and st.path and st.dims then VEH.boDecide(c, k, pr, dt, aP) end
    if not st.bo then return nil end
  end
  local B, bo = VEH.BO, st.bo
  -- (the gear mode now: fearless_vgear may fall back to the arcade meanwhile)
  local gmode = VEH.boGmode()
  local arcade = gmode ~= "own" and gmode ~= "auto"
  local gear, shifting = electric("gearIndex"), electric("isShifting") == true
  local back = max(-k.u, 0)
  -- the travel: the integrated speed or the way back along the trace,
  -- whichever is longer; the drift: the largest offset off the trace
  bo.backI = (bo.backI or 0) + back * dt
  local sNow, offNow = VEH.boTraceProj(k)
  bo.back = max(bo.backI, sNow and num(bo.s0) and bo.s0 - sNow or 0)
  if sNow then bo.off = max(bo.off or 0, offNow) end
  bo.v = back
  bo.vHi = max(bo.vHi or 0, back)
  if bo.phase == "select" and num(gear) and gear < 0 and not shifting then
    bo.phase, bo.tp, bo.rayT = "back", st.t, st.t
  end
  if bo.phase == "back" then VEH.boBrakeLearn(bo, back, VEH.boGrade(), dt) end
  if bo.phase == "select" or bo.phase == "back" then
    VEH.boChecks(c, k, pr, bo, gmode, gear, shifting, back, dt, aP)
  end
  if bo.phase == "select" and st.t - bo.tp > B.SEL_S then VEH.boStop(c, pr, "no_reverse") end
  if bo.phase == "stop" then
    if k.speed < B.STOP_V then bo.still = (bo.still or 0) + dt else bo.still = 0 end
    if bo.still >= B.STOP_HOLD and not arcade and not bo.fwdDone then
      bo.phase, bo.tp = "fwd", st.t
    elseif bo.still >= B.STOP_HOLD then
      -- the trace ahead of the car now is dropped (it is driven again)
      local tr, s0 = st.boTrace or {}, VEH.boTraceProj(k)
      if s0 then
        local acc = 0
        for i = 2, #tr do
          acc = acc + sqrt((tr[i].x - tr[i - 1].x) ^ 2 + (tr[i].y - tr[i - 1].y) ^ 2)
          if acc > s0 + 1e-6 then
            for j = #tr, i, -1 do tr[j] = nil end
            break
          end
        end
      end
      -- standing: the planners decide from the standstill (VEH.boHold) on a
      -- picture newer than now (VEH.planPic)
      bo.phase, bo.tp = "settle", st.t
      bo.picT = st.traffic and num(st.traffic.clock) and st.traffic.clock or -math.huge
      return 0, 0, arcade and 0 or 0.5, 1
    end
    local t, b = VEH.boPedals(arcade, gear, 0, 1)
    return 0, t, b, 1
  end
  if bo.phase == "settle" then
    if bo.turn then
      bo.turn.backoffDone, st.bo = true, nil
      c.send("backoff", st.runId, {phase = "end", why = "turn_room", d = round2(bo.back), drift = round2(bo.off or 0)})
      return 0, 0, arcade and 0 or 0.5, 1
    end
    -- (held standing up to BO.SETTLE_S while the evader / pass planner
    -- decide from the standstill; a commit drives on at once)
    -- (not released on a bad picture: held standing, VEH.planPic)
    if active() or st.pass or (st.t - bo.tp >= B.SETTLE_S and not VEH.picHold()) then
      st.bo, st.boPicT = nil, bo.picT
      st.boFwdNeed, st.boFwd = bo.back + B.FWD_FREE, 0
      -- (the retry's clock: standing since now, both cars, VEH.boDecide)
      st.boEndT, st.boStand, st.boOnc = st.t, 0, nil
      c.send("backoff", st.runId, {phase = "end", id = bo.id, d = round2(bo.back), drift = round2(bo.off or 0)})
      return nil
    end
    return 0, 0, arcade and 0 or 0.5, 1
  end
  if bo.phase == "fwd" then
    -- (held until a forward gear is in; never driven in R; the arcade picks the direction itself)
    if arcade or (num(gear) and gear >= 1 and not shifting) then
      bo.phase, bo.still, bo.fwdDone = "stop", B.STOP_HOLD, true
    elseif st.t - bo.tp > B.FWD_S then
      -- (no forward gear: neutral, standing on the brakes until the run ends)
      bo.phase = "held"
      local vg = VG()
      if vg and vg.neutral then vg.neutral(st.runId) end
      c.send("backoff", st.runId, {phase = "stuck", id = bo.id, why = "no_forward", gmode = gmode,
        gear = num(gear) and gear or tostring(gear)})
    end
    return 0, 0, arcade and 0 or 0.5, 1
  end
  if bo.phase == "held" then
    local t, b = VEH.boPedals(arcade, gear, 0, 1)
    return 0, t, b, 1
  end
  if bo.phase == "select" then return 0, 0, arcade and B.SEL_BRAKE or 0.5, arcade and 0 or 1 end
  -- back: pure pursuit on the trace behind the rear axle (the same circle
  -- backwards); the speed held at BO.V, ramped down to the end, braked past
  -- the target and hard past BO.V_BRAKE (Codex P1b review #4: a cut drive
  -- alone let a downhill reach 2.47 m/s; over BO.V_MAX it stops, above)
  local tp = VEH.boTraceAt(k, B.LOOK)
  local kap = C.pursuit({x = k.rx, y = k.ry, fx = k.fx, fy = k.fy}, tp.x, tp.y)
  local steer = clamp(kap / max(st.G0, 1e-3), -B.STEER_MAX, B.STEER_MAX)
  local rem = bo.d - bo.back
  local vt = min(B.V, sqrt(2 * B.A_END * max(rem, 0)) + 0.2)
  local over = back - vt
  local drive = (back < B.V_BRAKE and over < 0.05) and clamp(0.12 - 0.25 * over, 0, 0.3) or 0
  local brake = over > 0.1 and clamp(0.2 + 1.5 * (over - 0.1), 0, 1) or 0
  if back > B.V_BRAKE then brake = max(brake, clamp(0.5 + 2 * (back - B.V_BRAKE), 0, 1)) end
  if brake > 0 then drive = 0 end
  bo.brkCmd = brake
  local t, b = VEH.boPedals(arcade, gear, drive, brake)
  return steer, t, b, 0
end

-- While the back-off wants reverse (fearless_vgear obs.reverse): only while
-- it selects and drives (a stop never asks for R, Codex P1b review #7).
function VEH.boReverse() return st.bo ~= nil and (st.bo.phase == "select" or st.bo.phase == "back") end

-- (0.4.10 39c, docs/learning-plan.md 2.7 / L2b) One logged, scored sample
-- per narrow meeting with an oncoming car: event "meet_sample", sent once
-- when the car is passed (VEH.meetPassed) or the meeting is lost for
-- MEET_SAMPLE_LOST s. Flat fields (brain.acceptance.meets reads them):
--   id          the oncoming car's track id
--   hw          the road's half-width given (the path's, m)
--   probed_w    the road's width as driven beside the meeting: hw + the own
--               side's widest outer bound + the own half-width (a probed
--               shoulder strip's widening included, m)
--   strip       an accepted shoulder strip was in use (bool)
--   own_w, onc_w   the bodies' widths (m)
--   v0, onc_v0  the speeds when first seen (m/s)
--   d0          the distance along the road when first seen (m)
--   rcl         the road's surface class (the edge run's), nil unknown
--   decision    drive | slow (the own speed fell under MEET_SLOW_F x v0) |
--               stop (a narrow stop made) | standoff_pass (squeezed past
--               after a standoff, or driven on once the guard let a
--               standing car go, VEH.guardStanding) | reverse (a back-off
--               for that car)
--   contact     the bodies' gap (gap_min) reached 0 while beside (bool)
--   gap_min     the least body gap while beside (m; nil: never beside): the
--               bodies' quads with both cars' yaw (EV.quadGap, as
--               VEH.standMeasure), gap_c where no quad was read
--   gap_c       the least lateral gap of the centres while beside, less the
--               half-widths (the pre-(a) gap_min; m)
--   dmg         the own damage's rise over the meeting (VEH.damageNow; nil
--               unknown); contact_dmg: dmg >= MEET_DMG (a real contact)
--   holds       the oncoming car held its lane (VEH.meetHolds) at the
--               closest approach (the least |lon| within MEET_NEAR_LON)
--   own_off, onc_off   at the closest approach: the least distance of the
--               own body's corners from the divider (the centre without one,
--               VEH.divAt) on the own side, and of the oncoming body's on its
--               side (m, < 0: over it); on a straight own_off + onc_off is
--               about the gap, own_off the own car's share (VEH.meetOffs)
--   v_min       the least own speed in the meeting (m/s)
--   bind, bsrc, bcap   what set the own speed at v_min: the last limit
--               that bound (VEH.meetBind) within MEET_BIND_S before it (the
--               car's least speed lags the plan: under a cap the plan reads
--               "none", its ramp up from the car's speed), else "none"; its
--               source and the binding cap's speed (m/s)
--   k_fgap, k_fastv, k_nmeet, k_stoff   the knobs in force when the meeting
--               started: style.meetFreeGap, meetFastV, narrowMeet and
--               the applied standoff threshold
--   k_fgap_t    the tuned free gap in shadow (nil without a tuned value;
--               self-tune (c), docs/self-tune-plan.md 9)
--   wait_s      the own standing time in the meeting (s)
--   standoff_s  the time both stood (s)
--   stop_room, stop_need   the narrow stop's room and need when one was made
--   outcome     passed (its rear behind the own rear: the side by side
--               phase in gap_min) | lost | run_end (open at the run's end)
--   dur         s from first seen to the sample
--   explore, act1, rule, lost, hit   (q109) data mode's draw (VEH.exploreDraw: false = "rule", else
--               {u, act = slow | go, p, m}; nil outside data mode); the first act (the first dec's);
--               the most cautious act the rules would have chosen in the meeting (stop | slow | go);
--               s lost against v0 (the integral of 1 - v / max(v0, 1), at least 0); the own damage rose
--               by MEET_DMG while the bodies were within MEET_HIT_GAP of the car
-- A back-off for the car keeps its meeting's sample open (the outcome
-- after the final pass, 39c review 6).
VEH.MEET_SAMPLE_LOST = 3 -- s without the meeting, its stop or squeeze: the sample is sent as lost
VEH.MEET_SLOW_F = 0.8    -- the own speed under this x v0 in a meeting: decision "slow"
VEH.MEET_DMG = VEH.HIT_DAMAGE -- the own damage's rise in a meeting that is a contact (contact_dmg)
VEH.MEET_HIT_LON = 1     -- m beyond the side by side range along the own heading: the bodies' gap read for hit
VEH.MEET_HIT_GAP = 0.3   -- m: a damage rise within this body gap to the car is a hit on it (meet_sample hit)
VEH.MEET_NEAR_LON = 15   -- m along the own heading: the closest approach is read within it
VEH.MEET_BIND_S = 2      -- s: a limit that bound this recently is the one behind the meeting's least speed
VEH.DEC_WHY_S = 1        -- s between reason-only decision changes

function VEH.meetDecision(c, id, r, k, tr, pr, standing)
  if not (type(c) == "table" and c.send) then return end
  local ns, cap, m = st.narrowStop, st.meetCap, st.laneMeet
  ns = ns and ns.id == id and ns or nil
  cap = cap and cap.id == id and cap or nil
  local act, why = "go", "free"
  if ns then
    act, why = "stop", "narrow_stop"
  elseif st.bo and st.bo.id == id then
    act, why = "stop", "backoff"
  elseif st.guardStand and st.guardStand.id == id and st.vehBrake then
    act, why = "stop", "veh_guard"
  elseif cap then
    act, why = "slow", cap.src and "cap_" .. cap.src or "cap"
  end
  -- (q109) the rule's act now, and the most cautious one of the meeting (meet_sample's rule)
  local rule = VEH.meetRule(id, r.gen)
  if rule and (r.rule == nil or VEH.RULE_RANK[rule] > VEH.RULE_RANK[r.rule]) then r.rule = rule end
  if act == r.act and (why == r.why or st.t - r.decT < VEH.DEC_WHY_S) then return end
  r.seq, r.act, r.why, r.decT = r.seq + 1, act, why, st.t
  r.act1 = r.act1 or act

  local n2 = VEH.n2
  local gap = tr and tr.ds
  if m and m.id == id then gap = m.gap end
  local x = {v = n2(k.speed), onc_v = n2(tr and tr.speed), d = n2(gap),
    hw = n2(pr and pr.hw), own_w = n2(r.own_w), onc_w = n2(tr and tr.wid),
    strip = r.strip and 1 or 0, holds = r.holds ~= nil and (r.holds and 1 or 0) or nil,
    cap = n2(cap and cap.v), capGap = n2(cap and cap.gap), room = n2(ns and ns.room), need = n2(ns and ns.need),
    standing = standing and 1 or 0, oncStill = tr and num(tr.stillFor) and (tr.stillFor > 0 and 1 or 0) or nil,
    k_fgap = n2(r.k_fgap), k_nmeet = n2(r.k_nmeet), k_fastv = n2(r.k_fastv)}
  c.send("dec", st.runId, {dv = 1, kind = "meet", fv = 1, did = r.did, seq = r.seq,
    tgt = id, gen = r.gen, act = act, why = why, x = x, explore = r.explore, rule = rule, level = r.level})
end

function VEH.meetSampleStep(c, k, pr)
  local d, m = st.dims, st.laneMeet
  local tracks = st.traffic and st.traffic.tracks or {}
  if not (d and k and num(k.speed)) then return end
  -- (q86) The previous observation's meeting can belong to a replaced track.
  if m and m.gen ~= nil and m.gen ~= VEH.trackGen(m.id) then m = nil end
  st.meetRecs = st.meetRecs or {}
  local recs = st.meetRecs
  local ns, sq = st.narrowStop, st.narrowSqueeze
  -- (a car sampled stays done while its meeting lingers: one line per meeting)
  st.meetDone = st.meetDone or {}
  local done = st.meetDone
  for id, last in pairs(done) do
    local tr = tracks[id]
    if tr and tr.gen ~= last.gen then done[id] = nil
    elseif m and m.id == id then last.t = st.t
    elseif st.t - last.t >= VEH.MEET_SAMPLE_LOST then done[id] = nil end
  end
  if m and m.narrow and m.class == "oncoming" and m.id ~= nil and not done[m.id] then
    local tr = tracks[m.id]
    local gen = VEH.trackGen(m.id)
    local previous = recs[m.id]
    if not previous or (tr and gen ~= previous.gen) then
      if previous then VEH.meetSampleSend(c, m.id, previous, "lost") end
      local sty, dmg0 = VEH.style(), VEH.damageNow()
      st.meetDecisionN = (st.meetDecisionN or 0) + 1
      recs[m.id] = {did = "m" .. st.meetDecisionN, seq = 0, gen = gen, explore = VEH.meetExplore(m.id, gen),
        level = st.level, t0 = st.t, seen = st.t, hw = pr and pr.hw, own_w = 2 * d.halfWidth,
        onc_w = tr and num(tr.wid) and tr.wid or nil, v0 = k.speed, onc_v0 = tr and tr.speed,
        d0 = num(m.gap) and m.gap or (tr and tr.ds), rcl = st.edgeRun and st.edgeRun.roadCls or nil,
        v_min = k.speed, wait_s = 0, standoff_s = 0, strip = false, dmg0 = dmg0, dmg = dmg0 and 0 or nil, lost = 0,
        k_fgap = sty.meetFreeGap, k_fgap_t = st.tune and st.tune.tuned and st.tune.tuned.meet_free_gap,
        k_fastv = sty.meetFastV, k_nmeet = sty.narrowMeet, k_stoff = VEH.tuned("standoff_s", VEH.STANDOFF_S)}
      if dmg0 then recs[m.id].hit = false end -- (q109 hit: nil while the damage is unknown)
    end
  end
  local dmgNow = VEH.damageNow()
  local dt = st.sampleT and st.t - st.sampleT or 0
  st.sampleT = st.t
  for id, r in pairs(recs) do
    local tr = tracks[id]
    local live = (m and m.id == id) or (ns and ns.id == id) or (sq and sq.id == id) or (st.bo and st.bo.id == id)
    if live then r.seen = st.t end
    -- (self-tune (a)) the last limit that bound (VEH.meetBind, not "none"):
    -- the car's least speed lags it (under a cap the plan's label at the car
    -- is the ramp up from the car's own speed, "none"), so v_min takes the
    -- one that bound within MEET_BIND_S before it
    local b, bs, bc = VEH.meetBind(id)
    if b ~= "none" then r.lb, r.lbs, r.lbc, r.lbt = b, bs, bc, st.t end
    if r.bind == nil or k.speed < r.v_min then
      r.v_min = k.speed
      if r.lbt and st.t - r.lbt <= VEH.MEET_BIND_S then
        r.bind, r.bsrc, r.bcap = r.lb, r.lbs, r.lbc
      else
        r.bind, r.bsrc, r.bcap = "none", nil, nil
      end
    end
    local dmgWas = r.dmg or 0
    if num(dmgNow) and num(r.dmg0) then r.dmg = max(dmgWas, dmgNow - r.dmg0) end
    local touch = false
    local standing = k.speed < VEH.BO.STAND_V
    if standing then r.wait_s = r.wait_s + dt end
    -- (q109) the time lost against the speed at first sight: the integral of 1 - v / max(v0, 1)
    if r.lostT then r.lost = r.lost + (st.t - r.lostT) * (1 - k.speed / max(r.v0, 1)) end
    r.lostT = st.t
    if standing and tr and num(tr.stillFor) and tr.stillFor > 0 then r.standoff_s = r.standoff_s + dt end
    if ns and ns.id == id and not r.stop then r.stop, r.stop_room, r.stop_need = true, ns.room, ns.need end
    if sq and sq.id == id and sq.standoff then r.standoffPass = true end
    if st.guardStand and st.guardStand.id == id and st.vehBrake == nil then r.standoffPass = true end
    if st.bo and st.bo.id == id then r.reverse = true end
    if st.meetLane and st.meetLane.id == id and st.meetLane.strip then r.strip = true end
    if tr and num(tr.x) and num(tr.y) and num(k.x) and num(k.fx) then
      local dx, dy = tr.x - k.x, tr.y - k.y
      local lon, lat = dx * k.fx + dy * k.fy, abs(dx * k.fy - dy * k.fx)
      local wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID
      local len = num(tr.len) and tr.len or 4.5
      local reach = (d.front + d.rear + len) / 2
      if abs(lon) < reach + VEH.MEET_HIT_LON then
        -- (q109) hit: the bodies now (their quads: a nose to nose contact has no side by side phase)
        local own = num(k.rx) and num(k.ry) and EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)
        local box = own and num(tr.byaw)
          and EV.corners(tr.x, tr.y, math.cos(tr.byaw), math.sin(tr.byaw), len / 2, len / 2, wid / 2)
        touch = (box and EV.quadGap(own, box) or lat - d.halfWidth - wid / 2) < VEH.MEET_HIT_GAP
      end
      if abs(lon) < reach then
        local gap = lat - d.halfWidth - wid / 2
        r.gap_c = r.gap_c and min(r.gap_c, gap) or gap
        -- (self-tune (a)) the bodies' quads, both cars' yaw (as VEH.standMeasure)
        if num(tr.byaw) and num(k.rx) and num(k.ry) then
          local own = EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)
          local box = EV.corners(tr.x, tr.y, math.cos(tr.byaw), math.sin(tr.byaw), len / 2, len / 2, wid / 2)
          local gq = EV.quadGap(own, box)
          r.gapQ = r.gapQ and min(r.gapQ, gq) or gq
        end
      end
      -- (self-tune (a)) the closest approach: holds and the offsets from the divider
      if abs(lon) < (r.lonMin or VEH.MEET_NEAR_LON) then
        r.lonMin = abs(lon)
        r.holds = VEH.meetHolds(tr) and true or false
        r.own_off, r.onc_off = VEH.meetOffs(k, d, tr)
      end
      local q = st.path and VEH.sampleNear(st.path, tr.x, tr.y)
      local ob = q and (st.rhd and num(q.blo) and -q.blo or (not st.rhd and q.bhi)) or nil
      if num(ob) and num(r.hw) then r.probed_w = max(r.probed_w or 0, r.hw + ob + d.halfWidth) end
    end
    -- (q109) only the damage that rose beside THAT car (this observation or the one before) counts as a hit on it
    if touch or r.touch then r.hitDmg = (r.hitDmg or 0) + (r.dmg or 0) - dmgWas end
    r.touch = touch
    if r.hit == false and (r.hitDmg or 0) >= VEH.MEET_DMG then r.hit = true end
    VEH.meetDecision(c, id, r, k, tr, pr, standing)
    -- (review 5) passed once fully past: its rear behind the own rear
    local passed = pr ~= nil and VEH.meetPassed(tr, pr, true)
    if passed or (not live and st.t - r.seen >= VEH.MEET_SAMPLE_LOST) then
      recs[id], done[id] = nil, {t = st.t, gen = r.gen}
      VEH.meetSampleSend(c, id, r, passed and "passed" or "lost")
    end
  end
end

-- (self-tune (a), docs/self-tune-plan.md 9.1) What set the own speed now,
-- for a meeting with car id, read from what the speed logic used (the
-- plan's lim at the car, st.plan; the caps laneCapsStep stored): bind
-- veh_guard (the vehicle guard brakes or waits, st.vehBrake; bsrc its
-- action) | backoff (a back-off for that car) | narrow_stop (the profile's
-- end is a narrow stop that binds, st.narrowStop.bind; bsrc "other":
-- another car's) | lead (the end or comfort target of a car ahead, lim
-- "vehicle") | meet_cap (a lane cap with a meeting cap, st.meetCap: bsrc
-- its source, VEH.laneCapsStep: gap | gap_lo | narrow | verge | squeeze, or
-- "other" for another car's) | lane_slow (the late way in's cap,
-- st.laneSlow, lower than a meeting cap) | lane (another range cap) | bend
-- (bsrc: curve, crest, turn, turn_room, corner_wait) | none (no limit below
-- the top speed: none, reach) | the plan's lim as it is (passage,
-- obstacle, ...). Returns bind, bsrc, bcap (the binding cap's speed, m/s).
function VEH.meetBind(id)
  if st.vehBrake then return "veh_guard", st.vehBrake.action end
  if st.bo and st.bo.id == id then return "backoff" end
  local p = st.plan
  local lim = p and p.lim
  local ns, mc, sl = st.narrowStop, st.meetCap, st.laneSlow
  if lim == "vehicle" then
    if ns and ns.bind then return "narrow_stop", ns.id ~= id and "other" or nil end
    return "lead"
  end
  if lim == "lane" then
    local mv = mc and num(mc.v) and mc.v or nil
    if sl and num(sl.vc) and not (mv and mv <= sl.vc) then return "lane_slow", sl.id ~= id and "other" or nil, sl.vc end
    if mv then return "meet_cap", mc.id == id and mc.src or "other", mv end
    return "lane"
  end
  if lim == "curve" or lim == "crest" or lim == "turn" or lim == "turn_room" or lim == "corner_wait" then
    return "bend", lim
  end
  if lim == nil or lim == "none" or lim == "reach" then return "none" end
  return lim
end

-- (self-tune (a)) The divider's offset from the road centre at path sample
-- p (VEH.divOver's divider: fearless/lanes divider; the centre on a narrow
-- sample or without lane counts).
function VEH.divAt(p, rhd)
  if p.narrow or not (num(p.hw) and p.hw > 0) then return 0 end
  return LN.divider(p.lf, p.lb, min(p.hw, LN.hwMax(p)), rhd) or 0
end

-- (self-tune (a)) meet_sample's own_off, onc_off: the least distance (m)
-- of the own body's corners (k, dims d) from the divider on the own side,
-- and of track tr's body corners (its yaw) on the other side, on st.path
-- (< 0: over the divider). nil, nil without the path, the pose or a yaw.
function VEH.meetOffs(k, d, tr)
  local path = st.path
  if not (path and path.pts and num(k.rx) and num(k.ry) and num(k.fx) and num(k.fy) and num(tr.x) and num(tr.y)
    and num(tr.byaw)) then
    return nil, nil
  end
  local rhd = st.rhd == true
  local sg = rhd and -1 or 1 -- the own side's sign of an offset from the centre
  local function side(q, z, sgn)
    local best = nil
    for _, cn in ipairs(q) do
      local pq = P.project(path, cn.x, cn.y, nil, z)
      local p = pq and path.pts[pq.i]
      if not (p and num(pq.lat)) then return nil end
      local dv = devAt(path, pq)
      if not num(dv) then return nil end
      local o = sgn * (pq.lat + dv - VEH.divAt(p, rhd))
      best = best and min(best, o) or o
    end
    return best
  end
  local hl = (num(tr.len) and tr.len or 4.5) / 2
  local wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID
  local own = EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)
  local box = EV.corners(tr.x, tr.y, math.cos(tr.byaw), math.sin(tr.byaw), hl, hl, wid / 2)
  return side(own, k.z, sg), side(box, tr.z or k.z, -sg)
end

-- One meet_sample line (VEH.meetSampleStep's fields) of record r.
function VEH.meetSampleSend(c, id, r, outcome)
  local dec = r.reverse and "reverse" or r.standoffPass and "standoff_pass" or r.stop and "stop"
    or (num(r.v0) and r.v_min < VEH.MEET_SLOW_F * r.v0) and "slow" or "drive"
  local function r2(x) return num(x) and round2(x) or nil end
  local gmin = r.gapQ or r.gap_c
  if type(c) == "table" and c.send then
    c.send("meet_sample", st.runId, {id = id, did = r.did, hw = r2(r.hw), probed_w = r2(r.probed_w), strip = r.strip,
      own_w = r2(r.own_w), onc_w = r2(r.onc_w), v0 = r2(r.v0), onc_v0 = r2(r.onc_v0), d0 = r2(r.d0), rcl = r.rcl,
      decision = dec, contact = gmin ~= nil and gmin <= 0, gap_min = r2(gmin), gap_c = r2(r.gap_c),
      dmg = r2(r.dmg), contact_dmg = num(r.dmg) and r.dmg >= VEH.MEET_DMG or nil, holds = r.holds,
      own_off = r2(r.own_off), onc_off = r2(r.onc_off), v_min = r2(r.v_min), bind = r.bind, bsrc = r.bsrc,
      bcap = r2(r.bcap), k_fgap = r2(r.k_fgap), k_fgap_t = r.k_fgap_t, k_fastv = r2(r.k_fastv), k_nmeet = r2(r.k_nmeet),
      k_stoff = r.k_stoff, wait_s = r2(r.wait_s), standoff_s = r2(r.standoff_s), stop_room = r2(r.stop_room),
      stop_need = r2(r.stop_need), outcome = outcome, dur = r2(st.t - r.t0),
      explore = r.explore, act1 = r.act1, rule = r.rule, lost = r2(max(r.lost or 0, 0)), hit = r.hit, level = r.level})
  end
end

-- (39c review 6) The samples still open at the run's end (M.stopped): sent
-- with outcome "run_end".
function VEH.meetSampleFlush(c)
  for id, r in pairs(st.meetRecs or {}) do VEH.meetSampleSend(c, id, r, "run_end") end
  st.meetRecs = {}
end

-- The narrow_stop log (0.4.3 5e item 5, VEH.leadStep): "made" when a stop
-- is made (room, need, near: the oncoming car's near side, blo / bhi on
-- the path beside that car), "released" when it ends (why: st.narrowWhy,
-- held s), and "squeeze" / "blocker" from st.narrowNote; made and released
-- carry VEH.stripGives' inputs (0.4.4 P1h: strip, the accepted strip's line
-- driven; blk, the blocked samples counted) where the step read them.
function VEH.narrowStopLog(c, old, new)
  local note = st.narrowNote
  st.narrowNote = nil
  local function at(id)
    local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
    local q = tr and num(tr.x) and num(tr.y) and st.path and VEH.sampleNear(st.path, tr.x, tr.y)
    return q and num(q.blo) and round2(q.blo) or nil, q and num(q.bhi) and round2(q.bhi) or nil
  end
  if old and old ~= new and not (new and new.id == old.id) then
    local pd = st.narrowPred
    c.send("narrow_stop", st.runId, {phase = "released", id = old.id, why = st.narrowWhy or "gone",
      held = round2(st.t - (old.t0 or st.t)), strip = pd and pd.strip, blk = pd and pd.blk,
      explore = old.explore})
  end
  if new and new ~= old and not (old and old.id == new.id) then
    local blo, bhi = at(new.id)
    local rec = {phase = "made", id = new.id, room = round2(new.room), need = round2(new.need),
      near = num(new.near) and round2(new.near) or nil, blo = blo, bhi = bhi, why = "room", strip = new.strip,
      blk = new.blk, explore = new.explore}
    -- (0.4.6: the own bound's terms at the room's limiting sample)
    for k2, v2 in pairs(new.terms or {}) do rec[k2] = v2 end
    c.send("narrow_stop", st.runId, rec)
  end
  if note then
    local blo, bhi = at(note.id)
    c.send("narrow_stop", st.runId, {phase = note.phase, id = note.id, room = num(note.room) and round2(note.room)
      or nil, need = round2(note.need), near = num(note.near) and round2(note.near) or nil, blo = blo, bhi = bhi,
      still = note.still, b1 = num(note.b1) and round2(note.b1) or nil,
      explore = VEH.meetExploreLog(note.id, VEH.trackGen(note.id))})
  end
  st.narrowWhy = nil
end

-- The narrow stretch ahead of path position pr for narrowStop: the first
-- narrow sample's s (from the rear axle on, up to meeting m's s +
-- NARROW_REACH; without m to the path's end) and the least own-side room
-- (VEH.narrowRoom) on the narrow samples there for dims d beside track tr
-- (firstOnly: the first sample alone), and the number of those samples
-- read as 0 for their block (blk, VEH.stripGives). nil, huge, 0 without
-- one. road: the
-- room on the road's own bound (narrowRoom road: a moving meeting's raised
-- inner bound and its shoulder left out, VEH.meetStep). With an accepted
-- shoulder strip (st.meetLane.strip, 0.4.2 9b B3) and meeting samples on
-- the path (p.meet) the room counts those alone (on their widened bounds,
-- a blocked one 0): a strip that fits gives B1's stop up. reachMin
-- (optional, path s): the search reaches at least this far (a held stop's
-- making reach, P1j). own (VEH.narrowCapFree's, a held stop's car that is
-- not the live meeting, Codex 0.4.6 re-check A2'): unless the accepted strip
-- is m's own, every narrow sample counts (not the other car's p.meet alone)
-- and one widened onto that strip (p.mwide) is read on the road's own bound
-- (p.mroad): another car's strip is not m's room. fit: the stop's fit test
-- (narrowRoom's fit: making, holding and releasing a narrow stop).
function VEH.narrowSpan(pr, m, d, tr, firstOnly, road, reachMin, own, fit)
  local reachS = m and m.s + VEH.LM.NARROW_REACH or math.huge
  if num(reachMin) then reachS = max(reachS, reachMin) end
  -- (the oncoming car's near side: its corners and the guard's uncertainty,
  -- the envelope the moving meeting's inner bound is made of, 0.4.2 review 2)
  local near = tr and num(tr.d) and VEH.meetEnv(tr, m, 0, 0, true) or nil
  local ml, onlyMeet = st.meetLane, false
  if own and not (ml and ml.strip and m and ml.id ~= m.id) then own = nil end
  if not road and not own and ml and ml.strip then
    for _, p in ipairs(st.path.pts) do
      if p.meet then onlyMeet = true break end
    end
  end
  local first, room, blk, at = nil, math.huge, 0, nil
  local zA, zZ = VEH.roomZone(pr)
  for _, p in ipairs(st.path.pts) do
    if p.s > reachS or (firstOnly and first) then break end
    if p.narrow and p.s >= pr.s - d.rear then
      first = first or p.s
      if (p.meet or not onlyMeet) and not (zA and (p.s < zA or p.s > zZ)) then
        local r = VEH.narrowRoom(p, d.halfWidth, near, road, zA ~= nil, own, fit)
        if r < room or not at then at = p end
        room = min(room, r)
        -- (the samples narrowRoom reads as 0 for their block)
        if p.blocked and not (road and num(p.mroad)) and not (zA and not p.meet) then blk = blk + 1 end
      end
    end
  end
  -- (0.4.6: the sample whose room is the least, for the made event's
  -- bound terms, VEH.narrowTerms; with the zone's open flag)
  if at then at = {p = at, open = zA ~= nil} end
  return first, room, near, blk, at
end

-- How far ahead (m, rear axle) the car stops for meeting m at v m/s on a
-- narrow road (narrowStop): standing style.minGap before the oncoming car
-- by the time it arrives, braking evenly: the gap to its front less the
-- car's front and minGap, times v / (v + 2 vO) (the even stop's mean speed
-- is v / 2). The meeting point itself (v / (v + vO)) is where they meet at
-- constant speeds: a stop there is reached when the other car is.
-- Never nearer than minGap + MEET_STOP_PAD to its front at the decision
-- (0.4.3 L2: a van stopping too stood 0.1 m from the own nose; a pad on the
-- arrival's gap too stopped the meetings over a shoulder strip 3 m early,
-- and their strips no longer reached the meeting).
function VEH.meetStopAhead(m, v)
  local d = st.dims
  local room = (num(m.gap) and m.gap or 0) - (num(m.len) and m.len or 4.5) / 2 - d.front - VEH.style().minGap
  local vO = num(m.vO) and max(m.vO, 0) or 0
  return min(max(0, room) * v / max(v + 2 * vO, VEH.LM.CLOSE_MIN), max(0, room - VEH.MEET_STOP_PAD))
end

-- The farthest stop (rear axle s on the path of pr) for meeting m now:
-- minGap + MEET_STOP_PAD before the oncoming car's front (narrowStop's stop
-- before the narrow stretch is capped to it).
function VEH.meetStopMax(m, pr)
  local d = st.dims
  return pr.s + (num(m.gap) and m.gap or 0) - (num(m.len) and m.len or 4.5) / 2 - d.front - VEH.style().minGap
    - VEH.MEET_STOP_PAD
end

-- Is the oncoming car of track tr past the own car on path position pr:
-- its rear (the body's back end along its yaw) projected on st.path behind
-- the own front? (narrowStop's release, 0.4.3 L1) full: behind the own
-- rear instead (fully past: meet_sample's close, 0.4.10 39c review 5).
function VEH.meetPassed(tr, pr, full)
  if not (tr and num(tr.x) and num(tr.y) and st.path and st.dims) then return false end
  local yaw = num(tr.byaw) and tr.byaw or tr.myaw
  if not num(yaw) then return false end
  local h = (num(tr.len) and tr.len or 4.5) / 2
  local q = P.project(st.path, tr.x - math.cos(yaw) * h, tr.y - math.sin(yaw) * h, nil, tr.z)
  return q ~= nil and num(q.s) and q.s < pr.s + (full and -st.dims.rear or st.dims.front)
end

-- (q78) Own speed below which narrowRoom's fit reads the way in's block on the
-- road's own room (VEH.narrowEntryFit); the speed narrowStopFor last saw.
VEH.NARROW_ENTRY_V = 2 -- m/s
function VEH.narrowEntryFit()
  local v = st.narrowOwnV
  return st.narrowSlow ~= nil or st.narrowSqueeze ~= nil or (num(v) and v < VEH.NARROW_ENTRY_V)
end

-- The own side's room (m) at a narrow lane sample p for the car of half-
-- width hw meeting an oncoming car whose near side lies at lateral near
-- (narrowStop; VEH.meetEnv: its corners and uncertainty): from the car's
-- outer side on the accepted bound's edge (p.bhi + hw; rhd: p.blo - hw) to
-- near (without it the bounds' LANE_NARROW_CROSS over the centre); 0 on a
-- blocked sample (line: its corridor is closed), the 0.4.1 hw +
-- LANE_NARROW_CROSS without bounds. road: on the road's own bound where a
-- moving meeting's build kept it (p.mroad; such a sample's blocked mark is
-- the raised inner bound's, not the road's). open (the meeting zone's room,
-- VEH.roomZone): a blocked sample outside a moving meeting's stretch (no
-- p.meet: the lane entry's slide or the hug corridor's floor) is read on
-- its bounds, less the floor's LANE_MIN_W / 2 shift (0.4.3 5e: the entry
-- near the car blocked every meeting that came close). bare (narrowSpan's
-- own): a sample widened onto an accepted strip (p.mwide) on its road
-- bound p.mroad (its blocked mark kept). fit (the stop's fit test, 0.4.7
-- d2 fix 3): on a sample not blocked, the own side at least the road's own
-- room (VEH.fitSide: he - hw - TRACK_LOW up to a seen edge, no run extra):
-- the stop is for a lane that does not fit the car, not for a bound the
-- tracking allowance or the edge margin pinched (16:26: room 2.20-2.27 <
-- 2.32 beside a lane that fitted, ~2.45 on the road's own room). (0.4.8
-- N2) fit reads a sample blocked by its own margins (no meeting's stretch,
-- p.meet; not the open zone's) on the road's own room too: the block is the
-- corridor's (the divider's margin against an edge bound an extra margin
-- pinched), the oncoming car's near side replaces the divider here (drive
-- 3, 18:50:09: a 3.2 m lane, ex 0.65 at the edge, 14 blocked samples, room
-- 0 and a 1.4 s stop for a car in its own lane; meet judged the lane wide).
-- (0.4.8 N2 fix) Only a sample line marked closed by its margins alone
-- (p.blockMargin): a hard closure (the hard limits p.hlL / p.hlR, a kerb
-- face, the way in) stays 0 (a kerb-tightened bound 1.19 m read 2.80 against
-- a need of 2.32, the hard bound allowed 2.20); and the fit's own side never
-- passes the sample's hard limit on that side.
function VEH.narrowRoom(p, hw, near, road, open, bare, fit)
  local mroad = road and num(p.mroad) and p.mroad or nil
  local wide = bare and p.mwide and num(p.mroad) and p.mroad or nil
  local shift = 0
  local blkFit, corr = false, false
  if p.blocked and not mroad then
    if open and not p.meet then
      shift = LN.LANE_MIN_W / 2
    elseif fit and p.blockMargin and not p.meet and not wide then
      blkFit = true
    elseif fit and p.mneed and not wide then
      -- (0.4.10 39c) a sample the meeting's raised inner bound closed while
      -- the road's own corridor fits (meet.widen's p.mneed):
      -- the block is the moving meeting's wish (meetGap and the guard's
      -- growth beside the car), not the road's. Read on the road's own room
      -- like a margin's block: 5.2 m, two 2.1 m cars, room 0 stopped a
      -- meeting with 0.3 m to spare each side (game test 4.12. ge 240).
      -- Read on its road bound (p.mroad): the blocked corridor's own bounds
      -- lie at the raised inner bound (or a strip's widening, which
      -- VEH.stripGives' flow keeps deciding), not on the road
      if not num(p.mroad) then return 0 end
      blkFit, wide = true, p.mroad
    elseif fit and p.blockEntry and not p.mwide and VEH.narrowEntryFit() then
      -- (q78) the way in's block (line: the slide from the own d to the hug
      -- corridor does not fit in 2 m) on a car that stands or creeps (own
      -- speed < NARROW_ENTRY_V, or a slow pass / squeeze under way): the car
      -- standing at d -0.1 had the slide's block read as room 0 and the stop
      -- made again (the guard's go lasted 0.05 s, 7 stops in a row). Read on
      -- the road's own bound against the near side as the corridor's block;
      -- fitSide and the hard limit still cap the own side, a kerb stays short
      blkFit, wide, corr = true, num(p.mroad) and p.mroad or nil, p.blockCorr == true
    elseif fit and p.blockCorr and not p.blockEntry and not p.mwide then
      -- (0.4.12 game test 5.12., ge 395-404) a sample whose corridor the
      -- narrow divider closed (line / meet's p.blockCorr: meet.widen's
      -- closed corridor, or the own side's hard limit against the divider's
      -- bound): the divider (LANE_NARROW_CROSS) against the road's bound
      -- left 0.23 m < LANE_MIN_W on a 1.9 m half, as if the oncoming car
      -- filled its half, though its near side lay 2.5 m off the centre.
      -- Room 0 stopped the car from 37 m/s for 5.6 s while meetStep (on
      -- p.mroad) judged it to fit by 2 m. Read on the road bound (p.mroad,
      -- else the sample's own bound) against the near side as the 39c
      -- branch above; fitSide and the hard limit (hl below) cap the own
      -- side, so a kerb stays short, and a closure by the other side's hard
      -- limit or by the way in is no p.blockCorr: 0 as before
      blkFit, wide, corr = true, num(p.mroad) and p.mroad or nil, true
    else
      return 0
    end
  end
  local rhd = st.rhd == true
  if not num(near) then near = rhd and LN.LANE_NARROW_CROSS or -LN.LANE_NARROW_CROSS end
  if corr then
    -- (0.4.12 final check) the far bound is the nearer of the oncoming car's
    -- near side and the inner side's physical bound (a measured kerb or a
    -- hard limit between the car and it: p.fxL / p.hlL, the right side's on
    -- rhd): an island kerb 0.70 m off and the own kerb 1.25 m (1.95 m for a
    -- 2.0 m car) read 2.95 m against the near side 1.80 m across
    local ix, ih = p.fxL, p.hlL
    if rhd then ix, ih = p.fxR, p.hlR end
    local m = num(ix) and ix or nil
    if num(ih) then m = m and min(m, ih) or ih end
    if m then
      local e = m + hw + LN.TRACK_LOW
      if rhd then near = min(near, e) else near = max(near, -e) end
    end
  end
  local side = fit and (not p.blocked or blkFit) and VEH.fitSide(p, hw, rhd) or nil
  if blkFit and not side then return 0 end
  local hl = p.hlR
  if rhd then hl = p.hlL end
  if side and num(hl) then side = min(side, hl) end
  -- (0.4.12 review 1) a kerb or edge nearer than the car's half-width: its
  -- room before line's clamp to 0 (p.fxL / p.fxR, negative) bounds the
  -- fit, not the clamped 0 (a 2.0 m car, a kerb 0.2 m off the route and the
  -- oncoming car's near side 1.7 m: 1.9 m between them read 2.7 m and the
  -- stop was skipped). Not on a sample widened onto a probed shoulder
  local fx = p.fxR
  if rhd then fx = p.fxL end
  if not (fit and num(fx) and fx < 0 and not p.mwide) then fx = nil end
  if rhd then
    local lo = mroad or wide or p.blo
    if not num(lo) then return (num(p.hw) and p.hw or 3.5) + LN.LANE_NARROW_CROSS end
    if side then lo = min(lo, -side) end
    if fit and num(hl) then lo = max(lo, -hl) end
    if fx then lo = max(lo, -fx) end
    return near - (lo - hw) - shift
  end
  local hi = mroad or wide or p.bhi
  if not num(hi) then return (num(p.hw) and p.hw or 3.5) + LN.LANE_NARROW_CROSS end
  if side then hi = max(hi, side) end
  -- (0.4.10 39c review 1) the fit's room never past the hard limit, whichever
  -- source won (the road bound p.mroad of a meeting's block too)
  if fit and num(hl) then hi = min(hi, hl) end
  if fx then hi = min(hi, fx) end
  return hi + hw - near - shift
end

-- The road's own room on a lane sample p for the car centre of half-width
-- hw (narrowRoom's fit) on the left side (left true) or the right: the
-- narrowed half-width the bounds were built on (line sideMags' p.bhe) less
-- hw and TRACK_LOW, never beyond a seen physical edge on that side (Codex
-- review M3 of 0.4.7: a kerb left 2.20 m of 2.32, the map width 2.95): the
-- room to a kerb (line's p.frL / p.frR, line.room) and, where the edge
-- map has a bad record of that edge (a seen hazard, not an untested
-- edge's CENTRE cap), the edge probe's cap (p.bcpL / p.bcpR); nil without
-- bhe.
function VEH.fitSide(p, hw, left)
  if not (num(p.bhe) and num(hw)) then return nil end
  local side = max(0, p.bhe - hw - LN.TRACK_LOW)
  local fr, cp = p.frR, p.bcpR
  if left then fr, cp = p.frL, p.bcpL end
  if num(fr) then side = min(side, fr) end
  local map = st.edgeMap
  if num(cp) and map and num(p.x) and num(p.y) and num(p.tx) and num(p.ty) then
    local sg, rx, ry, dev = left and -1 or 1, p.ty, -p.tx, num(p.dev) and p.dev or 0
    local bx, by = p.x - dev * rx, p.y - dev * ry
    if EDGE.query(map, bx + sg * p.bhe * rx, by + sg * p.bhe * ry, sg * rx, sg * ry) == "bad" then
      side = min(side, cp)
    end
  end
  return side
end

-- The oncoming car of track tr on the own side (fearless/meet inner, plan
-- 8.3): its near corner (length and body yaw to the road), the guard's
-- uncertainty grown over the time to meeting m (at the car's speed, at most
-- style.guardHorizon; none without m) and gap + hw (meetStep's inner bound:
-- style.meetGap and the own half-width; B1's room and stop, narrowSpan: 0,
-- 0); its width with both cars' mirrors (traffic MIRROR_PAD). One envelope
-- for both: B1's room from the sides alone let a long car at an angle
-- reach 0.3 m into the own car's place (0.4.2 review 2). A car holding its
-- lane (VEH.meetHolds, 0.4.3 L1) takes style.meetLat0 and meetLatRate + its
-- sideways speed towards us; for B1's room (room true: narrowSpan) without
-- the mirrors, so that the room's spare (style.narrowSpare) is the body gap
-- that laneCapsStep's narrowMeet range starts at (2 narrowSpare): with them
-- the room asked a 0.6 m body gap and a meeting short of it by a few cm
-- went to a shoulder strip a few cm wide, whose probes never covered the
-- slowing car's meeting (the stop at the meeting, 0.4.3 tests).
function VEH.meetEnv(tr, m, gap, hw, room)
  local sty, k = VEH.style(), kinematics()
  local lat0, rate, pad = sty.guardLat0, VEH.TR.UNC_LAT_RATE, VEH.TR.MIRROR_PAD
  local toward = VEH.meetHolds(tr)
  if toward then
    lat0, rate = sty.meetLat0, (sty.meetLatRate or 0) + max(0, toward)
    if room then pad = 0 end
  end
  local v = k and num(k.u) and max(k.u, 0) or 0
  local t = 0
  if m and num(m.gap) then
    local vO = num(m.vO) and m.vO or 0
    t = min(max(m.gap, 0) / max(v + vO, VEH.LM.CLOSE_MIN), sty.guardHorizon or VEH.GD.HORIZON)
  end
  local dpsi = tr.dpsi
  if num(tr.byaw) and tr.pr and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  return VEH.MT.inner({d = tr.d, len = num(tr.len) and tr.len or m and m.len or 4.5,
    wid = (num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID) + 2 * pad, dpsi = dpsi,
    rhd = st.rhd == true,
    halfWidth = hw, lat0 = lat0, rate = rate, t = t, gap = gap})
end

-- An oncoming car of track tr holding its lane (fearless/meet holdsLane at
-- style.meetLatV; 0.4.3 L1): its sideways speed towards us, else nil (also
-- for a style without meetLat0 / meetLatV: today's envelope for every car).
-- meetEnv then takes style.meetLat0 and meetLatRate + that speed.
function VEH.meetHolds(tr)
  local sty = VEH.style()
  if not (tr and tr.class == "oncoming" and num(sty.meetLat0) and num(sty.meetLatV)) then return nil end
  return VEH.MT.holdsLane(tr, st.rhd == true, sty.meetLatV)
end

-- The spare room each side a narrow meeting needs beside track tr
-- (narrowStop, meetStep): style.narrowSpare beside a car holding its lane
-- (VEH.meetHolds), else NARROW_SPARE.
function VEH.meetSpare(tr)
  local ns = VEH.style().narrowSpare
  if num(ns) and VEH.meetHolds(tr) then return ns end
  return VEH.NARROW_SPARE
end

-- A moving meeting on a narrow road over a probed shoulder strip (0.4.2 9b
-- B3, docs/v0.4.2-meet-plan.md 4.2, 8.1, 8.3, 8.7). st.meetLane = {id, inner
-- (the own line's inner bound beside the oncoming car: fearless/meet inner),
-- built (the inner the window was built with), ver (the probe's version),
-- sig (in VEH.laneKey: a change rebuilds the window), state (nil | "probing"
-- | "ok" | "rejected"), key (the ground probe's, "meet:<id>:<ver>"), strip
-- ({pts}: the accepted strip, the probed line in world points), pending (the
-- strip being probed), pendAt (its stretch's middle, world {x, y}), rejAt
-- (pendAt of the last rejected probe), probeT (when the last probe was sent:
-- VEH.MEET_REPROBE)}.
--
-- At each observation (VEH.laneStep, after the lane switch): the record
-- lives while the meeting is narrow, of class oncoming, the car moving at
-- least MEET_MOVE_V, its track has d, the lane mode drives and no profiling
-- move runs; else it is dropped (its probe cancelled). It starts only where
-- B1's room on the road's own bound fails (VEH.narrowSpan road; a meeting
-- that fits on the road stays B1's). The inner bound from the oncoming
-- car's near side, the guard's uncertainty grown over the time to the
-- meeting (at most style.guardHorizon) and style.meetGap; moving more than
-- meet.REPLAN since the build rebuilds the window. A finished probe: ok ->
-- its strip accepted, rejected -> no strip (and no new probe until the
-- meeting moved meet.REJECT_MOVE, VEH.meetAfterBuild); both rebuild.
-- Whether a moving meeting's accepted shoulder strip stays for meeting m
-- though its car slowed under MEET_MOVE_V (0.4.3 5e B-still: a car that
-- stops beside the strip; dropping it turned the line back at the car,
-- which then stood beside the own nose where fearless/parked's probe no
-- longer takes it, b.sF >= egoFront: an 8 s standstill). The strip is
-- driven at squeezeV (laneCapsStep).
-- The strip is bound to its track's id and gen (a respawn is another car;
-- the gen its last accepted probe saw, VEH.meetStep)
-- and also stays when that car's class turns "stopped" (its body over the
-- divider as it stops, fearless/traffic classOf; Codex 5e/5f #8): until it
-- is passed (its class "behind": the meeting ends) or the strip is gone.
function VEH.meetStripKeep(m)
  local ml = st.meetLane
  if not (ml ~= nil and m ~= nil and ml.id == m.id and ml.strip ~= nil) then return false end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[m.id]
  return ml.gen == nil or (tr ~= nil and tr.gen == ml.gen)
end

-- Whether meeting m is an oncoming car's: class "oncoming", or "stopped"
-- with its accepted strip kept (VEH.meetStripKeep, Codex 5e/5f #8).
function VEH.meetOnc(m)
  return m ~= nil and (m.class == "oncoming" or (m.class == "stopped" and VEH.meetStripKeep(m)))
end

-- (q161) meetStep's record hysteresis: a probing record (no strip yet) is
-- dropped "fits" only when the room exceeds the need by MEET_FIT_MARGIN (m)
-- for MEET_FIT_HOLD_S (s) without a break; a new record for the same car
-- waits MEET_REPROBE_T (s) after that drop unless the room is under the need
-- by MEET_FIT_MARGIN.
VEH.MEET_FIT_MARGIN = 0.3 -- m
VEH.MEET_FIT_HOLD_S = 0.5 -- s
VEH.MEET_REPROBE_T = 1.5 -- s
function VEH.meetStep(c, k, pr)
  local m, ml, MT = st.laneMeet, st.meetLane, VEH.MT
  local tracks = st.traffic and st.traffic.tracks
  local tr = m and tracks and tracks[m.id]
  local why = nil -- (the reason a record ends: the meet event's)
  -- an accepted probe for a respawn of the record's car (same id, a newer
  -- gen) that already stopped on this turn: applied first (rebound to that
  -- gen), so its stop keeps the strip (VEH.meetStripKeep) instead of the
  -- record being dropped before the result (re-review 3 of 5e/5f); not on a
  -- bad picture (VEH.planPic, as every new strip: 0.4.4 P6b 7)
  if ml and ml.state == "probing" and m and m.id == ml.id and m.class == "stopped" and tr and tr.gen ~= nil
    and ml.gen ~= nil and tr.gen ~= ml.gen and VEH.planPic() then
    local ob = OB()
    local res = ob and ob.groundResult(st.runId, ml.key)
    if res and res.state ~= "probing" and res.ok then VEH.meetApply(c, ml, res, tracks) end
  end
  if not m then why = "no_meet"
  elseif not (m.narrow and VEH.meetOnc(m)) then why = m.narrow and m.class or "wide"
  elseif not (num(m.vO) and m.vO >= VEH.MEET_MOVE_V) and not VEH.meetStripKeep(m) then why = "slow"
  elseif not (tr and num(tr.d)) then why = "track"
  elseif not (st.laneMode == "lane" and not st.man and st.dims and st.path) then why = "mode"
  end
  if why == "wide" and m.class == "oncoming" and st.meetSkipId ~= m.id then VEH.meetSkipLog(c, m) end
  local live = why == nil
  -- a missed observation (lanemode's meeting gone for a step while its car
  -- is still oncoming, e.g. at a new window): the record and its inner stay
  local oTr = ml and tracks and tracks[ml.id]
  local hold = not live and ml and why == "no_meet" and oTr and oTr.class == "oncoming"
    and st.t - (ml.liveT or -math.huge) < VEH.MEET_HOLD
  -- (0.4.6) the pick moved to another oncoming car while the record's car is
  -- still oncoming, not passed and live within MEET_HOLD (the pick
  -- alternating every observation dropped the record and restarted its
  -- probe at 10 Hz): the record stays, nothing is started for the other car
  local other = live and ml and ml.id ~= m.id and oTr and oTr.class == "oncoming"
    and st.t - (ml.liveT or -math.huge) < VEH.MEET_HOLD and not VEH.meetPassed(oTr, pr)
  if other then return end
  if ml and not hold and not (live and ml.id == m.id) then
    VEH.meetDrop(c, why or "other")
    ml = nil
  end
  if live then
    local d = st.dims
    if not ml then
      -- (no new strip record on a bad picture, VEH.picHold, 0.4.4 P6)
      if VEH.zonePending() or not VEH.planPic() then return end
      local _, room = VEH.narrowSpan(pr, m, d, tr, false, true)
      local need = 2 * d.halfWidth + 2 * VEH.meetSpare(tr)
      if room >= need then return end
      -- (q161) not again at once for the car a "fits" drop just ended, unless
      -- the room is now clearly under the need (room hovering at the
      -- threshold made 8 probe/drop pairs in 1.3 s, log 220832)
      local rp = st.meetReprobe
      if rp and rp.id == m.id and rp.gen == tr.gen and st.t - rp.t < VEH.MEET_REPROBE_T
        and room > need - VEH.MEET_FIT_MARGIN then return end
      ml = {id = m.id, gen = tr.gen, ver = 0, sig = 0}
      st.meetLane = ml
    end
    if not ml.strip then
      -- (0.4.3 5e: a record started on a path before the meeting zone, or
      -- on a meeting that came closer, given up once the road's own bound
      -- fits B1's meeting: that meeting is B1's, at the cap)
      -- (q161) only when it fits by MEET_FIT_MARGIN for MEET_FIT_HOLD_S
      -- without a break: the create and drop thresholds were the same room
      local _, room = VEH.narrowSpan(pr, m, d, tr, false, true)
      local need = 2 * d.halfWidth + 2 * VEH.meetSpare(tr)
      if room >= need + VEH.MEET_FIT_MARGIN then
        ml.fitT = ml.fitT or st.t
        if st.t - ml.fitT >= VEH.MEET_FIT_HOLD_S - 1e-9 then
          st.meetReprobe = {id = m.id, gen = tr.gen, t = st.t}
          VEH.meetDrop(c, "fits")
          return
        end
      else
        ml.fitT = nil
      end
    end
    ml.m, ml.liveT = m, st.t
    ml.inner = VEH.meetEnv(tr, m, VEH.style().meetGap, d.halfWidth)
    if num(ml.built) and abs(ml.inner - ml.built) > MT.REPLAN then
      ml.sig, ml.built = ml.sig + 1, ml.inner
    end
  elseif not ml then
    return
  end
  -- (a finished probe waits while the picture is bad: no strip committed on
  -- it, VEH.picHold, 0.4.4 P6)
  if ml.state ~= "probing" or (not ml.strip and not VEH.planPic()) then return end
  local ob = OB()
  local res = ob and ob.groundResult(st.runId, ml.key)
  if res and res.state == "probing" then return end
  VEH.meetApply(c, ml, res, tracks)
end

-- A finished probe's result res applied to record ml (VEH.meetStep): ok ->
-- the strip accepted (the record rebound to its car's current gen),
-- rejected -> none, nil -> the probe gone; the probe released.
function VEH.meetApply(c, ml, res, tracks)
  local ob = OB()
  if res and res.ok then
    ml.strip, ml.state = ml.pending, "ok"
    -- the strip accepted now is for the record's car as it is now: a
    -- respawn under the same id (another gen) kept by id is rebound to it,
    -- else its stop would drop the strip just accepted (VEH.meetStripKeep;
    -- re-review of the 5e/5f fixes)
    local cur = tracks and tracks[ml.id]
    if cur and cur.gen ~= nil then ml.gen = cur.gen end
  elseif res then
    ml.strip, ml.state, ml.rejAt = nil, "rejected", ml.pendAt
  else
    ml.state = nil -- (the probe is gone: probed again at the next build)
  end
  c.send("meet", st.runId, {id = ml.id, phase = ml.state or "lost", ver = ml.ver, reason = res and res.reason,
    inner = round2(ml.inner)})
  VEH.dbgCand("meet", ml.state == "ok", ml.state == "ok" and "ok" or res and res.reason or "lost", ml.id,
    ml.pending and ml.pending.pts)
  if ob then ob.groundCancel(st.runId, ml.key) end
  ml.key, ml.pending, ml.sig = nil, nil, ml.sig + 1
end

-- Once per oncoming car: a meeting not narrow (meetStep's "wide"), with the
-- lane bounds' numbers at the sample nearest it (line laneBounds: the own
-- side, the narrowness limit, the narrowed half-width, the lanes' source;
-- the 0.4.2 play test's 5.2 m road met no narrow meeting and the log could
-- not say why).
function VEH.meetSkipLog(c, m)
  st.meetSkipId = m.id
  local best, bd = nil, math.huge
  for _, p in ipairs(st.path and st.path.pts or {}) do
    if num(p.lneed) and num(m.s) and abs(p.s - m.s) < bd then best, bd = p, abs(p.s - m.s) end
  end
  c.send("meet", st.runId, {id = m.id, phase = "skip", reason = "wide", own = best and round2(best.lown),
    need = best and round2(best.lneed), hwE = best and round2(best.lhw), lanes = best and best.lanes})
end

-- The moving meeting's record dropped (why: the meet event's reason), its
-- probe cancelled.
function VEH.meetDrop(c, why)
  local ml, ob = st.meetLane, OB()
  if not ml then return end
  if ml.key and ob then ob.groundCancel(st.runId, ml.key) end
  st.meetLane = nil
  c.send("meet", st.runId, {id = ml.id, phase = "drop", reason = why, ver = ml.ver})
end

-- line.bounds' opts.meet for a window anchored by a (anchorFor; nil
-- without a moving meeting's inner bound): the meeting's stretch on the
-- window's samples from both half lengths and CAP_PAST around the
-- predicted meeting at the car's speed and at style.narrowMeet (as
-- VEH.laneCapsStep's narrowMeet cap; ml.m: the meeting last seen live), the
-- shoulder the evader's
-- (parked.MEET_SHOULDER less evade.MARGIN), the accepted strip's profile.
function VEH.meetCtx(a)
  local ml = st.meetLane
  local m = ml and ml.m
  if not (m and num(ml.inner) and a and num(a.fromS)) then return nil end
  local k = kinematics()
  local v = k and max(num(k.u) and k.u or 0, 0) or 0
  local moved = v * (st.t - (m.t or st.t))
  -- the meeting at the car's speed or at style.narrowMeet (VEH.laneCapsStep's
  -- range: the cap slows the car there, so the meeting comes closer)
  local nm = VEH.style().narrowMeet or 8
  local z = m.ds - moved
  local y = max(m.gap, 0) * nm / max(nm + m.vO, VEH.LM.CLOSE_MIN) - moved
  local half = ((st.dims and st.dims.front + st.dims.rear) or 4.5) / 2 + (m.len or 4.5) / 2
  local strip = ml.strip
  return {inner = ml.inner, sA = a.fromS + min(y, z) - half - VEH.CAP_PAST,
    sZ = a.fromS + max(y, z) + half + VEH.CAP_PAST, shoulder = VEH.PK.MEET_SHOULDER - EV.MARGIN,
    slack = CN.STRIP_SLACK, strip = strip and function(pts) return CN.stripProfile(pts, strip.pts) end or nil}
end

-- (q140a) An oncoming car whose lateral band overlaps the own line's where
-- they meet, on a road the meeting code calls wide (a car that turned round
-- at a junction and drives at us in our lane, the 0.4.29 drive 236 s): the
-- line goes to the free side by the car's real lateral position (the lane it
-- vacated, or the outer side), at the speed the profile gives; no stop for
-- it. st.swerve = {id, gen, d0 (the own line's offset when the record began;
-- the overlap is judged against it, so the line moving off does not end it),
-- side, bound (meet.swerve), built (the bound the window was built with), sig
-- (in VEH.laneKey), lastT (when the overlap last held)}. Dropped when the car
-- has cleared the band by SWERVE_REL m for SWERVE_HOLD s, is no longer
-- oncoming/moving, or passed. Where no corridor of LANE_MIN_W fits the line
-- stays in its lane (meet.swerveRaise) and the vehicle guard brakes as ever.
VEH.SWERVE_REL = 0.3   -- m: the overlap must clear this much more before the record ends
VEH.SWERVE_HOLD = 1.0  -- s: ... for this long
VEH.SWERVE_MAX_SHIFT = 3.0 -- m: the longest lateral shift of the own line a swerve asks
VEH.SWERVE_SETTLE = 0.6 -- m: the own car this near its line may start a swerve
VEH.SWERVE_SLACK = 0.25 -- share of the way to the meeting: the stretch's slack each side (swerveCtx)
VEH.SWERVE_SLACK_MIN = 8 -- m: ... at least
VEH.SWERVE_REPLAN = 0.3 -- m: the bound moving this much since the build rebuilds the window
function VEH.swerveInput(tr, m, ownD, hold, pad)
  local sty = VEH.style()
  local dpsi = tr.dpsi
  if num(tr.byaw) and tr.pr and num(tr.pr.yaw) then dpsi = tr.byaw - tr.pr.yaw end
  return {d = tr.d, len = num(tr.len) and tr.len or m.len or 4.5,
    wid = num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID, dpsi = dpsi, ownD = ownD,
    halfWidth = st.dims.halfWidth, pad = pad or ((sty.guardLat0 or 0) + (sty.meetGap or 0.3)),
    hold = hold, rhd = st.rhd == true}
end

-- The swerve's bounds, full pad and least pad, per side (meet.swerve): pref, {neg, pos}.
-- The full pad of a swerve's free-side bound: the guard's own envelope at the end of the bodies' overlap (its
-- lateral uncertainty guardLat0 + UNC_LAT_RATE t, t the time to that end at the closing speed), SWERVE_PAD_SLACK
-- more. The fixed guardLat0 + meetGap left the planned line 0.2 m inside the guard's box at 3 s and it braked.
VEH.SWERVE_PAD_SLACK = 0.1 -- m
function VEH.swerveFullPad(m, v)
  local d = st.dims
  local span = max(m.gap or 0, 0) + (d and d.front + d.rear or 4.5) + (m.len or 4.5)
  local t = span / max(v + (num(m.vO) and m.vO or 0), VEH.LM.CLOSE_MIN)
  return (VEH.style().guardLat0 or 0) + VEH.TR.UNC_LAT_RATE * t + VEH.SWERVE_PAD_SLACK
end

function VEH.swerveBounds(tr, m, d0, padFull)
  -- (the trigger: the bodies themselves, the least pad, overlap the own line; a car that holds its lane with
  -- room is the meeting cap's, not a swerve's. The bounds then take the full pad first, the least second)
  local least, pref = VEH.MT.swerve(VEH.swerveInput(tr, m, d0, 0, VEH.style().meetGap or 0.3))
  if not least then return nil end
  local full = VEH.MT.swerve(VEH.swerveInput(tr, m, d0, math.huge, padFull))
  -- (a side whose line shift is longer than SWERVE_MAX_SHIFT is no swerve's: a car on the centre line is passed on
  -- the near side or not at all, not by crossing in front of it)
  local b = {neg = {full.neg, least.neg}, pos = {full.pos, least.pos}}
  if d0 - least.neg > VEH.SWERVE_MAX_SHIFT then b.neg = {} end
  if least.pos - d0 > VEH.SWERVE_MAX_SHIFT then b.pos = {} end
  if #b.neg == 0 and #b.pos == 0 then return nil end
  if #b[pref] == 0 then pref = pref == "neg" and "pos" or "neg" end
  return pref, b
end

-- Whether a pass, a pass plan or wish, or a manoeuvre is pending or running: its reservations rule the oncoming
-- lane, so neither the swerve nor the guard's skip of a clearing car apply (q140a: the 0.4.30 behaviour).
function VEH.passBusy()
  return st.pass ~= nil or st.passPlan ~= nil or st.passWant ~= nil or st.man ~= nil
    or (st.ev ~= nil and st.ev.rec ~= nil)
end

-- Whether the free side of a swerve (the lane the car vacated, pref) holds another car on the meeting's
-- stretch: a moving or standing track other than the met car's, on the free side of its offset, that is on the
-- stretch (from the own place to SWERVE_FREE_M past the met car) or reaches it before the own car has passed
-- (its speed over the time the own car needs to the stretch's end). A track without a place counts as there.
VEH.SWERVE_FREE_M = 15 -- m: the margin past the met car
VEH.SWERVE_FREE_SIDE = 0.8 -- m: a track this far to the free side of the met car's offset is on it
function VEH.swerveFreeSideBusy(tr, m, pref, pr, k)
  local T, d = st.traffic, st.dims
  if not (T and T.tracks and d and st.path and pr and num(pr.s)) then return true end
  local v = max(num(k.u) and k.u or 0, 1)
  local sEnd = m.s + (m.len or 4.5) / 2 + d.front + VEH.SWERVE_FREE_M
  local tEnd = max(sEnd - pr.s, 0) / v
  for id, o in pairs(T.tracks) do
    if id ~= m.id and (o.class == "oncoming" or o.class == "stopped") then
      local pq = num(o.x) and num(o.y) and P.project(st.path, o.x, o.y, nil, o.z) or nil
      if not (pq and num(pq.s) and num(o.d)) then return true end
      local free = pref == "neg" and o.d < tr.d - VEH.SWERVE_FREE_SIDE or pref == "pos" and o.d > tr.d + VEH.SWERVE_FREE_SIDE
      local vo = o.class == "oncoming" and num(o.speed) and o.speed or 0
      if free and pq.s > pr.s - d.rear and pq.s - vo * tEnd - (o.len or 4.5) / 2 <= sEnd then return true end
    end
  end
  return false
end

-- (q140A review) The bounds a record may use: swerveRaise switches to the other side when the preferred one has no
-- room, so each side whose bounds are kept has passed swerveFreeSideBusy; a busy other side is emptied (swerveRaise
-- then skips it). nil (no swerve, the guard decides) when the preferred side itself is busy.
VEH.SWERVE_RECHECK = 0.25 -- s: the traffic check of a running record is repeated this often
function VEH.swerveSafe(tr, m, pref, b, pr, k)
  local other = pref == "neg" and "pos" or "neg"
  if #b[pref] == 0 or VEH.swerveFreeSideBusy(tr, m, pref, pr, k) then return nil end
  local out = {neg = b.neg, pos = b.pos}
  if #b[other] > 0 and VEH.swerveFreeSideBusy(tr, m, other, pr, k) then out[other] = {} end
  return pref, out, pref .. (#out[other] > 0 and "+" or "")
end

-- SWERVE_ON: the swerve (A) is on (0.4.33, q140a): the bounds' own steeper slope (meet.SWERVE_SLOPE), the guard's
-- envelope in the free side's pad (swerveFullPad), the stretch's slack (swerveCtx) and the speed cap where the shift
-- would not be made (swerveCap) let the line be out before the bodies meet (docs/briefs/q140a_oncoming_swerve.md).
VEH.SWERVE_ON = true
function VEH.swerveStep(c, k, pr)
  if not VEH.SWERVE_ON then
    -- (switched off: a record left over would keep its lane|w key and bounds)
    if st.swerve then st.swerve, st.profDirty = nil, true end
    return
  end
  local sw, L = st.swerve, st.laneL
  local m = L and L.meetOnc
  local tracks = st.traffic and st.traffic.tracks
  local tr = m and tracks and tracks[m.id]
  local live = tr ~= nil and tr.class == "oncoming" and not m.narrow and num(tr.d) and num(m.s) and num(m.vO)
    and m.vO >= VEH.MEET_MOVE_V and st.laneMode == "lane" and not VEH.passBusy()
    and not st.narrowStop and st.dims ~= nil and st.path ~= nil and st.path.lineMode == "lane"
    and not VEH.meetPassed(tr, pr)
  local ownD = live and VEH.devAtS(st.path, m.s) or nil
  if not num(ownD) then live = false end
  if sw then
    local same = live and sw.id == m.id and sw.gen == tr.gen
    if same then
      -- (the overlap judged against the own line when the record began)
      -- (q140A review: the frozen pad never falls but grows with the remaining time, as the guard's box does when the own
      -- car brakes)
      sw.padFull = max(sw.padFull, VEH.swerveFullPad(m, max(num(k.u) and k.u or 0, 0)))
      local pref, b = VEH.swerveBounds(tr, m, sw.d0, sw.padFull)
      if pref then
        sw.lastT, sw.m, sw.mt = st.t, m, st.t
        local due = abs(b[pref][1] - sw.built) > VEH.SWERVE_REPLAN
        if due or st.t - sw.chkT >= VEH.SWERVE_RECHECK then
          local p2, b2, key = VEH.swerveSafe(tr, m, pref, b, pr, k)
          -- (the replan's preferred side is busy: the other, if it passes the same check, else none)
          if not p2 then p2, b2, key = VEH.swerveSafe(tr, m, pref == "neg" and "pos" or "neg", b, pr, k) end
          sw.chkT = st.t
          if not p2 then
            -- (no side the traffic check passes: the line stays in its lane, the guard is the last resort)
            st.swerve, st.profDirty = nil, true
            return
          end
          if due or key ~= sw.key then
            sw.pref, sw.b, sw.built, sw.key, sw.sig = p2, b2, b2[p2][1], key, sw.sig + 1
          end
        end
      elseif VEH.MT.swerve(VEH.swerveInput(tr, m, sw.d0, VEH.SWERVE_REL, VEH.style().meetGap or 0.3)) then
        -- (q140A re-review: the held bounds get the same periodic traffic check; a side that turned busy ends the hold)
        if st.t - sw.chkT >= VEH.SWERVE_RECHECK then
          sw.chkT = st.t
          local p2, b2, key = VEH.swerveSafe(tr, m, sw.pref, sw.b, pr, k)
          if not p2 then
            st.swerve, st.profDirty = nil, true
            return
          end
          if key ~= sw.key then sw.b, sw.key, sw.sig = b2, key, sw.sig + 1 end
        end
        sw.lastT, sw.m, sw.mt = st.t, m, st.t
      end
    end
    if (live and not same) or st.t - sw.lastT >= VEH.SWERVE_HOLD then
      st.swerve, st.profDirty = nil, true
    end
    return
  end
  if not live or tr.gen == nil or (tr.dFix or 0) < VEH.GD.SETTLE_FIXES or not VEH.picOk() or not VEH.planPic() then
    return
  end
  -- (the own car on its line: one still returning from a pass or a manoeuvre has a lateral move of its own)
  if not (pr and num(pr.lat) and abs(pr.lat) <= VEH.SWERVE_SETTLE) then return end
  -- (q156o) nor one coming back into its lane from a pass out past the divider: the return's line starts at the car
  -- (pr.lat ~ 0), so its offset at the meeting was still in the oncoming lane, beyond the oncoming car's centre, and the
  -- swerve went to that outer side (bound -4.27): the line held out there, the guard waited and the car stood in the
  -- oncoming lane until the car it waited for hit it
  if st.laneEntry and st.passOutT and st.t - st.passOutT < VEH.LANE_AFTER_PASS then return end
  -- (the pad frozen at the start: it falls as the cars close, and a bound that moved back would pull the line back)
  local padFull = VEH.swerveFullPad(m, max(num(k.u) and k.u or 0, 0))
  local pref, b = VEH.swerveBounds(tr, m, ownD, padFull)
  if not pref then return end
  local key
  pref, b, key = VEH.swerveSafe(tr, m, pref, b, pr, k)
  if not pref then return end
  st.swerve = {id = m.id, gen = tr.gen, d0 = ownD, pref = pref, b = b, built = b[pref][1], sig = 1, padFull = padFull,
    lastT = st.t, m = m, mt = st.t, chkT = st.t, key = key}
  if st.swerveLogged ~= m.id then
    st.swerveLogged = m.id
    c.send("meet", st.runId, {id = m.id, phase = "swerve", reason = "oncoming_lat", side = pref, bound = round2(b[pref][1]),
      own = round2(ownD), car = round2(tr.d), ds = round2(m.ds), v = round2(max(k.u, 0))})
  end
end

-- The swerve's speed cap (q140a): only when the shift still left (to the least bound, from the line at the car) cannot be
-- made before the bodies meet at the current speed: the fastest speed at which the soft-start slide of line.laneEntryLength
-- (LANE_ALAT m/s^2 sideways, the lane change's own limit) fits in the way to the first overlap. nil while it fits, no
-- general slowdown; never under SWERVE_VMIN (below that the guard decides). Steps of 0.5 m/s: the caps are rebuilt on change.
VEH.SWERVE_VMIN = 8 -- m/s
function VEH.swerveCap(k)
  local sw = st.swerve
  local m = sw and sw.m
  if not (m and st.path and st.dims and num(k.rx) and num(k.ry) and num(m.ds) and num(m.gap)) then return nil end
  local pr = P.project(st.path, k.rx, k.ry, nil, k.z)
  local dev = pr and num(pr.s) and VEH.devAtS(st.path, pr.s)
  local bound = sw.b[sw.pref]
  bound = bound and (bound[2] or bound[1])
  if not (num(dev) and num(bound)) then return nil end
  local h = sw.pref == "pos" and bound - dev or dev - bound
  if h <= 0.05 then return nil end
  local v = max(num(k.u) and k.u or 0, 0)
  local moved = v * (st.t - (sw.mt or st.t))
  local half = ((st.dims.front + st.dims.rear) + (m.len or 4.5)) / 2
  local vO = num(m.vO) and m.vO or 0
  -- (q140A review: the way to the first overlap is read at the speed asked about: slowing down lets the oncoming car
  -- cover more of the closing gap, so the own share gap * vc / (vc + vO) falls with vc)
  local function room(vc)
    local y = max(m.gap, 0) * vc / max(vc + vO, VEH.LM.CLOSE_MIN) - moved
    return min(y, m.ds - moved) - half
  end
  if LN.laneEntryLength(h, v) <= room(v) then return nil end
  local lo = VEH.SWERVE_VMIN
  if v <= lo then return nil end
  -- (the fit is not monotone in the speed once the room depends on it: the fastest half-m step that fits, from the top)
  for c = math.floor(v * 2) / 2, lo, -0.5 do
    if c < v and LN.laneEntryLength(h, c) <= room(c) then return c end
  end
  return lo
end

-- line.bounds' opts.swerve for a window anchored by a (anchorFor; nil without
-- a record): the cap on the meeting's stretch as VEH.meetCtx places it (the
-- car's speed, no slowing cap), the own side's bound open from the car's
-- place.
function VEH.swerveCtx(a)
  local sw = st.swerve
  local m = sw and sw.m
  if not (m and a and num(a.fromS)) then return nil end
  local k = kinematics()
  local v = k and max(num(k.u) and k.u or 0, 0) or 0
  local moved = v * (st.t - (sw.mt or st.t))
  local z = m.ds - moved
  local y = max(m.gap, 0) * v / max(v + m.vO, VEH.LM.CLOSE_MIN) - moved
  local half = ((st.dims and st.dims.front + st.dims.rear or 4.5) + (m.len or 4.5)) / 2
  -- (the meeting's place is read at today's speeds: the plan speeds up or slows down and the cars meet earlier or
  -- later. The stretch is SWERVE_SLACK of the way wider each side, else the line came back before the guard's sweep
  -- reached the cars: its planned line there was 0.5 m short of the box and it braked)
  local slack = max(VEH.SWERVE_SLACK_MIN, VEH.SWERVE_SLACK * max(y, z, 0))
  return {pref = sw.pref, b = sw.b, sA = a.fromS + min(y, z) - half - VEH.CAP_PAST - slack,
    sZ = a.fromS + max(y, z) + half + VEH.CAP_PAST + slack, openA = a.fromS - (st.dims and st.dims.rear or 0)}
end

-- After a solved lane build of pts (opts: windowOpts'; path: the build):
-- ml.built, path.meetWide (a sample widened onto the strip: the profile
-- takes the shoulder's grip). Returns the path to drive and whether the
-- driving path is kept instead. With a strip, a line leaving it (meet.check
-- not "ok": off the road beyond the probed band, or past its ends) is not
-- driven, also while a probe runs (0.4.2 review 1: the oncoming car moved
-- sideways and the new line ran over unprobed ground between the road's
-- edge and the old strip): the road build instead (VEH.meetRoad: the
-- samples needing the shoulder blocked, narrowStop's stop) until a probe of
-- the new line is accepted; such a line is probed again at most once per
-- MEET_REPROBE. Without a strip, a build needing the shoulder (p.mneed) is
-- probed unless a probe runs or the last one was rejected and the meeting
-- has not moved meet.REJECT_MOVE since.
function VEH.meetAfterBuild(c, pts, opts, path)
  local ml, MT = st.meetLane, VEH.MT
  local mt = opts.laneO and opts.laneO.meet
  if not (ml and mt and path and path.pts) then return path end
  ml.built = mt.inner
  local need, wide = false, false
  for _, p in ipairs(path.pts) do
    if p.mwide then wide = true end
    if p.mneed then need = true end
  end
  path.meetWide = wide or nil
  if ml.state == "probing" and not ml.strip then return path end
  local rhd = st.rhd == true
  local why = "need"
  -- (the samples from the car's rear on: the line behind it is the anchor's)
  local from = opts.anchor and num(opts.anchor.fromS) and opts.anchor.fromS - (st.dims and st.dims.rear or 0) or nil
  local drive = path
  if ml.strip then
    -- (body: the road bound's distance to the probed band's inner side that
    -- leaves no unprobed ground between it and the road's accepted edge)
    local whyS
    why, whyS = MT.check(path.pts, CN.stripProfile(path.pts, ml.strip.pts), rhd, from,
      2 * halfWidth() + CN.SWEPT_PAD + LN.NARROW_EDGE_MARGIN)
    if why == "ok" then return path end
    -- the stretch grown past the strip's far end, far ahead: the strip's
    -- line driven on and the longer line probed (a road build would leave
    -- the strip while the oncoming car comes: the 0.4.2 play test's long
    -- car at an angle, its meeting widened by the mirrors)
    if why == "ahead" then
      local k = kinematics()
      local v = k and num(k.u) and max(k.u, 0) or 0
      if num(whyS) and whyS - (from or 0) >= max(VEH.MEET_AHEAD_S, v * VEH.MEET_AHEAD_T) then
        if ml.state ~= "probing" and st.t - (ml.probeT or -math.huge) >= VEH.MEET_REPROBE then
          VEH.meetProbe(c, pts, opts, mt, P.pointAt(path, (mt.sA + mt.sZ) / 2), why)
        end
        return path
      end
      why = "past"
    end
    local road = VEH.meetRoad(pts, opts, mt, path)
    if not road and st.win then return st.win, true end
    drive = road
    -- (at most one re-probe per MEET_REPROBE; a probe running already covers the new line)
    if ml.state == "probing" or st.t - (ml.probeT or -math.huge) < VEH.MEET_REPROBE then return drive end
  elseif not need then
    return path
  end
  local mid = P.pointAt(path, (mt.sA + mt.sZ) / 2)
  if ml.state == "rejected" and ml.rejAt and mid
    and (mid.x - ml.rejAt.x) ^ 2 + (mid.y - ml.rejAt.y) ^ 2 <= MT.REJECT_MOVE ^ 2 then return drive end
  VEH.meetProbe(c, pts, opts, mt, mid, why)
  return drive
end

-- The road build of pts for a lane build path whose line left the probed
-- strip (VEH.meetAfterBuild): the same bounds and moving meeting's inner
-- bound without the strip (fearless/meet widen: a sample needing the
-- shoulder is blocked at the road's edge, narrowStop's), path's marks
-- copied; nil when it does not solve.
function VEH.meetRoad(pts, opts, mt, path)
  local lo, cm = {}, {}
  for key, x in pairs(opts.laneO) do lo[key] = x end
  for key, x in pairs(mt) do cm[key] = x end
  cm.strip, lo.meet = nil, cm
  local rp = P.build(pts, {hw = PATH_HW, corridor = PATH_CORRIDOR, corridorZ = PATH_CORRIDOR_Z, anchor = opts.anchor,
    bounds = LN.bounds("lane", {halfWidth = halfWidth()}, lo)})
  if not (rp and rp.line and rp.line.ok) then return nil end
  rp.ms, rp.trackMin, rp.srcPts, rp.lineMode, rp.laneKey = path.ms, path.trackMin, path.srcPts, path.lineMode,
    path.laneKey
  rp.meetRoad = true
  return rp
end

-- The ground probe of a moving meeting's strip: the candidate build (the
-- inner bound meet.PROBE_SHIFT out, the whole shoulder reach; the lane
-- entry copied: the build's own stays), its part off the road (meet.offSpan)
-- +- meet.PROBE_PAD as world points, swept (cons.SWEPT_PAD) under key
-- "meet:<id>:<ver>" (ver + 1; the older probe cancelled). mid: the stretch's
-- middle (world) for the rejected retry; why: the meet event's reason
-- ("need", or meet.check's "past" / "deviates").
function VEH.meetProbe(c, pts, opts, mt, mid, why)
  local ml, MT, ob = st.meetLane, VEH.MT, OB()
  if not ob then return end
  local lo, cm = {}, {}
  for key, x in pairs(opts.laneO) do lo[key] = x end
  for key, x in pairs(mt) do cm[key] = x end
  cm.candidate, cm.strip, lo.meet = true, nil, cm
  -- (the stretch moves as the speeds change: the strip covers it MEET_PROBE_S further)
  cm.sA, cm.sZ = mt.sA - VEH.MEET_PROBE_S, mt.sZ + VEH.MEET_PROBE_S
  if type(lo.entry) == "table" then
    local e = {}
    for key, x in pairs(lo.entry) do e[key] = x end
    lo.entry = e
  end
  local cp = P.build(pts, {hw = PATH_HW, corridor = PATH_CORRIDOR, corridorZ = PATH_CORRIDOR_Z, anchor = opts.anchor,
    bounds = LN.bounds("lane", {halfWidth = halfWidth()}, lo)})
  local s0, s1 = nil, nil
  local from = opts.anchor and num(opts.anchor.fromS) and opts.anchor.fromS - (st.dims and st.dims.rear or 0) or nil
  if cp and cp.line and cp.line.ok then s0, s1 = MT.offSpan(cp.pts, st.rhd == true, nil, from) end
  if not s0 then
    c.send("meet", st.runId, {id = ml.id, phase = "candidate", reason = cp and cp.line and cp.line.ok and "road"
      or "solve", inner = round2(mt.inner)})
    return
  end
  s0, s1 = max(0, s0 - MT.PROBE_PAD), min(cp.length, s1 + MT.PROBE_PAD)
  local function at(s)
    local q = P.pointAt(cp, s)
    return {x = q.x, y = q.y, z = q.z or 0}
  end
  local line = {at(s0)}
  for _, p in ipairs(cp.pts) do
    if p.s > s0 + 1e-6 and p.s < s1 - 1e-6 then line[#line + 1] = {x = p.x, y = p.y, z = p.z or 0} end
  end
  line[#line + 1] = at(s1)
  if ml.key then ob.groundCancel(st.runId, ml.key) end
  ml.ver = ml.ver + 1
  ml.key = "meet:" .. tostring(ml.id) .. ":" .. ml.ver
  if not ob.groundProbe(st.runId, ml.key, line, {swept = CN.SWEPT_PAD}) then
    ml.key = nil
    return
  end
  ml.state, ml.pending, ml.pendAt, ml.probeT = "probing", {pts = line}, mid and {x = mid.x, y = mid.y} or nil, st.t
  c.send("meet", st.runId, {id = ml.id, phase = "probe", reason = why, ver = ml.ver, s0 = round2(s0),
    s1 = round2(s1), len = round2(s1 - s0), inner = round2(mt.inner)})
end

-- A static ray (fearless/reserve sightStep's rayFn): castRayStatic from a to
-- b as fearless_vobstacle casts (two reused vec3). true = blocked; second
-- value the hit's distance from a (nil without a ray: the blocker's record).
function VEH.ray(ax, ay, az, bx, by, bz)
  local o, mk = G("obj"), G("vec3")
  if not (o and mk) then return true end -- no ray: no sight
  local dx, dy, dz = bx - ax, by - ay, bz - az
  local len = sqrt(dx * dx + dy * dy + dz * dz)
  if len < 1e-6 then return false end
  VEH.rp, VEH.rd = VEH.rp or mk(0, 0, 0), VEH.rd or mk(0, 0, 0)
  local rp, rd = VEH.rp, VEH.rd
  rp.x, rp.y, rp.z = ax, ay, az
  rd.x, rd.y, rd.z = dx / len, dy / len, dz / len
  local ok, hit = pcall(o.castRayStatic, o, rp, rd, len)
  if not (ok and num(hit)) then return true end
  return hit < len - VEH.RAY_TOL, hit
end

-- The sight's blocker (fearless/reserve sightBlock of st.sightS) added to a
-- log record f of a pass or reservation held or refused for the sight:
-- blk = "crest" | "ray", blkD the nearest blocked target's distance (the
-- scan's frame: from where it began), blkAt the blocker's along the path,
-- blkLat the hit's offset from the path (right-positive), blkH its height
-- above the path's z (a crest: the line of sight's above the surface).
function VEH.sightBlk(f)
  local b = VEH.RS.sightBlock(st.sightS)
  if b then
    f.blk, f.blkD, f.blkAt, f.blkLat, f.blkH = b.why, VEH.n2(b.d), VEH.n2(b.at), VEH.n2(b.lat), VEH.n2(b.h)
  end
  return f
end

-- The constraint of id in the active manoeuvre's list, or nil.
function VEH.listed(id)
  local rec = st.ev and st.ev.rec
  for _, cn in ipairs(rec and rec.list or {}) do
    if cn.id == id then return cn end
  end
  return nil
end

-- The oncoming lane interval of a parked car's pass on path from s (its
-- constraint cn: the stretch over the divider that reaches the car's front
-- face - the full road's line may cross it before, no part of the pass -
-- ending the corridor's reach beyond its back face, the way back into the
-- lane): s0, s1, iv or nil. anywhere (q134b review): any stretch over the divider from s to the path's end, not only one
-- reaching the car's front face nor only up to its back face's reach.
function VEH.resInterval(path, s, cn, anywhere)
  local d = st.dims
  local to, at = nil, nil
  if cn and cn.back and not anywhere then
    to = P.project(path, cn.back.x, cn.back.y, nil, nil).s + d.rear + (num(cn.reach) and cn.reach or 30)
  end
  if cn and cn.front and not cn.queueSqueeze and not anywhere then at = P.project(path, cn.front.x, cn.front.y, nil, nil).s end
  return VEH.RS.interval(path, {halfWidth = d.halfWidth}, {rhd = st.rhd == true, from = s, to = to, at = at})
end

-- One "reserve" log record.
function VEH.resLog(c, phase, R, extra)
  local f = {phase = phase, id = R.id, s0 = num(R.s0) and round2(R.s0) or nil, s1 = num(R.s1) and round2(R.s1) or nil,
    sight = num(R.sight) and round2(R.sight) or nil, need = num(R.need) and round2(R.need) or nil, sight_by = R.by}
  for key, x in pairs(extra or {}) do f[key] = x end
  c.send("reserve", st.runId, f)
end

-- The stop behind a parked car whose pass was refused (the evader's retry
-- pending or rejected: 10.4's stop plan stays meanwhile), as a stop point of
-- the rear axle on the driving path (pr), or nil. leadStop stops for it only
-- once it is the car ahead; with a moving lead before it (one that goes by
-- it) a refusal far off would end in the guard's braking at the parked car
-- (0.4.1, 24 fps integration): the profile stops behind it instead, gently
-- (leadStep's comfort target for it). Second value: the car's front to it.
-- Only a parked car the driving path's body meets (VEH.parkOnPath): one
-- the line already clears (a shoulder car beside the lane, its pass refused
-- for the oncoming traffic) is driven by as before.
function VEH.parkStop(pr)
  local pk, ev, d = st.pkObs, st.ev, st.dims
  if not (pk and ev and d and num(pk.fx) and num(pk.fy) and st.path) then return nil end
  if not (ev.handled[pk.id] == "rejected" or ev.retries and ev.retries[pk.id]) then return nil end
  -- (69a) a standoff's squeeze on the hard bound passes this car on purpose,
  -- inside the parked logic's pad: no stop for it while that squeeze lives
  local sq = st.narrowSqueeze
  if sq and sq.hard and VEH.PK.trackOf(pk.id) == sq.id then return nil end
  if not VEH.parkOnPath(pk, pr) then return nil end
  local q = P.project(st.path, pk.fx, pk.fy, pr.i, nil)
  return q.s - VEH.style().minGap - d.front, q.s - (pr.s + d.front)
end

-- True when path's body meets one of the parked tracks ids (their boxes
-- padded by fearless/parked PARK_PAD) ahead of the rear axle's s on it: the
-- cars' world boxes, so neither the window a probe was measured on nor a
-- line's own constraints are trusted. The own body (front, rear, half width;
-- the rear axle on the path, heading its tangent) is placed every
-- PARK_HIT_STEP m along the path from s, on the path's segments within the
-- body's and the box's reach of the box, and checked against the box
-- (fearless/traffic overlap): the lateral band of the box's corners alone
-- missed a bend through the box (all corners on one side of the arc) and the
-- front's sweep outside a bend (0.4.1 review 1, 2). A box wholly behind the
-- rear axle (its corners' s) is passed already, as before.
function VEH.parkHits(path, s, ids)
  local tracks, d = st.traffic and st.traffic.tracks, st.dims
  local pts = path and path.pts
  if not (pts and tracks and d and ids and num(s)) then return false end
  local front = num(d.front) and d.front or 3.6
  local rear = num(d.rear) and d.rear or 0.9
  local off, pad, step = (front - rear) / 2, VEH.PK.PARK_PAD, VEH.PARK_HIT_STEP
  local own = {hl = (front + rear) / 2, hw = d.halfWidth}
  for _, id in ipairs(ids) do
    local tr = tracks[id]
    if tr and num(tr.x) and num(tr.y) then
      local box = {x = tr.x, y = tr.y, z = tr.z, yaw = num(tr.byaw) and tr.byaw or 0,
        hl = (num(tr.len) and tr.len or 4.5) / 2, hw = (num(tr.wid) and tr.wid or 1.9) / 2}
      local fx, fy = math.cos(box.yaw), math.sin(box.yaw)
      local sB = -math.huge
      for _, c in ipairs({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}) do
        local x = box.x + c[1] * box.hl * fx + c[2] * box.hw * fy
        local y = box.y + c[1] * box.hl * fy - c[2] * box.hw * fx
        sB = max(sB, P.project(path, x, y, nil, box.z).s)
      end
      if sB > s then
        -- a rear axle point farther than reach from the box's centre cannot touch it
        local reach = sqrt(box.hl * box.hl + box.hw * box.hw) + pad + sqrt(max(front, rear) ^ 2 + own.hw * own.hw)
        for i = 1, #pts - 1 do
          local a, b = pts[i], pts[i + 1]
          if b.s > s then
            local ex, ey = b.x - a.x, b.y - a.y
            local l2 = ex * ex + ey * ey
            local t = l2 > 1e-9 and math.max(0, math.min(1, ((box.x - a.x) * ex + (box.y - a.y) * ey) / l2)) or 0
            local dx, dy = a.x + ex * t - box.x, a.y + ey * t - box.y
            if dx * dx + dy * dy <= reach * reach then
              local sa = max(a.s, s)
              local n = math.ceil((b.s - sa) / step)
              local ds, yaw0 = n > 0 and (b.s - sa) / n or 0, nil
              for j = 0, n do
                local p = P.pointAt(path, sa + ds * j)
                local yaw = atan2(p.ty, p.tx)
                -- the body between two samples (0.4.1 re-review 1): at most
                -- half a step along and half the turn's swing of the farther
                -- end away from either, so the pad grows by that much
                local dyaw = yaw0 and abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))) or 0
                local slack = 0.5 * (ds + max(front, rear) * dyaw)
                own.x, own.y, own.z, own.yaw = p.x + p.tx * off, p.y + p.ty * off, p.z, yaw
                if VEH.TR.overlap(own, box, pad + slack) then return true end
                yaw0 = yaw
              end
            end
          end
        end
      end
    end
  end
  return false
end

-- True when the driving path's body meets the parked car of probe pk (its
-- members, VEH.parkHits) ahead of the car (pr: the rear axle on it).
function VEH.parkOnPath(pk, pr)
  return VEH.parkHits(st.path, pr.s, pk.members)
end

-- fearless/reserve sightNeed's commitment for a parked car's pass along
-- path: the divider's crossing, or earlier reserveStep's point of no return
-- (the stop before the parked car's front no longer fits).
function VEH.parkCommit(path, cn)
  local style = VEH.style()
  local sF = cn and cn.front and P.project(path, cn.front.x, cn.front.y, nil, nil).s or nil
  -- (pad: fearless/reserve sightNeedSpawn keeps passMargin for a parked car's pass; 0.4.5 PC 2 cut the
  -- overtakes' pad only, the shadow drives measured those: a standing queue's car in a blind bend stays waited behind)
  return {commit = true, stopS = sF and sF - style.minGap or nil, stopA = stopCap(),
    delay = CN.REACT + (style.obsDelay or 0), pad = style.passMargin or 30}
end

-- (q125 B) The car stood behind a parked car and its pull-out was refused for the sight: SIGHT_WAIT_S of it with no
-- oncoming car seen and the own car standing, and the bold sight may let it go with the sight it has, at least
-- SIGHT_SHARE of what a respawned car's travel asks (a crest that cuts the view to a half still goes; a blind bend does not).
VEH.SIGHT_WAIT_S, VEH.SIGHT_SHARE = 4, 0.35
function VEH.sightWaited(id)
  local w, now = st.sightWait, st.t
  if not (w and w.id == id and now - w.last < 2) then w = {id = id, t0 = now} end
  w.last = now
  st.sightWait = w
  return now - w.t0 >= VEH.SIGHT_WAIT_S
end

-- fearless/evader ctx.accept for a parked car's pass (10.4 decision 4).
function VEH.accept(c, cons, sol)
  st.resPend = nil
  if st.obstacle and VEH.crossYields(st.obstacle.track) then return false, "cross" end
  local d, style = st.dims, VEH.style()
  local s0, s1, iv = VEH.resInterval(sol.path, sol.s, cons)
  local obs = st.obstacle
  -- (q134b review) an escalated flip's line (the old obstacle passed on its other side) may not leave the own half
  -- of the road anywhere: the reservation above ignores a crossing that ends before the blocker's front (its
  -- `at`), and a flip has no such reservation to rely on
  if VEH.flipCrosses(cons, sol) then return false, "flip_divider" end
  if cons.queueSqueeze then
    if not (obs and obs.queueSqueeze) then return false, "queue_changed" end
    if not VEH.standStill(st.traffic.tracks[obs.track]) then return false, "queue_moving" end
    if s0 then return false, "divider" end
  end
  if obs and obs.standing then
    local q = st.standQueue
    if st.crossStop then return false, "cross" end
    if not (q and q.ready and not q.started) then return false, "queue_moving" end
    if obs.track ~= q.id or #obs.members ~= #q.ids then return false, "queue_unprojected" end
    local back = P.project(st.win, cons.back.x, cons.back.y, nil, nil).s
    if back + VEH.PK.PARK_PAD < obs.probe.sBack then return false, "queue_changed" end
    local skip = {}
    for _, id in ipairs(obs.members) do
      if VEH.standStill(st.traffic.tracks[id]) then skip[id] = true end
    end
    local tail = CN.returnEnd(cons, sol.path, d)
    local limit = tail and P.project(sol.path, tail.x, tail.y, nil, nil).s or nil
    if not limit then return false, "no_exit" end
    local clear, why = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, st.traffic, sol.path, sol.prof, {s = sol.s, v = sol.v, dims = d},
      {s0 = sol.s, s1 = limit, path = sol.path}, style, st.t, {skip = skip})
    if not clear then return false, why end
  end
  -- a line into the parked car itself is never a pass (a constraint placed
  -- off the car: a probe of another window), with or without a reservation
  if obs and obs.members and VEH.parkHits(sol.path, sol.s, obs.members) then
    local last = st.resRefused
    if not (last and last.id == obs.id and last.why == "blocked") then
      VEH.resLog(c, "refuse", {id = obs.id}, {why = "blocked", v = round2(sol.v)})
    end
    st.resRefused = {id = obs.id, why = "blocked"}
    return false, "blocked"
  end
  -- a pass merged into the reservation under way (VEH.resHeld): accepted as
  -- a whole, over the union of both intervals on the new line
  local held = VEH.resHeld(sol.list)
  if held then s0, s1, iv = VEH.resUnion(iv, sol.path, sol.s, held) end
  if not s0 then return true end
  local skip = {}
  for _, m in ipairs(obs and obs.members or {}) do skip[m] = true end
  for id in pairs(held and held.skip or {}) do skip[id] = true end
  local ego = {s = sol.s, v = sol.v, dims = d}
  local ok, _, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, st.traffic, sol.path, sol.prof, ego, iv, style, st.t, {skip = skip})
  local commit = VEH.parkCommit(sol.path, cons)
  local need = VEH.RS.sightNeed(iv, ego, sol.prof, style, commit)
  local sight = st.sightDist
  -- the overtake's sight check (0.4.3 5f: RS.check above checks every
  -- tracked car the same way, so the respawned car's need may do), at >=
  -- need (tol 0) as 10.4 decided for the parked passes
  local needSp = VEH.RS.sightNeedSpawn(iv, ego, sol.prof, style, commit)
  local by = ok and VEH.passSightOk(sight, need, needSp, {tol = 0})
  -- (q125 B) a refusal for the sight that has held SIGHT_WAIT_S with no oncoming car seen (ok: RS.check): the bold
  -- sight (the unseen stretch trusted, as a pass of a moving lead) from SIGHT_SHARE of the respawn need on
  if not ok then
    st.sightWait = nil -- (a car seen in the way: the wait starts again once it has gone by)
  elseif not by and VEH.sightWaited(cons.id) then
    by = VEH.waitedSight(iv, ego, sol.prof, style, sight, need, needSp, skip, VEH.RS.SIGHT_HYST)
  end
  -- (an invalid or stale traffic picture, VEH.picOk, gives no approval: the
  -- pass waits for a valid one; re-review 3 of 5e/5f #2)
  local why = not ok and "oncoming" or not VEH.picOk() and "picture" or not by and "sight" or nil
  local R = {id = obs and obs.id or cons.id, s0 = s0, s1 = s1, sight = sight, need = need, skip = skip,
    path = sol.path, by = by, waited = by == "bold" or nil}
  if why then
    local last = st.resRefused
    if not (last and last.id == R.id and last.why == why) then
      local f = {why = why, car = id, v = round2(sol.v)}
      VEH.resLog(c, "refuse", R, why == "sight" and VEH.sightBlk(f) or f)
    end
    st.resRefused = {id = R.id, why = why}
    return false, why
  end
  st.resPend = R
  return true
end

-- The commitment of a manoeuvre (evasionStep's ctx.commit): a parked car's
-- probe members are kept for leadStop's skip, its reservation is held, and
-- its stop ends at once (leadStop skips it from the next observation). A
-- record that keeps the held reservation's constraint (a pass merged into
-- one under way) holds one reservation over both (VEH.resMerge).
function VEH.committed(c, rec)
  VEH.passCommitted(c, rec)
  if st.lateMeet and VEH.recOwns(rec, st.lateMeet.id) then st.lateMeet = nil end
  local pk = st.pkObs
  if pk and pk.id == rec.id then
    st.pkMembers = st.pkMembers or {}
    st.pkMembers[rec.id] = pk.members
    st.pkObs = nil
  end
  local R = st.resPend
  st.resPend, st.resRefused = nil, nil
  if R and R.id == rec.id then
    local old = st.reserve
    if old and VEH.resHeld(rec.list) == old then
      VEH.resMerge(R, old)
    elseif old then
      VEH.resLog(c, "release", old, {why = "replaced"})
    end
    R.held, st.reserve = true, R
    VEH.resLog(c, "hold", R, R.prev and {merged = R.prev.id} or nil)
  end
  local skip = VEH.parkSkip()
  if skip and st.lead and skip[st.lead.id] then st.leadStopS, st.comfortV, st.profDirty = nil, nil, true end
  -- the lane mode's squeeze range for a car the record owns (laneCapsStep's
  -- cp.sq, squeezeV) is off while the record drives (st.sqOff, skipped by
  -- rebuildProfile): its pass drives past it under its own caps (a
  -- squeeze's CN.caps), and laneCapsStep does not run while evading, so the
  -- range would hold over a shoulder pass (the lane's line never squeezed).
  -- Dropped once that car is passed, back when the record ends before
  -- (VEH.sqOffStep; re-review 3 of the integration fix)
  VEH.sqOffStep()
  local lc = st.laneCaps
  if lc then
    local so = st.sqOff
    local ids = so and so.rec == rec and so.ids or {}
    local any = false
    for _, cp in ipairs(lc.list) do
      local cid = cp.sq ~= nil and VEH.recOwner(rec, cp.sq)
      if cid then ids[cp.sq], any = cid, true end
    end
    -- (one: a single constraint's record, whose end as passed is its car's)
    if any then st.sqOff, st.profDirty = {rec = rec, ids = ids, one = #(rec.list or {rec}) <= 1}, true end
  end
end

-- The constraint id of record rec that owns track id (VEH.recOwns), or nil.
function VEH.recOwner(rec, id)
  if id == nil then return nil end
  for _, cn in ipairs(rec.list or {rec}) do
    if VEH.PK.id(id) == cn.id then return cn.id end
    for _, m in ipairs(st.pkMembers and st.pkMembers[cn.id] or {}) do
      if m == id then return cn.id end
    end
  end
  return VEH.PK.id(id) == rec.id and rec.id or nil
end

-- The squeeze ranges a commitment turned off (st.sqOff, VEH.committed) once
-- its record is no longer the active one (every frame, before the profile's
-- rebuild): a car its constraint passed (the evader's handled "passed") has
-- its range dropped, the others' come back at once (a commitment blocked,
-- cancelled or rejected before the car is passed: the squeeze still needed).
-- A record of several constraints (a merged pass) drops each car's on that
-- car's own pass only, not on another's (re-review 4).
function VEH.sqOffStep()
  local so = st.sqOff
  if not so or active() == so.rec then return end
  st.sqOff, st.profDirty = nil, true
  local h = st.ev and st.ev.handled or {}
  local lc = st.laneCaps
  if not lc then return end
  local keep = {}
  for _, cp in ipairs(lc.list) do
    local cid = cp.sq ~= nil and so.ids[cp.sq]
    if not (cid and (h[cid] == "passed" or so.one and h[so.rec.id] == "passed")) then keep[#keep + 1] = cp end
  end
  if #keep < #lc.list then st.laneCaps = #keep > 0 and {list = keep, t = lc.t, v = lc.v} or nil end
end

-- Reservation R merged into the new one's R (a pass committed while old's
-- is under way, its constraint kept in the record): R.prev = old, the
-- interval the union of both (old's ends on R's path), the larger need and
-- both passes' skipped cars. Released only once neither is needed
-- (VEH.resKeep): never at the inner pass's end while the outer line is out.
function VEH.resMerge(R, old)
  R.prev = old
  if R.path and old.path and num(old.s0) and num(old.s1) and num(R.s0) and num(R.s1) then
    local a, b = P.pointAt(old.path, old.s0), P.pointAt(old.path, old.s1)
    R.s0 = min(R.s0, P.project(R.path, a.x, a.y, nil, a.z).s)
    R.s1 = max(R.s1, P.project(R.path, b.x, b.y, nil, b.z).s)
  end
  if num(old.need) then R.need = max(num(R.need) and R.need or 0, old.need) end
  R.skip = R.skip or {}
  for id in pairs(old.skip or {}) do R.skip[id] = true end
end

-- The held reservation when constraint list (a new record's) keeps its
-- constraint or a merged one's (the new pass merges into it), else nil.
function VEH.resHeld(list)
  local R = st.reserve
  if not (R and R.held) then return nil end
  for _, cn in ipairs(list or {}) do
    if VEH.resOwns(R, cn.id) then return R end
  end
  return nil
end

-- The world ends of reservation R's interval (s0, s1 on R.path: a merged
-- one's the union), or nil.
function VEH.resEnds(R)
  if not (R and type(R.path) == "table" and num(R.s0) and num(R.s1)) then return nil end
  return P.pointAt(R.path, R.s0), P.pointAt(R.path, R.s1)
end

-- Interval iv (on path, nil: none) widened to held reservation old's
-- (VEH.resEnds) while old's still reaches ahead of the rear axle at s: the
-- stretch over the divider a line keeping both constraints holds the car
-- out for (0.4.2 review: a merged pass is checked over the whole of it, not
-- its own interval only). Its end the latest of old's and the new line's
-- own: path's stretch over the divider through the union's end runs on to
-- where the line is back in its lane (the inner interval stops at its
-- obstacle's reach, old's end at its own line's: the new line may stay out
-- longer, 0.4.2 re-review). Returns s0, s1, iv, or nil.
function VEH.resUnion(iv, path, s, old)
  local a, b = VEH.resEnds(old)
  local s1o = b and P.project(path, b.x, b.y, nil, b.z).s or nil
  if not (s1o and s1o > s) then
    if iv then return iv.s0, iv.s1, iv end
    return nil
  end
  local s0o = P.project(path, a.x, a.y, nil, a.z).s
  local u0, u1 = iv and min(iv.s0, s0o) or s0o, iv and max(iv.s1, s1o) or s1o
  local e0, e1 = VEH.RS.interval(path, {halfWidth = st.dims and st.dims.halfWidth}, {rhd = st.rhd == true,
    from = s, at = u1})
  if e0 and e0 <= u1 + VEH.RS.JOIN then u0, u1 = min(u0, e0), max(u1, e1) end
  return u0, u1, {s0 = u0, s1 = u1, path = path}
end

-- Whether reservation R (or one merged into it) belongs to constraint id.
function VEH.resOwns(R, id)
  while R do
    if R.id == id then return true end
    R = R.prev
  end
  return false
end

-- Why held reservation R, its own constraint out of the list, is still
-- needed (nil: released): a merged one's constraint listed ("merged"), its
-- overtake not done ("pass": passStep's done is the body back in the lane),
-- or the body still over the divider ("across", at most PASS_SETTLE_T since
-- the constraints left: a line that keeps a corner over it goes on).
function VEH.resKeep(R, k)
  local q = R.prev
  while q do
    if VEH.listed(q.id) then return "merged" end
    q = q.prev
  end
  local ps = st.pass
  if ps and not ps.done and VEH.resOwns(R, ps.id) then return "pass" end
  R.offT = R.offT or st.t
  if st.t - R.offT < VEH.PASS_SETTLE_T and VEH.acrossDiv(k) then return "across" end
  return nil
end

-- (q125 B) The bold sight of a pull-out that has waited (VEH.sightWaited), at its acceptance and (R.waited) its re-checks.
function VEH.waitedSight(iv, ego, prof, style, sight, need, needSp, skip, hyst)
  if not (num(sight) and num(needSp)) then return nil end
  local hm, dv = VEH.RS.boldNeed(iv, ego, prof, style, {stopA = stopCap()})
  -- (q164d) The share must hold at the divider's crossing: the sight and the respawn need both lose the stretch dv as the
  -- car closes in (a wall's sight shrinks 1:1), so sight - dv >= SHARE x (needSp - dv). A flat share decayed on a wall
  -- bend, committed the pass and aborted it 1.5 s later.
  if not (num(dv) and sight >= VEH.SIGHT_SHARE * needSp + (1 - VEH.SIGHT_SHARE) * max(dv, 0)) then return nil end
  return VEH.passSightOk(sight, need, needSp, {tol = 0, bold = VEH.passBold(need, skip, hm, dv, hyst)})
end

-- The held reservation at an observation: released once its constraint
-- left the list and it is no longer needed (VEH.resKeep); re-checked until
-- the body crosses the divider. Returns true when it was given up and the
-- driving path changed.
function VEH.reserveStep(c, k, pr)
  local R = st.reserve
  if not R then return false end
  local cn = VEH.listed(R.id)
  if not cn then
    local why = VEH.resKeep(R, k)
    if why then
      if R.kept ~= why then
        R.kept = why
        VEH.resLog(c, "keep", R, {why = why})
      end
      return false
    end
    st.reserve = nil
    VEH.resLog(c, "release", R)
    return false
  end
  if R.pass then return false end -- an overtake's: VEH.passStep checks it
  if not VEH.picOk() then return VEH.resPicture(c, k, pr) end
  if R.crossed then return false end
  local d, style, v = st.dims, VEH.style(), max(k.u, 0)
  local s0, s1, iv = VEH.resInterval(st.path, pr.s, cn)
  if not s0 or pr.s + d.front >= s0 then
    R.crossed = true
    return false
  end
  -- merged into another pass (VEH.resMerge): checked over the union, as accepted
  if R.prev then s0, s1, iv = VEH.resUnion(iv, st.path, pr.s, R.prev) end
  local ego = {s = pr.s, v = v, dims = d}
  local ok, _, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, st.traffic, st.path, st.prof, ego, iv, style, st.t, {skip = R.skip})
  local commit = VEH.parkCommit(st.path, cn)
  local need = VEH.RS.sightNeed(iv, ego, st.prof, style, commit)
  local sight = st.sightDist
  R.s0, R.s1, R.sight, R.need, R.path = s0, s1, sight, need, st.path
  -- (VEH.accept's check: the respawned car's need with sightTrust, tol 0)
  local needSp = VEH.RS.sightNeedSpawn(iv, ego, st.prof, style, commit)
  if ok and (VEH.passSightOk(sight, need, needSp, {tol = 0})
    or R.waited and VEH.waitedSight(iv, ego, st.prof, style, sight, need, needSp, R.skip)) then
    return false
  end
  -- the point of no return: the stop before the parked car no longer fits
  -- (the vehicle guard is the safety net from here); a merged one's with
  -- the body over the divider too: the record holds the outer pass's line,
  -- out there (its sight need gave no credit for re-checks from there). The
  -- body still in its lane gives a merged one up as any other (the union's
  -- start, the outer pass's old one, is not where the new line crosses:
  -- 0.4.2 re-review). Re-checked on until the crossing (R.late: logged once).
  local sF = cn.front and P.project(st.path, cn.front.x, cn.front.y, nil, nil).s or math.huge
  local room = sF - style.minGap - d.front - pr.s - v * (CN.REACT + (style.obsDelay or 0))
  if v * v > 2 * stopCap() * max(room, 0) or (R.prev and VEH.acrossDiv(k)) then
    if not R.late then VEH.resLog(c, "late", R, {why = ok and "sight" or "oncoming", car = id, v = round2(v)}) end
    R.late = true
    return false
  end
  local why = ok and "sight" or "oncoming"
  st.reserve = nil
  VEH.resLog(c, "abort", R, {why = why, car = id, v = round2(v)})
  return VEH.evadeGiveUp(c, k, why)
end

-- Gives the committed manoeuvre up for a retry (fearless/evader abort with
-- retry): the evader decides its obstacle again from the state then, on the
-- window without the constraints (as when a manoeuvre ends). Returns true
-- when the driving path changed.
function VEH.evadeGiveUp(c, k, why)
  local io = evadeIo(c)
  EVR.abort(st.ev, {seq = st.seq}, io, why, true)
  if not st.ev.cur then io.cancel(nil) end
  local pend = st.pending
  st.pending = nil
  local pts = pend and pend.pts or (st.win and st.win.srcPts) or nil
  local win = pts and buildWindow(pts, c)
  if not win then return false end
  st.win, st.winHint = win, nil
  st.winEnd = {win = win, t = st.t} -- anchored to the car's place (VEH.passEndWin)
  if pend then st.goalW = validGoal(pend.goalDist) end
  setDrive(st.win, c, why)
  VEH.leadStep(c, k, project(k))
  return true
end

-- A parked car's committed pass under an invalid or stale traffic picture
-- (VEH.picOk; at an observation from reserveStep, between observations from
-- M.tick: a failed or missing getObjects gives none): given up as an
-- overtake before its divider while the own front is not yet beside the
-- parked car and the stop before it still fits (past that point of no
-- return, R.late, and once beside or past it, the pass finishes: the vehicle
-- guard is the safety net there). Re-review 3 of 5e/5f #2. A merged one
-- (VEH.resMerge) reads its nearest car not yet passed (VEH.resFront):
-- beside any of its cars the whole pass finishes (re-review 4); between two
-- crossings, past the first, the next one decides (re-review 5). Returns
-- true when the driving path changed.
function VEH.resPicture(c, k, pr)
  local R = st.reserve
  if not (R and not R.pass and pr and st.dims and not VEH.picOk()) then return false end
  local cn = VEH.listed(R.id)
  if not (cn and cn.front) then return false end
  local d, style, v = st.dims, VEH.style(), max(k.u, 0)
  local sF = VEH.resFront(R, cn, pr, d)
  if not num(sF) or pr.s + d.front >= sF then return false end
  local room = sF - style.minGap - d.front - pr.s - v * (CN.REACT + (style.obsDelay or 0))
  if v * v > 2 * stopCap() * max(room, 0) then
    if not R.late then VEH.resLog(c, "late", R, {why = "picture", v = round2(v)}) end
    R.late = true
    return false
  end
  st.reserve = nil
  VEH.resLog(c, "abort", R, {why = "picture", v = round2(v)})
  return VEH.evadeGiveUp(c, k, "picture")
end

-- The front face (s on st.path) of the nearest car of reservation R (cn,
-- its listed constraint; a merged one's R.prev chain, VEH.resMerge) that
-- the own body has not yet passed, read on the own position pr and dims d:
-- nil while the own body is beside any of them (its front at or past a
-- car's front face, its rear not yet two own half widths past the car's
-- back face: re-review 6), or when one of them cannot be read (no front, or
-- gone from the list without being handled "passed"); a car the own rear
-- is past by that margin (or one gone after being
-- handled "passed") is skipped, so between two crossings the next car
-- decides (re-review 5), and nil too when none is left ahead. A single
-- car's is its own front, as before (an overtake's merged one, q.pass, is
-- passStep's: not read here).
function VEH.resFront(R, cn, pr, d)
  local h, sF = st.ev and st.ev.handled or {}, nil
  local oF, oR = pr.s + d.front, pr.s - d.rear
  local q, own = R, true
  while q do
    if own or not q.pass then
      local qc = own and cn or VEH.listed(q.id)
      if not qc then
        if h[q.id] ~= "passed" then return nil end
      else
        if not qc.front then return nil end
        local fs = P.project(st.path, qc.front.x, qc.front.y, nil, nil).s
        if not num(fs) then return nil end
        local bs = qc.back and P.project(st.path, qc.back.x, qc.back.y, nil, nil).s
        if oF >= fs then
          -- (beside it unless the own rear is past its back face by two own
          -- half widths: a yawed evade's or a yawed parked car's corners
          -- trail the projected faces, re-review 6)
          if not (num(bs) and oR > bs + 2 * (d.halfWidth or 1)) then return nil end
        else
          sF = sF and min(sF, fs) or fs
        end
      end
    end
    own, q = false, q.prev
  end
  return sF
end

-- At each new observation (after laneStep): the held reservation, then the
-- nearest parked car ahead on the window (st.pkObs). Returns true when the
-- driving path changed.
function VEH.parkRound(c, k, pr)
  local ev = st.ev
  if not ev then return false end
  local changed = VEH.reserveStep(c, k, pr)
  if not changed then changed = VEH.standRecheck(c, k, pr) end
  if not (st.win and st.dims) then
    st.pkObs = nil
    return changed
  end
  if not changed then changed = VEH.recBlocked(c, k) end
  st.pkObs = VEH.parkProbe(k)
  return changed
end

VEH.STAND_WAIT_S = 3.0 -- learnable (L2b)

function VEH.standStill(tr)
  return tr and not tr.velBad and not tr.vUnk and not tr.dirBad
    and num(tr.speed) and tr.speed < VEH.TR.STILL_V
end

-- (self-tune (a), docs/self-tune-plan.md 9.6) The queue's standing time
-- for a distribution-based STAND_WAIT_S: stood_s, from when its lead
-- started standing (q.stand0: the first sight less VEH.stoodFor) to when it
-- was last seen standing (q.stillLast); cens false only when the queue's
-- lead was seen moving off (q.moved, VEH.standStep), else true with
-- cens_why: passed (the own car went round it), contact, run_end, lost
-- (the lead changed or left view) or released (the own wait ended with the
-- queue still standing); k_wait: the STAND_WAIT_S in force.
-- (why "run_end" or a stop reason: VEH.stopRun / M.stopped)
VEH.STAND_CENS = {lead_changed = "lost", wait_released = "released", queue_moving = "lost"}
function VEH.standClose(c, outcome, why)
  local q = st.standQueue
  if not q then return end
  st.standQueue = nil
  local wait = (q.firstStart or st.t) - q.since
  -- Learning plan: one second per second held, plus the outcome's cost.
  local cost = wait + (outcome == "contact" and 30 or outcome == "aborted" and q.firstStart and 3 or 0)
  local cens = not q.moved
  local cw = nil
  if cens then
    cw = outcome == "contact" and "contact" or q.firstStart and "passed" or VEH.STAND_CENS[why] or "run_end"
  end
  local stood = num(q.stand0) and num(q.stillLast) and max(0, q.stillLast - q.stand0) or nil
  c.send("stand_sample", st.runId, {wait_s = VEH.n2(wait), cost_s = VEH.n2(cost),
    queue_len = #q.ids, queue_ids = q.ids, distance = VEH.n2(q.distance),
    oncoming = q.oncoming or "none", oncoming_d = VEH.n2(q.oncomingD), oncoming_v = VEH.n2(q.oncomingV),
    decision = q.decision or "wait", why = q.why, outcome = outcome, outcome_why = why,
    min_gap = VEH.n2(q.minGap), stood_s = VEH.n2(stood), cens = cens, cens_why = cw,
    k_wait = VEH.tuned("stand_wait_s", VEH.STAND_WAIT_S)})
end

-- (self-tune (a)) The queue's lead seen standing now (track tr): q.stand0
-- from the first sight (st.t less VEH.stoodFor, its standing before the own
-- car came), q.stillLast now. Logging only.
function VEH.standSeen(q, tr)
  if not (q and VEH.standStill(tr)) then return end
  if not num(q.stand0) then q.stand0 = st.t - VEH.stoodFor(tr) end
  q.stillLast = st.t
end

function VEH.standEvade(c, f)
  local q = st.standQueue
  if not q or f.id ~= VEH.PK.id(q.id) then return end
  if f.phase == "start" and q.ready and st.ev.rec and st.ev.rec.standing then
    q.started, q.firstStart = st.t, q.firstStart or st.t
    q.decision = st.reserve and st.reserve.id == f.id and "pass" or "evade"
    q.why = "standing_queue"
  elseif f.phase == "reject" then
    q.started, q.why = nil, f.reason
  elseif q.started and f.phase == "returned" then
    q.returned = true
  end
end

function VEH.standMeasure(c, k)
  local q, d = st.standQueue, st.dims
  if not (q and d and st.traffic) then return end
  -- (self-tune (a)) the lead's standing kept current while the own car goes round it
  VEH.standSeen(q, st.traffic.tracks[q.id])
  local own = EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)
  for _, tr in pairs(st.traffic.tracks) do
    if (q.members[tr.id] or tr.id == q.oncomingId) and num(tr.byaw)
      and abs((tr.z or k.z) - k.z) <= VEH.TR.ROAD_DZ then
      local hl = tr.len / 2
      local box = EV.corners(tr.x, tr.y, math.cos(tr.byaw), math.sin(tr.byaw), hl, hl, tr.wid / 2)
      local gap = EV.quadGap(own, box)
      q.minGap = min(q.minGap or math.huge, gap)
    end
  end
  if q.minGap == 0 then
    VEH.standClose(c, "contact")
  -- (also a manoeuvre that ended without "returned", e.g. EVR.finish: a started queue left
  -- behind would keep VEH.standStep from ever handling the next standstill)
  elseif (q.returned or q.started and not (st.ev and st.ev.rec))
      and not VEH.resOwns(st.reserve, VEH.PK.id(q.id)) then
    VEH.standClose(c, "done")
  end
end

-- Track contiguous cars in the held lead's lane, including the tail of a junction queue.
-- A bumper gap large enough for a normal pass return separates independent groups.
function VEH.standStep(c, k)
  local q, lead, w = st.standQueue, st.lead, st.trafficWait
  if q and q.started then return end
  local style, tracks = VEH.style(), st.traffic.tracks
  local id = lead and lead.id
  local tr = id and tracks[id]
  if not (style.stuckWait and st.ev and not st.ev.rec and not st.pass and tr
      and num(tr.ds) and tr.ds > 0 and num(tr.cosPsi) and tr.cosPsi > VEH.PK.SAME_COS
      and k.speed < PARK_SPEED and w and ((w.by or w.id) == id or q and q.id == id) and VEH.standStill(tr)) then
    if q then
      local why = not VEH.standStill(tr) and "queue_moving" or "wait_released"
      -- (self-tune (a)) uncensored only when its lead is seen moving off
      local lt = tracks[q.id]
      q.moved = lt ~= nil and num(lt.speed) and lt.speed >= VEH.TR.STILL_V and not lt.velBad and not lt.vUnk or nil
      VEH.standClose(c, "aborted", q.firstStart and q.why or why)
    end
    return
  end
  if q and q.id ~= id then
    VEH.standClose(c, "aborted", "lead_changed")
    q = nil
  end
  local others, onc = {}, nil
  local laneHalf = tr.hw / 2
  for _, car in pairs(tracks) do
    if num(car.ds) and car.ds > 0 and car.onRoad and num(car.cosPsi) then
      if car.ds > tr.ds and car.cosPsi > VEH.PK.SAME_COS and abs(car.d - tr.d) < laneHalf then
        others[#others + 1] = car
      elseif car.cosPsi < VEH.PK.FACING_COS and (not onc or car.ds < onc.ds) then
        onc = car
      end
    end
  end
  table.sort(others, function(a, b) return a.ds < b.ds end)
  local ids, members, last, still = {id}, {[id] = true}, tr, true
  local mergeGap = st.dims.front + st.dims.rear + 2 * style.passGap
  for _, car in ipairs(others) do
    if car.ds - last.ds - (car.len + last.len) / 2 >= mergeGap then break end
    ids[#ids + 1], members[car.id], last = car.id, true, car
    still = still and VEH.standStill(car)
  end
  local same = q and #q.ids == #ids
  if same then
    for _, queued in ipairs(ids) do
      if not q.members[queued] then same = false break end
    end
  end
  if not q then q = {id = id, since = st.t} end
  VEH.standSeen(q, tr)
  if not same or not still then q.stillSince = st.t end
  q.ready = still and st.t - q.stillSince >= VEH.tuned("stand_wait_s", VEH.STAND_WAIT_S)
  q.ids, q.members, q.distance = ids, members, lead.gap
  q.oncomingId, q.oncomingD, q.oncomingV = onc and onc.id, onc and onc.ds, onc and onc.speed
  q.oncoming = onc and (VEH.standStill(onc) and "standing" or "moving") or "none"
  if not q.ready then q.why = still and "waiting" or "queue_moving"
  elseif st.crossStop then q.why = "cross"
  elseif q.why == "waiting" then q.why = "no_room" end
  st.standQueue = q
end

-- Before leaving the lane, a queue that moves again can be followed instead.
-- Once beside it or across the divider, the reservation and vehicle guard own the exit.
function VEH.standRecheck(c, k, pr)
  local q, d = st.standQueue, st.dims
  if not (q and q.started and not q.returned and d) then return false end
  local cn = VEH.listed(VEH.PK.id(q.id))
  local R = st.reserve
  if not cn or cn.returning or (R and R.crossed) then return false end
  local v = max(k.u, 0)
  local front = P.project(st.path, cn.front.x, cn.front.y, nil, k.z).s
  local room = front - pr.s - d.front - VEH.style().minGap - v * (CN.REACT + (VEH.style().obsDelay or 0))
  if front <= pr.s + d.front or v * v > 2 * stopCap() * max(room, 0) then return false end
  for _, id in ipairs(q.ids) do
    local tr = st.traffic.tracks[id]
    if tr and not VEH.standStill(tr) then return VEH.evadeGiveUp(c, k, "queue_moving") end
  end
  if st.crossStop then return VEH.evadeGiveUp(c, k, "cross") end
  return false
end

-- The nearest parked car ahead on the window now (fearless/parked probe),
-- obs.win = that window: its cells and runs are lateral offsets on it, and
-- the evader builds the constraint on its ctx.win (st.win), so a probe of
-- an older window is measured again (VEH.parkFrame). An abort's rebuilt
-- window (anchored to the manoeuvre's path, bent out) gave way to the lane
-- line in between: the old lats placed the constraint metres off the car
-- and a line into it was committed (0.4.1, 24 fps integration).
--
-- 0.4.2 9b (docs/v0.4.2-meet-plan.md 4.3, 8.2, 8.4): a car standing still
-- fearless/parked BLOCK_STILL_S in the own driving corridor (the window's
-- line, lat 0 on it: the own half-width + BLOCK_PAD each side, the room a
-- narrow road's stop asks for) and facing the other way (a stopped oncoming
-- car; a stopped lead or a queue stays TRAFFIC_WAIT and the overtake until
-- it stood style.stuckWait, 0.4.3 below) is such a car too, whatever its
-- class; its cells reach fearless/parked
-- MEET_SHOULDER onto the shoulder, every tracked car there occupied, so the
-- evader may offer the shoulder (its shoulderMax from that gap's outer
-- edge: hw + MEET_SHOULDER - half - evade MARGIN, the line stays on the
-- probed cells) and its swept ground probe decides it. A parked car's
-- probe reaches the shoulder too since 0.4.3 L2 (opts.stuckWait: the
-- fearless mode); a standing car too narrow to pass with evade MARGIN is
-- squeezed past at style.squeezeGap / squeezeV (evasionStep ctx.squeeze).
--
-- 0.4.3 C: a parked car behind a queue car in the way is the pass's group
-- (fearless/parked opts.queueSkip), and the cars of the pending pass plan
-- (st.passPlan) and of the committed pass (st.pass.plan) are skipped: once
-- the own car is beside the queue no queue car is between any more.
--
-- 0.4.3 fearless mode (docs/briefs/v0.4.3-fearless-standing.md): a car
-- facing the own way that stands style.stuckWait in the corridor (a stopped
-- lead, a wreck) is such a car too (fearless/parked opts.stuckWait), gone
-- round left or right at speed by the evader + reservation as a parked
-- car is, probed from VEH.SAME_A's braking distance + v (stuckWait + 1)
-- (before the lead stop's comfort braking for it). The pass gets the first
-- chance at it (VEH.passFirst): the pass's lead is not taken until the pass
-- declined it since it stands, or its plan did not commit within
-- style.stuckWait (VEH.passLate). Once committed it is no lead
-- (VEH.parkSkip).
function VEH.parkProbe(k)
  local ev = st.ev
  local pw = P.project(st.win, k.rx, k.ry, st.winHint, k.z)
  local reach = clamp(max(k.u, 0) * VEH.PARK_REACH_T, VEH.PARK_REACH_MIN, CN.LOCAL_REACH)
  local style = VEH.style()
  -- a standing same-way car: from before the lead stop's comfort braking
  local v, wait = max(k.u, 0), style.stuckWait
  local reachSame = num(wait) and min(style.parkRange or CN.LOCAL_REACH, CN.LOCAL_REACH,
    max(reach, v * v / (2 * VEH.SAME_A) + (style.minGap or 4) + v * (wait + 1))) or reach
  local half = st.dims.halfWidth + VEH.BLOCK_PAD
  local field
  if k.speed < VEH.PK.CRAWL_V and pw.hw <= 3 then
    local _, surface = VEH.offRoadSurf()
    field = surface == "DIRT" or surface == "DIRT_DUSTY"
  end
  -- 0.4.3 C: the pending and the committed pass's cars are the pass's
  local queue = st.standQueue
  local pp = st.passPlan
  local own = VEH.passIds(type(pp) == "table" and pp or {})
  for id in pairs(VEH.passIds(st.pass and st.pass.plan or {})) do own[id] = true end
  local obs = VEH.PK.probe(st.traffic, st.win, {s = pw.s, front = st.dims.front, hint = pw.i},
    {now = st.t, reach = reach, reachSame = reachSame, queueSkip = true, stuckWait = wait,
      queueSqueeze = not st.rhd and not st.crossStop and (not queue or #queue.ids == 1),
      standing = queue and queue.ready and not queue.started and not st.crossStop and queue.members or nil,
      skip = function(id, tid, kind, squeeze)
        if queue and queue.members[tid] and not queue.started and not squeeze then
          return not queue.ready or st.crossStop ~= nil or EVR.skips(ev, {id = id})
        end
        return own[tid] == true or VEH.crossYields(tid) or (kind == "same" and not squeeze and VEH.passFirst(tid))
          or EVR.skips(ev, {id = id})
      end,
      corridor = {lo = -half, hi = half}, shoulder = VEH.PK.MEET_SHOULDER,
      field = field})
  if obs then
    local q = P.pointAt(st.win, obs.probe.sFront)
    obs.fx, obs.fy, obs.win = q.x, q.y, st.win
  end
  return obs
end

-- (q134b, docs/briefs/q134_standing_car.md, q140) The standstill escalation of a standing car's
-- probe: the own car stood still (below STILL_V) behind a standing blocker
-- for stuckWait + ESCALATE_S[n] s, measured from the moment stuckWait was
-- reached, in both the car's own standstill and the blocker's. Level 1:
-- the active old static constraints' margin drops to the squeeze gap and
-- their passing side may flip; 2: the shoulder allowance grows by
-- cons EDGE_EXTRA; 3: by cons EDGE_EXTRA3 (q156) and (q134c,
-- docs/briefs/q134c_over.md) a failed candidate also gets an over twin that crawls over the movable
-- static obstacles (<= EVR.OVER_MAX high, at the squeeze speed, never over a car).
-- (q140) The clock (st.esc.seen: since a near standing blocker was first reported) is the
-- car's: VEH.escMotion runs every frame and drops it when the car moves. It does NOT
-- end when the probe stops reporting a blocker: the pass planner and the parked probe pass a standing car
-- between them (a pass plan's cars are skipped by the probe, VEH.parkProbe), and the
-- probe's gaps or another car's turn (the one standing beyond, ESCALATE_NEAR) reset
-- the clock in the 0.4.29 drive (docs/briefs/q140_standing_centre.md), so level 1 came
-- after 22 s and level 2 was lost again. A blocker that moves resets its own
-- stillFor (the held time takes the lesser of the two), a blocker that is not near
-- is no blocker the car waits behind (no level, no reset).
VEH.ESCALATE_S = {8, 15, 30}
VEH.ESCALATE_NEAR = 25 -- m: the front gap within which a standing car is the one waited behind
-- Whether active constraint cn is a static obstacle the escalation may change
-- (never a car: a parked car's or an overtake's, fearless/parked, fearless/pass).
function VEH.escalateMovable(cn)
  local id = type(cn) == "table" and cn.id or nil
  return id ~= nil and VEH.PK.trackOf(id) == nil and VEH.PS.trackOf(id) == nil
end

-- (q140) Every frame: the own standstill clock of the escalation. Standing = below STILL_V in the
-- drive direction and as a body (rolling back or sliding is movement). Returns whether it stands.
function VEH.escMotion(k)
  local still = abs(k.u) < STILL_V and not (num(k.speed) and k.speed >= STILL_V)
  if not still then
    st.esc = nil
    return false
  end
  if not st.esc then st.esc = {since = st.t, level = 0} end
  return true
end

-- The ctx.escalate of obstacle obs (the standing car's probe) at the own car k,
-- or nil below level 1. Logs "evade_escalate" when the level rises.
function VEH.escalate(c, k, obs)
  local tr = obs and obs.track and st.traffic and st.traffic.tracks and st.traffic.tracks[obs.track]
  local wait = VEH.style().stuckWait
  if not VEH.escMotion(k) then return nil end
  local e = st.esc
  if not (obs and num(obs.d)) or obs.d > VEH.ESCALATE_NEAR then return nil end
  if not (tr ~= nil and (tr.speed or 0) < VEH.TR.STILL_V) then
    e.level, e.seen, e.blk = 0, nil, nil
    return nil
  end
  -- (q140 review) Another near blocker continues the clock only while the one it started
  -- behind still stands (the probe's turn to the car beyond); one that left or moved in a
  -- probe lapse ends that wait, and the new blocker's starts now.
  if e.seen and e.blk ~= obs.track then
    local was = e.blk and st.traffic.tracks[e.blk]
    if not (was and (was.speed or 0) < VEH.TR.STILL_V) then e.level, e.seen = 0, nil end
  end
  -- (the car's standstill before the probe first reported a near standing blocker is another wait's: not counted)
  if not e.seen then e.seen, e.blk = st.t, obs.track end
  local held = num(wait) and min(st.t - e.seen, num(tr.stillFor) and tr.stillFor or 0) - wait or -1
  local level = 0
  for i, t in ipairs(VEH.ESCALATE_S) do
    if held >= t then level = i end
  end
  if level > e.level then
    c.send("evade_escalate", st.runId, {level = level, id = obs.id, t = round2(held), wait = wait,
      still = round2(st.t - e.since), d = num(obs.d) and round2(obs.d) or nil, lat = num(obs.lat) and round2(obs.lat) or nil})
  end
  e.level = level
  if level < 1 then return nil end
  return {level = level, movable = VEH.escalateMovable}
end

-- (q134b review) Whether solution sol passes an escalated flip (its candidate's flip, or a
-- flipped old constraint in its list) on a line that leaves the own half anywhere from the car.
function VEH.flipCrosses(cons, sol)
  if type(sol) ~= "table" or not sol.path then return false end
  local flip = sol.c and sol.c.flip
  for _, x in ipairs(sol.list or {}) do
    if type(x) == "table" and x.flipped then flip = true end
  end
  return flip == true and VEH.resInterval(sol.path, sol.s, cons, true) ~= nil
end

-- (q134 review) Whether the crossing plan yields to track tid now: a car
-- crossing the path that stopped on the own half (class "stopped", yawed)
-- is the crossing wait's, not the parked probe's. A parked car never is
-- (re-review: the crossing plan can keep yielding to one reaching into the
-- line's margin; the probe passes it as before q134).
function VEH.crossYields(tid)
  local d = st.crossPrev and st.crossPrev[tid]
  if not (d ~= nil and d.action == "yield") then return false end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[tid]
  return not (tr and tr.class == "parked")
end

-- Whether the pass still has the first chance at a standing same-way car
-- (track id tid, fearless/parked's "same" blocker): it is the pass's lead
-- (st.lead) and the pass has not declined it (a skip other than "busy",
-- st.passNo) since it began to stand still. A car that is not the lead is
-- the probe's at once. No ping-pong: once the evader decides or commits
-- the probe's car the pass skips "busy" (no new decline); once the pass
-- plans or commits, its cars are skipped by the probe (VEH.parkProbe).
function VEH.passFirst(tid)
  local lead = st.lead
  if not (lead and lead.id == tid) then return false end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[tid]
  local still = tr and num(tr.stillFor) and tr.stillFor or 0
  local no = st.passNo
  return not (no and no.id == tid and no.t >= st.t - still - VEH.PASS_NO_TOL)
end

-- Whether the pending pass plan of lead track tr (st.passPlan, planned
-- since st.passSince) is late: tr stands still (fearless/parked's "same"
-- blocker: class "stopped", or "lead" below TR.STILL_V, stillFor >=
-- style.stuckWait) and the plan has not committed within style.stuckWait
-- of the own car standing still with it pending (0.4.3 (b): planned from a
-- standstill close behind the car, every line is refused "moved": the
-- standstill's anchor lets it leave the car's place, the commit's check
-- does not; a moving car's plan, e.g. a queue's waiting for its
-- "divider", is not timed). The pass then declines the car (passSkip "late") and
-- the parked probe goes round it. Once the evader commits the pass skips
-- "busy" (no decline): no ping-pong.
function VEH.passLate(tr)
  local pp, since, wait = st.passPlan, st.passSince, VEH.style().stuckWait
  if not (pp and since and since.id == pp.id and since.id == tr.id and num(wait)) then return false end
  if st.t - since.t < wait then return false end
  return num(tr.stillFor) and tr.stillFor >= wait
    and (tr.class == "stopped" or (tr.class == "lead" and (tr.speed or 0) < VEH.TR.STILL_V)) or false
end

-- Whether the pass leaves lead track tr to the parked probe (0.4.7 pass-047
-- 6c, test_vown_standing (a): with passReach 600 the pass declined a car
-- standing in the own corridor 330 m ahead, "sight", then planned it again
-- beyond the probe's reach and held it from the evader, st.passPlan, until
-- the lead stop had braked it to 65 %; 0.4.6's reach 400 declined it until
-- the probe took it): tr stands still the probe's "same" way
-- (style.stuckWait, VEH.passLate's test) and the pass declined it since it
-- stands (VEH.passFirst false), unless the evader rejected or passed it
-- (then the pass may plan it again). A pending plan of it is dropped (its
-- decision running on the evader is not cut); a committed pass keeps its
-- course (passRound is not reached).
function VEH.passYields(tr)
  local wait = VEH.style().stuckWait
  if not (num(wait) and num(tr.stillFor) and tr.stillFor >= wait) then return false end
  if not (tr.class == "stopped" or (tr.class == "lead" and (tr.speed or 0) < VEH.TR.STILL_V)) then return false end
  if VEH.passFirst(tr.id) then return false end
  local ev = st.ev
  return not (ev and ev.handled and ev.handled[VEH.PK.id(tr.id)] ~= nil)
end

-- Whether track id is one of committed manoeuvre rec's parked cars: its
-- own (rec.id, rec.list's) or a car beside them in their probes (the
-- members committed keeps, the ones parkSkip skips; 0.4.1 review 3).
function VEH.recOwns(rec, id)
  if id == nil then return false end
  for _, cn in ipairs(rec.list or {rec}) do
    if VEH.PK.id(id) == cn.id then return true end
    for _, m in ipairs(st.pkMembers and st.pkMembers[cn.id] or {}) do
      if m == id then return true end
    end
  end
  return VEH.PK.id(id) == rec.id
end

-- A committed manoeuvre whose own parked car (VEH.recOwns) holds the car
-- (the wait for it, standing still REC_BLOCK_T since the commitment or
-- since that car began to hold the wait, whichever is later: the wait's
-- cause may change within it, 0.4.1 review 4): its line does not clear the
-- car, so it is given up for a retry (VEH.evadeGiveUp) instead of waiting
-- behind it for good. Returns true when the driving path changed.
function VEH.recBlocked(c, k)
  local ev, w = st.ev, st.trafficWait
  local rec = ev and ev.rec
  local by = w and (w.by or w.id)
  if not (rec and by ~= nil and VEH.recOwns(rec, by)) then return false end
  local t0 = w.byT0 or w.t0
  if st.t - max(t0, num(rec.clock) and rec.clock or t0) < VEH.REC_BLOCK_T then return false end
  VEH.resLog(c, "abort", st.reserve or {id = rec.id}, {why = "blocked", car = by, v = round2(k.u)})
  st.reserve = nil
  return VEH.evadeGiveUp(c, k, "blocked")
end

-- Every frame (after obstacleStep): the parked car's distance on the window
-- now, the nearer of it and the radar's obstacle as the evader's (the
-- radar's stop stays the radar's: a parked car's is leadStop's), and the
-- sight scan while a parked car is decided or a reservation is held.
function VEH.parkFrame(k, c)
  if st.pkObs and st.pkObs.win ~= st.win and st.win and st.dims then st.pkObs = VEH.parkProbe(k) end
  local pk, d = st.pkObs, st.dims
  local pw = st.win and d and P.project(st.win, k.rx, k.ry, st.winHint, k.z) or nil
  if pk and pw then
    local q = P.project(st.win, pk.fx, pk.fy, pw.i, k.z)
    pk.d = q.s - (pw.s + d.front)
    if pk.d < (pk.standing and -VEH.PK.PARK_PAD or 0) then
      st.pkObs, pk = nil, nil
    else
      pk.d = max(0, pk.d)
      if not st.obstacle or pk.d < st.obstacle.d then st.obstacle = pk end
    end
  end
  -- an overtake's probe (10.5): its catch-up point, never behind the car
  local po = st.passObs
  if po and pw then
    po.d = max(0, P.project(st.win, po.fx, po.fy, pw.i, k.z).s - (pw.s + d.front))
    if not st.obstacle or po.d < st.obstacle.d then st.obstacle = po end
  end
  local R, ps = st.reserve, st.pass
  local src = st.obstacle and st.obstacle.src
  local want = src == "traffic" or src == "pass" or (R and not R.crossed and not R.pass and not R.kept)
    or (ps and not ps.crossed and ps.plan.mode == "oncoming") or VEH.passWanted()
  local style = VEH.style()
  -- (the long window kept over the whole pass or reservation, past the
  -- divider too: the way back is planned on it; not for a reservation kept
  -- only for the body over the divider: no manoeuvre is planned any more)
  local long = want or (R ~= nil and R.kept ~= "across") or (ps and ps.plan.mode == "oncoming")
  local wlen = long and pw and (style.trackRange or 400) + VEH.WANT_S * max(k.u, 0) + VEH.RS.SIGHT_MOVE or nil
  -- (q124c) a near plan, pending or under way: the ground to its return and the braking after it as well
  local np = ps and ps.plan.mode == "near" and ps.plan or VEH.passWanted() and st.passPlan or nil
  local nw = np and pw and VEH.nearWinNeed(np, pw, max(k.u, 0)) or nil
  if nw and (not wlen or nw > wlen) then wlen = nw end
  VEH.winWant(c, wlen, max(k.u, 0))
  -- (0.4.8 fix L) the scan runs while the car drives, wanted or not, and is taken only while wanted: a lead that
  -- appears right after another at speed finds the result in force, not a scan begun with it
  local sight = VEH.sightScan(k, pw)
  st.sightDist, st.sightNow = want and sight or nil, sight -- (sightNow: past the divider too, VEH.passStretch)
end

-- The sight scan's step on the window now (fearless/reserve sightStep, style.sightRays a call, more at speed) and
-- its result in force; pw the car's place on st.win (nil: projected here). Every frame from VEH.parkFrame, lead or
-- not (0.4.8 fix L: the customer's scintilla shadow run, 46-86 m/s and a car every 2-4 s, held "sight" with no
-- result: the next lead came before a scan begun with it was done); VEH.passRound's first round for a lead takes it
-- before parkFrame has exposed it (a second call in a frame casts style.sightRays more at most).
function VEH.sightScan(k, pw, minClear)
  local d = st.dims
  pw = pw or st.win and d and P.project(st.win, k.rx, k.ry, st.winHint, k.z) or nil
  if not pw then return nil end
  local style = VEH.style()
  st.sightS = st.sightS or VEH.RS.sightNew()
  return VEH.measure(VEH.costMeter(), "reserve_sight", VEH.RS.sightStep, st.sightS, st.win, {s = pw.s, front = d.front}, style.trackRange or 400, VEH.ray,
    style, st.t, {rhd = st.rhd == true, minClear = minClear})
end

-- The window GE cuts reaches ~300 m ahead below ~29 m/s (fearless/window
-- length), and the sight never reaches past its end (fearless/reserve
-- sightStep): while the sight is wanted (and over the pass or the
-- reservation it is wanted for) the car asks GE for a window as
-- long as the tracking's range plus the travel before it is replaced
-- (WANT_S s) and the result's move tolerance; len nil: no longer wanted.
-- Sent on a change (in WANT_STEP m) and every WANT_EVERY s while wanted
-- (GE holds a want 2 s: win_want).
-- v: the car's speed; at it the window is also wanted as long as the
-- profile's braking needs (VEH.brakeWant).
VEH.WANT_S, VEH.WANT_STEP, VEH.WANT_EVERY = 2, 50, 1
function VEH.winWant(c, len, v)
  local bw = VEH.brakeWant(v)
  if bw and (not len or bw > len) then len = bw end
  len = len and math.ceil(len / VEH.WANT_STEP) * VEH.WANT_STEP or nil
  if len == st.winWant and (not len or st.t - (st.winWantT or -math.huge) < VEH.WANT_EVERY) then return end
  st.winWant, st.winWantT = len, st.t
  if type(c) == "table" and type(c.send) == "function" then c.send("win_want", st.runId, {len = len or 0}) end
end

-- A window long enough for the car's braking (0.4.3 P): GE's length
-- (fearless/window length) is sized with WIN.DECEL 2.5 m/s^2; under a
-- lower profile braking (luxsedan ~1.7) even a full window's end bound the
-- speed and the car cruised on its ramp. Wanted: the braking distance with
-- the profile's braking at v (st.lim, this frame's limits) plus
-- WIN.DELAY_S s of travel and WANT_MARGIN m; nil when GE's own length
-- covers it. GE caps a want at WIN.MAX_LEN. Earth's local route end is not
-- lengthened by it (that end moves on: VEH.endV).
VEH.WANT_MARGIN = 100
function VEH.brakeWant(v)
  local a = st.lim and st.lim.brake
  if not (num(v) and v > 0 and num(a) and a > 0) or st.mode ~= "drive" then return nil end
  local want = v * v / (2 * a) + v * WIN.DELAY_S + VEH.WANT_MARGIN
  if want <= WIN.length(v) then return nil end
  return min(want, WIN.MAX_LEN)
end

-- The overtake of a slower car ahead (docs/v0.4-traffic-plan.md 3.7, 5, 10.5) --------------------
-- The car ahead in the own lane (st.lead, class "lead" or "stopped") is
-- planned at each new observation (fearless/pass plan on the window with
-- the wish profile: no following bound) and, when the plan's gates pass,
-- its lane closed over [sIn, sEnd] is the evader's third obstacle source
-- (st.passObs, src "pass"). The candidate is accepted (VEH.passAccept) when
-- the oncoming lane's interval is free and seen (as a parked car's pass),
-- the moving footprints validate and a way back exists (or (a)'s margin is
-- wide). Committed (st.pass), the passed cars leave leadStop and each
-- observation checks the pass again (VEH.passStep): before the divider a
-- failure aborts (retried, following again); after it (a) goes on while it
-- validates, else the locked choice of (a) or the way back (b): braking
-- behind the lead (st.passCaps) and back into the lane behind it.

-- A number for the log (nil when not finite).
function VEH.n2(x) return num(x) and round2(x) or nil end

-- Path samples within JUNCTION_R of the window's main crossings (q114,
-- window markCrossings) carry p.junction = true (fearless/path build
-- resamples the route; once per path).
function VEH.junctions(path)
  if type(path) ~= "table" or path.jMarked then return end
  path.jMarked = true
  WIN.markCrossings(path, path.srcPts or {}, VEH.JUNCTION_R, P.project)
end

-- Whether the window's points carry lane counts somewhere (cached on the path).
function VEH.laneKnown(path)
  if path.laneKnown == nil then
    path.laneKnown = false
    for _, p in ipairs(path.srcPts or {}) do
      if num(p.lf) then
        path.laneKnown = true
        break
      end
    end
  end
  return path.laneKnown
end

-- Whether the passing side beside the lead (track tr) fits the own car on a
-- road without lane counts (0.4.3 5f): from the lead's inner side (its
-- measured d and width on the traffic centre, the oncoming side rhd-aware)
-- to the road's edge on that side (the narrower half-width of the car's
-- place, hwCar, and the lead's) at least the car's width + the pass's side
-- gap (style.passSideGap, else sideGap) + the tracking floor + the pass
-- line's edge margin (fearless/pass fits, edge).
-- With s (the own car's place on st.win) the edge margin may be the
-- shoulder's where VEH.passShoulder's gates pass (0.4.7 S).
-- Returns fit, {hw, room, need, shoulder} for the "fit" skip.
function VEH.passFits(tr, hwCar, s)
  local sh = s ~= nil and VEH.passShoulder(s) or false
  return VEH.PS.fits(tr, hwCar, st.dims.halfWidth, VEH.style(), st.rhd == true, sh)
end

-- The pass's shoulder (0.4.7 S, fearless/pass SHOULDER: the body up to 0.5 m
-- beyond the paved edge on the passing side) where its gates pass: no
-- oncoming car within the meeting reach (fearless/pass shoulderFree; plan's
-- reach, without one the fit's) and no bad edge-map record of the passing
-- side and its outer survey flat beyond hw + SHOULDER over the pass (plan
-- sIn..sEnd; without one s..s + PASS_SHOULDER_AHEAD; fearless/cons
-- shoulderGround). The solved line beyond the lane mode's bounds is
-- ground-probed as every pass line. Returns ok, why ("oncoming" | "ground" |
-- "survey").
VEH.PASS_SHOULDER_AHEAD = 100
function VEH.passShoulder(s, plan)
  local sty = VEH.style()
  if not (st.win and st.win.pts) then return false, "path" end
  if not VEH.PS.shoulderFree(st.traffic, st.win, {s = s}, plan, st.t, sty) then return false, "oncoming" end
  -- (pass-047 6, Codex M3: the body's whole sweep, the swing out from the
  -- car and the return wedge to sRet too)
  local s0 = plan and min(s, plan.sIn or s) or s
  local s1 = plan and max(plan.sEnd or s, plan.sRet or s) or s + VEH.PASS_SHOULDER_AHEAD
  local ok, why = CN.shoulderGround(st.edgeMap, st.win.pts, s0, s1, st.rhd == true and 1 or -1, VEH.PS.SHOULDER)
  if not ok then return false, why end
  return true
end

-- (0.4.7 pass-047 6, Codex M3) Whether the candidate's line (sol.path from
-- sol.s to the view's sRet) puts the body beyond the passing side's paved
-- edge margin (fearless/pass edge()) on the window: the line needs the
-- shoulder, its gates are checked again at the acceptance.
VEH.PASS_SHOULDER_TOL = 0.05 -- m
function VEH.passLineShoulder(sol, view)
  local win, pts = st.win, sol and sol.path and sol.path.pts
  if not (win and type(pts) == "table" and num(sol.s)) then return false end
  local dir, half, e = st.rhd == true and 1 or -1, st.dims.halfWidth, VEH.PS.edge()
  local sEnd = view and num(view.sRet) and view.sRet or math.huge
  local hint = nil
  for i = 1, #pts do
    local q = pts[i]
    if num(q.s) and q.s >= sol.s and q.s <= sEnd and num(q.x) and num(q.y) then
      local pq = P.project(win, q.x, q.y, hint, q.z)
      hint = pq.i
      local hw = P.pointAt(win, pq.s).hw
      if num(hw) and dir * pq.lat + half > hw - e + VEH.PASS_SHOULDER_TOL then return true end
    end
  end
  return false
end

-- (q124c) The near side's pass over the shoulder (fearless/shoulder plans it, docs/briefs/q124b_hookup.md). The
-- planner's lateral frame is right-hand traffic's (rhd true there = right-hand traffic), the car's st.rhd is
-- the opposite: its near side is the left one with st.rhd.
VEH.SH = require("fearless/shoulder")
VEH.NEAR_BEHIND, VEH.NEAR_AHEAD, VEH.NEAR_REACH = 10, 40, 4 -- m: the room's start behind the car and its end beyond the plan's, the most the cells reach
VEH.NEAR_REACH_MAX = 450 -- m: the room's longest stretch ahead (fearless/edge REACH_MAX)
VEH.NEAR_STEP = 0.2 -- s between the committed pass's re-plans
VEH.NEAR_RETRY_T = 0.3 -- s between a refused near plan's retries for the same lead
VEH.NEAR_LAG = 60 -- m: a refusal this near the ordinary survey's end may be the outer survey lagging

-- The near side's room beside the window's route from s0 to s1: {s, e, eP} per surveyed sample (the flat extent
-- from the route, the paved part: the material proof mxR, else the given width), and the least extent beyond hw.
-- (q136) The flat extent reaches a flat grass / gravel / dirt shoulder (the window's sxL, sxR, edge outerLaterals
-- shoulder): e beyond eP is the shoulder, whose grip the plan takes as "level" ground. Each row also carries, for
-- the log, wide (the widened extent carried it), f (the flat extent), mx and sx (the window's extents).
function VEH.nearRoom(s0, s1)
  local win = st.win
  if not (win and win.pts and st.edgeMap) then return {} end
  local sub = {}
  for _, p in ipairs(win.pts) do
    if p.s >= s0 and p.s <= s1 then sub[#sub + 1] = p end
  end
  if #sub < 2 then return {} end
  local left = st.rhd == true
  local out = EDGE.outerLaterals(st.edgeMap, sub, nil, {shoulder = true})
  local flat, wide = left and out.fL or out.fR, left and out.xL or out.xR
  local room = {}
  -- (the widened extent needs the outer records on both sides of a sample: beyond the last sample that has it the
  -- outer survey lags behind the inner and only the first ring's flat extent shows, which is no measure of the
  -- ground there: unknown, never room and never "narrow"; without any widened sample the flat extent is all there is)
  local last = 0
  for i = 1, #sub do
    if wide[i] then last = i end
  end
  for i, p in ipairs(sub) do
    -- (the widened extent where the material proof and the records carry it, else the flat one)
    local f = p.hwGiven ~= false and num(p.hw) and (wide[i] or (last == 0 or i <= last) and flat[i]) or nil
    if f then
      local mx, sx
      if left then mx, sx = p.mxL, p.sxL else mx, sx = p.mxR, p.sxR end
      room[#room + 1] = {s = p.s, e = max(f, p.hw), eP = num(mx) and min(max(mx, p.hw), f) or p.hw, hw = p.hw,
        wide = wide[i] ~= nil, f = flat[i], mx = mx, sx = sx}
    end
  end
  return room
end

-- A track's sideways speed (m/s, right-positive): its velocity on the normal of the path where pq (its projection
-- onto that path) is, so a car that follows its lane through a bend reads about 0. 0 without a velocity.
-- (The road's direction at the car as the tracker reads it, tr.pr: the own line swinging to the shoulder is tilted
-- 1-2 degrees from it, 0.5 m/s of a 15 m/s car's speed; pq's own tangent only without it.)
function VEH.nearVlat(tr, pq)
  local yaw = tr.pr and tr.pr.yaw
  if num(yaw) and num(tr.vx) and num(tr.vy) then return tr.vx * math.sin(yaw) - tr.vy * math.cos(yaw) end
  if not (num(tr.vx) and num(tr.vy) and num(pq.tx) and num(pq.ty)) then return 0 end
  return tr.vx * pq.ty - tr.vy * pq.tx
end

-- The planner's inputs: ego, the passed cars (plan.cars), the others ahead, obstacles, opts. nil, why when
-- the window or the traffic picture is no basis.
-- (The planner's lateral frame is the raw road centre line's, the room's and plan.cars' d; a window's projection
-- reads from its driving line, which lies dev off it: pq.lat + devAt is the road frame.)
function VEH.nearInputs(plan, pw, v, now)
  local d, win = st.dims, st.win
  local ego = {s = pw.s + (d.front - d.rear) / 2, lat = pw.lat + devAt(win, pw), v = v, hl = (d.front + d.rear) / 2,
    hw = d.halfWidth}
  local ids = VEH.passIds(plan)
  local cars, others, obstacles = {}, {}, {}
  local sRet = plan.sRet
  if now then
    -- under way: the cars and the return's end now, on the current window
    local q = P.pointAt(plan.path, plan.sRet)
    sRet = P.project(win, q.x, q.y, nil, q.z).s
    for _, id in ipairs(plan.ids) do
      local tr = st.traffic.tracks[id]
      if tr and num(tr.x) and num(tr.y) then
        local pq = P.project(win, tr.x, tr.y, nil, tr.z)
        local age = num(tr.t) and max(0, st.t - tr.t) or 0
        local vc = (tr.speed or 0) * (tr.cosPsi or 1)
        cars[#cars + 1] = {s = pq.s + vc * age, lat = pq.lat + devAt(win, pq), v = vc, hl = (tr.len or 4.5) / 2,
          hw = (tr.wid or 1.9) / 2, vlat = VEH.nearVlat(tr, pq)}
      end
    end
  else
    for _, cr in ipairs(plan.cars) do
      local tr = st.traffic.tracks[cr.id]
      local pq = tr and num(tr.x) and num(tr.y) and P.project(win, tr.x, tr.y, nil, tr.z)
      cars[#cars + 1] = {s = cr.s, lat = cr.d, v = cr.v, hl = cr.hl, hw = cr.hw, vlat = pq and VEH.nearVlat(tr, pq) or 0}
    end
  end
  local reach = sRet - pw.s + VEH.NEAR_AHEAD
  for id, tr in pairs(st.traffic.tracks) do
    if not ids[id] and (tr.class == "lead" or tr.class == "stopped" or tr.class == "parked") and num(tr.x) and num(tr.y) then
      local q = P.project(win, tr.x, tr.y, nil, tr.z)
      if q.s > ego.s and q.s < ego.s + reach then
        local c = {s = q.s, lat = q.lat + devAt(win, q), v = (tr.speed or 0), hl = (tr.len or 4.5) / 2, hw = (tr.wid or 1.9) / 2}
        if tr.class == "parked" then
          obstacles[#obstacles + 1] = {s = c.s - c.hl, s2 = c.s + c.hl, lat = c.lat, w = c.hw, kind = "parked"}
        end
        others[#others + 1] = c
      end
    end
  end
  for _, p in ipairs(win.pts) do
    if p.s > ego.s and p.s < ego.s + reach and p.junction == true then
      obstacles[#obstacles + 1] = {s = p.s - 5, s2 = p.s + 5, kind = "side_road"}
    end
  end
  -- (as far as the survey reaches: the planner's own return, the car accelerating, may lie beyond the plan's)
  local room = VEH.nearRoom(ego.s - VEH.NEAR_BEHIND, max(sRet + VEH.NEAR_AHEAD, ego.s + VEH.NEAR_REACH_MAX))
  -- (the car gains aAcc up to the wish speed meanwhile: the pass may start from following, the surplus is the speed beside)
  local a = plan.abilities and plan.abilities.aAcc
  local opts = {rhd = st.rhd ~= true, others = others, obstacles = obstacles, vMax = max(v, num(plan.vWish) and plan.vWish or v),
    aAcc = num(a) and a or nil}
  -- (q163) off 100 % (a bolder level: narrower, below it wider) a strip, a smaller gap beside the car and less speed surplus (the planner's ABS clamps)
  local f = VEH.levelF()
  if f ~= 0 then
    local D, K = VEH.SH.DEFAULT, VEH.Q163
    opts.strip, opts.side, opts.surplus = D.strip - K.STRIP_CUT * f, D.side - K.SIDE_CUT * f, D.surplus - K.SURPLUS_CUT * f
  end
  return ego, cars, room, opts
end

-- Whether the oncoming plan's lane is clearly free: no oncoming car known on the path and the sight at the
-- plan's full need (the near side is tried otherwise). (q103 phase B review) Below 100 % the need is the level's
-- scaled one (VEH.passSightScale): the oncoming lane the acceptance would refuse for its extra sight is not clear.
function VEH.nearClear(plan)
  local k = VEH.passCalm() and VEH.passSightScale(plan) or 1
  return plan.mode == "oncoming" and not plan.oncAny and num(st.sightDist) and num(plan.need)
    and st.sightDist >= plan.need * k
end

-- A near-side plan for the lead: PS.plan on the lanes-like footing (plan.mode "near", no oncoming lane, no sight),
-- accepted by the planner. Returns the plan, or nil and why.
function VEH.nearPlan(pw, v, wish, abilities, id)
  if not (st.edgeMap and st.win and st.dims and st.traffic) then return nil, "survey" end
  local plan, why, gain = VEH.PS.plan(st.traffic, st.win, wish, {s = pw.s, v = v, dims = st.dims, lat = pw.lat},
    VEH.style(), {id = id, now = st.t, rhd = st.rhd == true, stopA = stopCap(), near = true})
  if not plan then return nil, why, gain end
  if plan.mode ~= "near" then return nil, "mode" end
  plan.abilities = abilities
  local ego, cars, room, opts = VEH.nearInputs(plan, pw, v)
  local res = VEH.SH.plan(ego, cars, room, opts)
  if not (res and res.ok) then
    -- (the refusal at the survey's far end, or for a speed the ground's length asks for: the survey is the limit,
    -- the far survey is asked for, fearless/edge REACH_FAR_T; a refusal nearer the car stands on what is known)
    local vc = 0
    for _, c in ipairs(cars) do vc = max(vc, c.v) end
    local atEnd = res and (res.why == "unknown" or res.s and res.s - ego.s > max(EDGE.REACH, EDGE.REACH_T * v) - VEH.NEAR_LAG
      or res.why == "speed" and opts.vMax >= vc + (opts.surplus or VEH.SH.DEFAULT.surplus))
    -- (only where the far reach brings NEAR_LAG m more than the ordinary one: below ~26 m/s it is the same ground, and
    -- the records beyond the ordinary reach change what the other drivers' line and meeting caps know)
    local gain = min(EDGE.REACH_MAX, EDGE.REACH_FAR_T * v) - max(EDGE.REACH, EDGE.REACH_T * v)
    local ob = atEnd and gain >= VEH.NEAR_LAG and OB()
    if ob and ob.edgeFar then ob.edgeFar(st.runId) end
    -- (q136, the log: the room's sample at the refusal, the numbers the shoulder question turns on)
    if res then
      res.rn = #room
      local row
      for _, r in ipairs(room) do
        if res.s and r.s <= res.s then row = r else break end
      end
      if row then res.hw, res.wide, res.fR, res.mx, res.sx = row.hw, row.wide, row.f, row.mx, row.sx end
    end
    return nil, "near_" .. tostring(res and res.why), res
  end
  if res.k < #cars then return nil, "near_group", res end
  -- the cells reach over the surveyed ground beside the track's held stretch
  local reach = VEH.NEAR_REACH
  for _, r in ipairs(room) do
    if r.s >= res.sHoldA - 5 and r.s <= res.sHoldB + 5 then reach = min(reach, r.e - r.hw) end
  end
  plan.near, plan.nearReach, plan.alts = res, max(0, reach), nil
  return plan
end

-- (q124c) The start record's near-side fields (the planner's numbers: what brain/learn trains the side's head on).
function VEH.nearTag(plan, f)
  local r = plan.near
  if r then
    f.side, f.uOut, f.vNeed, f.surplus = "near", VEH.n2(r.uOut), VEH.n2(r.vNeed), VEH.n2(r.surplus)
    f.gapStart, f.tIn, f.tOut, f.kind, f.reach = VEH.n2(r.gapStart), VEH.n2(r.tIn), VEH.n2(r.tOut), r.kind, VEH.n2(plan.nearReach)
  end
  return f
end

-- The end record's near-side fields: the least body gap to a passed car (nil: never abeam in the checks).
function VEH.nearDone(ps, f)
  if ps.plan.mode == "near" then f.side, f.sideGap = "near", VEH.n2(ps.nearSide) end
  return f
end

-- (q124c) The guard's skip for the cars a committed near pass is passing (added to out): while the committed line
-- clears the car's body by at least the planner's least side margin and the car does not move towards the near side
-- faster than the planner's drift limit, the guard has nothing to brake for (the gap planned beside the car is
-- 0.5-0.6 m, under the guard's own margin: it braked the car for the car it was passing). A car that drifts into
-- the line or leaves less room stays the guard's.
-- (q129) The cars of the running pass that the own body is already beside (fearless/guard opts.passing: their narrow
-- envelope while they hold their line): the own body's side gap to it now, both in the window's road frame (lat +
-- devAt), at least GUARD_PASS_SIDE. A committed outward line can also clear a car still ahead. The guard still
-- sweeps both bodies and restores the full envelope for lateral drift.
VEH.GUARD_PASS_SIDE = 0.1 -- m
function VEH.guardPassing(pr)
  local ps, d, win = st.pass, st.dims, st.win
  local plan = ps and ps.plan
  local ids = plan and plan.ids
  if type(ids) ~= "table" or #ids == 0 or not (d and win and st.path and st.traffic and pr and num(pr.s)) then return nil end
  local q = P.pointAt(st.path, pr.s)
  local lat0 = num(pr.lat) and pr.lat or 0
  local ox, oy = q.x + lat0 * q.ty, q.y - lat0 * q.tx
  local po = P.project(win, ox, oy, nil, q.z)
  local own = po.lat + devAt(win, po)
  local outward = plan.mode == "oncoming" and not ps.done and not ps.early
    and (not ps.choice or ps.choice == "a") and VEH.picOk()
  local side = st.rhd == true and 1 or -1
  ps.guardGen = ps.guardGen or {}
  local out = nil
  for _, id in ipairs(ids) do
    local tr = st.traffic.tracks[id]
    if tr and num(tr.x) and num(tr.y) and not tr.velBad and not tr.vUnk then
      ps.guardGen[id] = ps.guardGen[id] or tr.gen
      if ps.guardGen[id] == tr.gen then
        local pq = P.project(win, tr.x, tr.y, nil, tr.z)
        local width = d.halfWidth + (tr.wid or 1.9) / 2
        local gap = abs(pq.lat + devAt(win, pq) - own) - width
        if gap < VEH.GUARD_PASS_SIDE and outward and tr.class == "lead" and not tr.dirBad
          and pq.s - (tr.len or 4.5) / 2 > po.s + d.front
          and (not num(tr.accel) or tr.accel > -VEH.GD.LEAD_BRAKE_A) then
          -- the side gap between the bodies across the pass line: the car's lateral offset from the line less the
          -- own (lat0), so an own car off its line toward the passed car keeps the full envelope (q132 review)
          local onLine = P.project(st.path, tr.x, tr.y, nil, tr.z)
          gap = -side * (onLine.lat - lat0) - width
        end
        if gap >= VEH.GUARD_PASS_SIDE then
          out = out or {}
          out[id] = true
        end
      end
    end
  end
  return out
end

function VEH.nearGuardSkip(out)
  local ps, d = st.pass, st.dims
  if not (ps and ps.plan and ps.plan.mode == "near" and ps.plan.ids and d and st.path and st.traffic) then return out end
  local dir = st.rhd == true and -1 or 1
  for _, id in ipairs(ps.plan.ids) do
    local tr = st.traffic.tracks[id]
    if tr and num(tr.x) and num(tr.y) then
      -- (the car's lateral from the line: the near side is dir's, the car lies on the other)
      local pq = P.project(st.path, tr.x, tr.y, nil, tr.z)
      local gap = -dir * pq.lat - d.halfWidth - (tr.wid or 1.9) / 2
      local drift = dir * VEH.nearVlat(tr, pq)
      if gap >= VEH.SH.ABS.side and drift <= VEH.SH.DRIFT then
        out = out or {}
        out[id] = true
      end
    end
  end
  return out
end

-- The committed near pass's check, every NEAR_STEP s: the planner asked again from the cars' and the own state now.
-- A refusal that means the way is closing (VEH.NEAR_ABORT) twice running ends the pass: back behind the passed car
-- while the own front is behind it, else the speed capped to the passed car's so the body drops back (the guard
-- brakes for what is beside it); once ahead of it the return goes on. Returns passEnd's result or nil.
VEH.NEAR_ABORT = {drift = true, narrow = true, shoulder_end = true, traffic = true, side_road = true, post = true,
  fence_end = true, parked = true}
function VEH.nearStep(c, k, pr, lead)
  local ps, plan, d = st.pass, st.pass.plan, st.dims
  if ps.nearT and st.t - ps.nearT < VEH.NEAR_STEP then return nil end
  ps.nearT = st.t
  local v = max(k.u, 0)
  local pw = P.project(st.win, k.rx, k.ry, st.winHint, k.z)
  local ego, cars, room, opts = VEH.nearInputs(plan, pw, v, true)
  if #cars == 0 then return nil end
  -- (the line the car drives was accepted by nearLineOk with the edge margin less PASS_SHOULDER_TOL: the planner's
  -- ground check under way holds the same, else a line that rides on that margin reads "narrow" from its own state)
  opts.edge = VEH.SH.DEFAULT.edge - VEH.PASS_SHOULDER_TOL
  -- (the body gap to a passed car while the bodies overlap along the road: the pass's least, logged at its end)
  for _, cc in ipairs(cars) do
    if abs(ego.s - cc.s) < ego.hl + cc.hl then
      ps.nearSide = min(ps.nearSide or math.huge, abs(ego.lat - cc.lat) - ego.hw - cc.hw)
    end
  end
  local res = VEH.SH.plan(ego, cars, room, opts)
  if res and res.ok and res.k < #cars and res.first then res = res.first end -- (the line passes the whole group)
  local ob = OB()
  if ob and ob.edgeFar then ob.edgeFar(st.runId) end
  local leadRear = lead and lead.s - lead.hl or nil
  local behind = leadRear and pr.s + d.front <= leadRear - (VEH.style().minGap or 4) and not VEH.nearBeside(pr)
  local bad = res and not res.ok and VEH.NEAR_ABORT[res.why] and res.why or nil
  -- (a cap of this pass's own (VEH.nearCap) holds the car back: any refusal then, not only the closing ones, ends the
  -- pass behind the car, else it would trail it on the side line at the capped speed)
  if not bad and ps.nearCap and behind and res and not res.ok and res.why then bad = res.why end
  if res and res.ok then
    ps.nearBad, ps.nearGap = nil, min(ps.nearGap or math.huge, res.gapStart or math.huge)
    -- (the way is open again: the cap that held the car back goes, not within NEAR_CAP_T of its last renewal: a stale
    -- traffic picture that makes every other check ok must not flip the cap on and off)
    if ps.nearCap and st.t - ps.nearCapT >= VEH.NEAR_CAP_T then
      ps.nearCap, ps.nearWhy, st.profDirty = nil, nil, true
    end
  end
  if not bad then ps.nearBad = nil return nil end
  ps.nearBad = (ps.nearBad or 0) + 1
  if ps.nearBad < 2 then return nil end
  if behind then
    return VEH.passEnd(c, k, "back", "near_" .. bad, {v = VEH.n2(v), at = VEH.n2(res.s)}, true)
  end
  if lead and pr.s - d.rear < lead.s + lead.hl then VEH.nearCap(c, k, pr, lead.v, bad) end
  return nil
end

-- (q124c) The way beside the passed car is closing: the speed capped below its speed so that the body drops back
-- behind it (the line stays, the guard brakes for what is beside it). The cap is the pass's own (ps.nearCap, next to
-- st.passCaps in rebuildProfile): only nearStep removes it, when a later check is ok again.
VEH.NEAR_STAND_T = 3 -- s
VEH.NEAR_CAP_DV, VEH.NEAR_CAP_T = 3, 1 -- m/s below the passed car's speed, s a cap holds at least
function VEH.nearCap(c, k, pr, vCar, why)
  local ps = st.pass
  local vC = max(0, (num(vCar) and vCar or 0) - VEH.NEAR_CAP_DV)
  local old = ps.nearCap
  if not (old and old.path == st.path and abs(old[3] - vC) < 0.2 and abs(old[1] - (pr.s - 50)) < 20) then
    ps.nearCap, st.profDirty = {pr.s - 50, pr.s + 200, vC, path = st.path}, true
  end
  ps.nearCapT = st.t
  if ps.nearWhy ~= why then
    ps.nearWhy = why
    VEH.passLog(c, {phase = "near_brake", id = ps.plan.id, why = why, v = VEH.n2(max(k.u, 0)), vC = VEH.n2(vC)})
  end
end

-- (q124c) The passed car, if any, whose body the own body overlaps along the road with minGap to spare in front:
-- there no abort may take the side line away (the lane line leads into the car). Returns its speed (the least of
-- those beside), or nil: behind all of them (the return behind) or ahead of them (the return goes as now).
function VEH.nearBeside(pr)
  local ps, d = st.pass, st.dims
  if not (ps and ps.plan and ps.plan.mode == "near" and ps.plan.ids and d and pr) then return nil end
  local lo, hi, vB = pr.s - d.rear, pr.s + d.front + (VEH.style().minGap or 4), nil
  for _, id in ipairs(ps.plan.ids) do
    local cr = VEH.passCar(id)
    if cr and cr.s - cr.hl < hi and cr.s + cr.hl > lo then vB = min(vB or math.huge, cr.v) end
  end
  return vB
end

-- Whether the solved line stays on the surveyed ground (the body's near side up to the sample's extent less the
-- planner's edge margin) from its start to the plan's return. Returns ok, s of the first sample that does not.
function VEH.nearLineOk(sol, plan)
  local pts = sol and sol.path and sol.path.pts
  if not (pts and num(sol.s) and plan.near) then return false end
  -- (the line's own s and the window's differ: everything is compared on the window the room is made from)
  local p0 = P.pointAt(sol.path, sol.s)
  local s0 = P.project(st.win, p0.x, p0.y, nil, p0.z).s
  local room = VEH.nearRoom(s0 - VEH.NEAR_BEHIND, plan.sRet + VEH.NEAR_AHEAD)
  local dir, half = st.rhd == true and -1 or 1, st.dims.halfWidth
  local edge = VEH.SH.DEFAULT.edge
  local hint = nil
  for i = 1, #pts do
    local q = pts[i]
    if num(q.s) and q.s >= sol.s and num(q.x) and num(q.y) then
      local pq = P.project(st.win, q.x, q.y, hint, q.z)
      hint = pq.i
      if pq.s > plan.sRet then break end
      -- (the room's frame is the raw road centre line's; the sample's extent holds VEH.SH.STEP_MAX m at most: beyond it
      -- the ground is unknown, no room)
      local e = VEH.SH.roomAt(room, pq.s)
      if not e or dir * (pq.lat + devAt(st.win, pq)) + half + edge > e + VEH.PASS_SHOULDER_TOL then return false, pq.s end
    end
  end
  return true
end

-- The wish profile on path from s at v (fearless/pass plan's prof): the
-- driving profile's build without the car ahead's stop, its comfort target,
-- the way back's caps and the lane mode's meeting caps (st.laneCaps, 0.4.3
-- L3: an oncoming car is the pass's own feasibility check, not a reason for
-- "gain"). With driven = the passed cars' ids (the acceptance's check of
-- a candidate, 0.4.3 Q2-c) the lane mode's caps stay: the profile the car
-- drives once committed on that path (the passed cars' leadStop, comfort
-- target and a late way in's slow cap for them off, st.slowOff; the other
-- lane caps and the path's passage caps on).
-- The driving profile and its state stay as they were (departProf's cache
-- compares the same st.laneCaps table).
VEH.WISH_KEYS = {"path", "prof", "profG", "profDirty", "obsHard", "limName", "leadStopS", "comfortV", "goalS",
  "passCaps", "laneCaps", "slowOff", "gapLead", "gapRoomOn", "profOver", "profOverId"} -- (q103: the live plan's scale mark)
-- With driven, the car leadStep follows once the passed cars are skipped
-- (0.4.5 PA: the next car ahead of the group) keeps its stop and comfort
-- target, as the committed rounds' profile does; its id and stop are the
-- second and third values. (0.4.5 PD) A moving one's stop is no fixed wall:
-- the profile has none for it and carries prof.lead = {s = its stop now,
-- v = its speed, a = stopCap(), r = its rear, ca, style: the follow target,
-- no comfortV} (fearless/guard egoTrack follows its motion: the return
-- into the gap behind it, fearless/pass plan.gap); its speed is the fourth
-- value (nil: standing, the stop in the profile as leadStep's).
function VEH.wishProf(path, s, v, driven, plan)
  local saved = {}
  for i, key in ipairs(VEH.WISH_KEYS) do saved[i] = st[key] end
  st.path, st.leadStopS, st.comfortV, st.passCaps, st.gapLead, st.gapRoomOn = path, nil, nil, nil, nil, nil
  local lid, lstop, lv, lgap = nil, nil, nil, nil
  if driven then
    st.slowOff = driven
    st.leadStopS, st.comfortV, lid, lv, lgap = VEH.wishLead(path, s, v, driven, plan)
    lstop = st.leadStopS
    -- (a moving one: its stop and follow target in prof.lead, by its motion)
    if lv then st.leadStopS, st.comfortV = nil, nil end
  else
    st.laneCaps = nil
  end
  if path == st.win then st.goalS = st.goalW end
  local g = frozenCtx(gripCtx(st.profile))
  g.power = function(vv, a) return VEH.passAccel(vv, a, g.shoulder) end
  -- (0.4.8 N3: the racing share on a loose surface, dirLimit's g.race)
  g.race = true
  -- (0.4.8 fix F3) without the live comfort entry (a ramp from the car's
  -- speed now, not the hypothesis'), restored after
  local ce = VEH.entrySave()
  st.comfortIn = nil
  rebuildProfile(g, s, v)
  VEH.entryRestore(ce)
  local prof = st.prof
  if lv then
    prof.lead = {s = lstop, v = lv, a = stopCap(), r = s + st.dims.front + lgap, ca = VEH.comfortStop({i = 1}, lstop),
      style = VEH.style(), aL = VEH.leadBraking(lid), D = VEH.style().leadDecelMax, slot = VEH.gapSlotOf(plan, lid)}
  end
  for i, key in ipairs(VEH.WISH_KEYS) do st[key] = saved[i] end
  return prof, lid, lstop, lv
end

-- (0.4.5 PA) The lead on path from s at v with the passed cars (ids) skipped
-- as leadStep skips them once committed (VEH.parkSkip's "pass"): its stop
-- (fearless/guard leadStop, the held cars kept), comfort target (unfiltered:
-- the commitment drops the old one) and id, or nil. st.path is path
-- (VEH.wishProf). Read at the acceptance's moment: a car that comes within
-- the line later is fearless/pass plan's (its group's stop rule). The
-- fourth value: its speed along the path when it moves (at least
-- TR.STILL_V, not "stopped" nor "parked"), else nil; the fifth its gap
-- (its rear less the own front). plan: a gap pass's (VEH.gapHold).
function VEH.wishLead(path, s, v, ids, plan)
  local skip = {}
  for k2, v2 in pairs(VEH.parkSkip() or {}) do skip[k2] = v2 end
  for _, id in ipairs(ids) do skip[id] = "pass" end
  -- (the followed cars' holds, VEH.leadHoldIds without its releases)
  local hold = nil
  for hid in pairs(st.leadHold or {}) do
    hold = hold or {}
    hold[hid] = true
  end
  hold = VEH.gapHold(hold, plan)
  local style = VEH.style()
  local stopS, id, vL, gap = VEH.GD.leadStop(st.traffic, path, {s = s, v = v, dims = st.dims, stopA = stopCap()}, style,
    skip, hold)
  if not stopS then return nil end
  local tr = st.traffic.tracks[id]
  local moving = tr and tr.class ~= "stopped" and tr.class ~= "parked" and num(vL) and vL >= VEH.TR.STILL_V
  return stopS, (VEH.GD.comfort(gap, v, vL, VEH.comfortStop({i = 1}, stopS), style)), id, moving and vL or nil, gap
end

-- (0.4.5 PD) The live gap pass's front car as prof.lead (fearless/guard
-- egoTrack) when id is it and it moves (at least TR.STILL_V, not "stopped"
-- nor "parked"), until the pass is done; else nil. stopS, vL, gap:
-- fearless/guard leadStop's for it at pr (the rear axle on st.path), v the own speed.
-- (0.4.7 pass-047 5, 2) With the slot model (prof.lead.slot); after a
-- done gap pass (st.gapEase, VEH.gapEaseOn) the same car is that model
-- while the ease lasts (VEH.gapEase: ease = true), so the stop wall of the
-- normal following does not brake the car hard out of the slot.
function VEH.gapLead(pr, id, stopS, vL, gap, style, v)
  local ps = st.pass
  local gp = ps and not ps.done and ps.plan and ps.plan.gap
  local ease = not gp and VEH.gapEase(id, pr, stopS, vL, gap, style, v)
  if not ((gp and id == gp.front or ease) and id ~= nil and num(stopS) and num(vL) and num(gap)) then return nil end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if not tr or tr.class == "stopped" or tr.class == "parked" or vL < VEH.TR.STILL_V then return nil end
  local slot = VEH.PS.gapSlot(style)
  -- (0.4.8 Codex fix 1) the return into the current gap: the slot braked
  -- into at the rate its check assumed (st.gapEase.a)
  if ease and st.gapEase and st.gapEase.a then slot.a = st.gapEase.a end
  return {s = stopS, v = vL, a = stopCap(), r = pr.s + st.dims.front + gap, ca = VEH.comfortStop(pr, stopS),
    style = style, aL = VEH.leadBraking(id), D = style.leadDecelMax, slot = slot,
    ease = ease or nil}
end

-- (0.4.7 pass-047 5, 2) The ease after a gap return: once the pass is done
-- in the slot (VEH.gapEaseOn), its front car (id) is followed by its motion
-- (VEH.gapLead) and dropped back from at GAP_EASE_DV under its speed
-- (reached at GAP_EASE_RATE)
-- (leadStep's target) until the gap reaches the normal comfort gap
-- (fearless/guard comfort's g*), for at most GAP_EASE_T; it ends at once
-- when that car brakes (GAP_ROOM_LEAD_A: VEH.gapRoom's stop with the room
-- and the guard's real checks as before), stands or is no longer the lead.
-- true while it lasts.
VEH.GAP_EASE_T, VEH.GAP_EASE_DV = 30, 2
VEH.GAP_EASE_RATE = 0.5 -- m/s per s: the drop back grows to GAP_EASE_DV at this rate (no step in the target)
-- (0.4.8 Codex fix 1) a: the braking VEH.passGapNow's check assumed into
-- the slot (m/s^2), the slot model's (VEH.gapLead slot.a) while the ease
-- lasts; nil: GAP_BRAKE as before.
function VEH.gapEaseOn(plan, a)
  local gp = type(plan) == "table" and type(plan.gap) == "table" and plan.gap
  if gp and gp.front ~= nil then
    st.gapEase, st.laneGapBack = {id = gp.front, t = st.t, cv = st.comfortV, cvT = st.t,
      a = num(a) and a > 0 and a or nil}, gp.front
    local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[gp.front]
    st.laneGapGen = tr and tr.gen or nil
  end
end
function VEH.gapEase(id, pr, stopS, vL, gap, style, v)
  local E = st.gapEase
  if not E then return false end
  if not (num(stopS) and num(v)) then return false end
  local _, gStar = VEH.GD.comfort(gap, v, vL, VEH.comfortStop(pr, stopS), style)
  if not (id ~= nil and id == E.id and num(gap) and num(vL) and st.t - E.t <= VEH.GAP_EASE_T and num(gStar)
    and gap < gStar and VEH.leadBraking(id) < VEH.GAP_ROOM_LEAD_A) then
    st.gapEase = nil
    return false
  end
  return true
end

-- (0.4.7 pass-047 5, 2) The slot model (fearless/pass gapSlot: the gap's
-- follow distance, braking into it at GAP_BRAKE) when lid is plan's gap
-- front car, else nil (the comfort target, fearless/guard egoTrack).
function VEH.gapSlotOf(plan, lid)
  local gp = type(plan) == "table" and type(plan.gap) == "table" and plan.gap
  if not (gp and lid ~= nil and lid == gp.front) then return nil end
  return VEH.PS.gapSlot(VEH.style())
end

-- (0.4.5 PD review 2) A gap front's stop with the room the own car has:
-- while a gap pass is live (st.pass with plan.gap) or GAP_ROOM_T after it,
-- its front car (id) braking (observed, at least GAP_ROOM_LEAD_A) or
-- standing is stopped for with the braking that stops at its stop (leadS,
-- fearless/guard leadStop: minGap behind it) times GAP_ROOM_K, not the
-- capability: the passed car behind follows that braking. The stopping
-- point to brake for from now (pr.s plus the room over GAP_ROOM_K), or nil
-- (no such car, or the need with its margin reaches the capability: the
-- full stop as before). v: the own speed.
VEH.GAP_ROOM_T, VEH.GAP_ROOM_K, VEH.GAP_ROOM_LEAD_A = 3, 1.15, 2
function VEH.gapRoom(pr, id, leadS, v)
  local ps = st.pass
  local gf = ps and not ps.done and type(ps.plan) == "table" and type(ps.plan.gap) == "table" and ps.plan.gap.front
  if gf ~= nil and gf ~= false then st.gapRoomFront = {id = gf, t = st.t} end
  local G = st.gapRoomFront
  if not (G and id ~= nil and id == G.id and num(leadS) and num(v) and st.t - G.t <= VEH.GAP_ROOM_T) then return nil end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if not tr then return nil end
  local standing = tr.class == "stopped" or tr.class == "parked"
  if not standing and VEH.leadBraking(id) < VEH.GAP_ROOM_LEAD_A then return nil end
  local room = leadS - pr.s
  if room <= 0 or VEH.GAP_ROOM_K * v * v / (2 * room) >= stopCap() then return nil end
  return pr.s + room / VEH.GAP_ROOM_K
end

-- (0.4.5 PD review) The observed braking of track id (m/s^2, >= 0: fearless/traffic tr.accel), prof.lead's aL.
-- (q126) 0 for a far car that has just respawned: it slows from the speed the game set to the road's.
VEH.SPAWN_FAR = 60 -- m
function VEH.leadBraking(id)
  local tr = id ~= nil and st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if tr and tr.spawn and num(tr.ds) and tr.ds > VEH.SPAWN_FAR and st.t - tr.first < VEH.TR.SPAWN_SLOW_S then return 0 end
  return tr and num(tr.accel) and max(0, -tr.accel) or 0
end

-- (0.4.5 PD) hold ({[id] = true} or nil) with a gap pass's front car
-- (plan.gap.front, fearless/pass plan) added: the lead by id whatever the
-- corridor, from the start until the pass ends.
function VEH.gapHold(hold, plan)
  local gf = type(plan) == "table" and type(plan.gap) == "table" and plan.gap.front
  if gf == nil or gf == false then return hold end
  hold = hold or {}
  hold[gf] = true
  return hold
end

-- (0.4.5 PD) The committed rounds' planned track before the divider (pr:
-- the rear axle on the driving path, v): the driving profile, or, while
-- its stop is a moving lead's (st.lead at least TR.STILL_V, st.leadStopS
-- not below that car's stop by more than OBSTACLE_MOVE: no lower stop of
-- another kind), the start's model, VEH.wishProf driven with prof.lead.
-- A live gap pass's front car (st.gapLead, VEH.leadStep): the driving
-- profile once rebuilt with it (prof.lead), the start's model until then
-- (the profile still has the old lead's wall), unless a stop of another
-- kind binds (st.leadStopS: a narrow road's, a parked car's).
-- (0.4.5 PD review) Its time counts in veh_ms; a built wish profile is
-- reused (VEH.passTrackReuse) while the lead's state follows its prediction.
function VEH.passTrackProf(pr, v, plan)
  local timer = VEH.timer()
  local ld, gl = st.lead, st.gapLead
  local out = st.prof
  if gl and (st.leadStopS or (st.prof and st.prof.lead and not st.profDirty)) then
    out = st.prof
  elseif ld and (st.leadStopS or gl) and num(ld.vL) and ld.vL >= VEH.TR.STILL_V then
    local wp, wStop, wv = VEH.passTrackReuse(pr, v, plan, ld)
    if not wp then
      local wId
      wp, wId, wStop, wv = VEH.wishProf(st.path, pr.s, v, plan.ids, plan)
      st.ptpCache = wv and wp.lead and wId == ld.id and {prof = wp, plan = plan, path = st.path, id = wId, t = st.t,
        s = pr.s, v = v, vL = wv, stop = wStop, r = wp.lead.r, gap = ld.gap} or nil
      VEH.ptpBuilds = (VEH.ptpBuilds or 0) + 1
    end
    if wv and wStop and (gl or st.leadStopS >= wStop - OBSTACLE_MOVE) then out = wp end
  end
  st.vehMs = (st.vehMs or 0) + VEH.stopTimer(timer)
  return out
end

-- (0.4.5 PD review) The cached wish profile of passTrackProf (st.ptpCache)
-- for the same plan, path and lead (ld = st.lead) while its rear is within
-- PTP_DS of its predicted place, its speed within PTP_DV, the own speed
-- within PTP_OWN_DV and the cache younger than PTP_AGE: prof (prof.lead
-- moved to the lead's place now), its stop and speed; else nil.
VEH.PTP_DS, VEH.PTP_DV, VEH.PTP_OWN_DV, VEH.PTP_AGE = 1, 0.5, 1, 1
function VEH.passTrackReuse(pr, v, plan, ld)
  local C = st.ptpCache
  if not (C and C.plan == plan and C.path == st.path and C.id == ld.id and num(ld.gap) and num(ld.vL)) then
    return nil
  end
  local dt = st.t - C.t
  local r = pr.s + st.dims.front + ld.gap
  if dt < 0 or dt > VEH.PTP_AGE or abs(ld.vL - C.vL) > VEH.PTP_DV or abs(v - C.v) > VEH.PTP_OWN_DV
    or abs(r - (C.r + C.vL * dt)) > VEH.PTP_DS then
    return nil
  end
  local style = VEH.style()
  local D = num(style.leadDecelMax) and style.leadDecelMax or 10
  local delay = VEH.GD.REACT + (style.obsDelay or 0)
  -- (leadStop's stop: its rear + vL^2 / (2 D) - minGap - the front - v delay, moved with them)
  local stop = C.stop + (r - C.r) + (ld.vL * ld.vL - C.vL * C.vL) / (2 * D) - (v - C.v) * delay
  local L = {}
  for key, x in pairs(C.prof.lead) do L[key] = x end
  L.s, L.v, L.r, L.aL = stop, ld.vL, r, VEH.leadBraking(ld.id)
  local wp = setmetatable({lead = L}, {__index = C.prof})
  VEH.ptpReuses = (VEH.ptpReuses or 0) + 1
  return wp, stop, ld.vL
end

-- The pass's acceleration at v (fearless/power accel; rebuildProfile's
-- accF on the wish profile, 0.4.3 5f): the car's measured full-throttle
-- envelope where a bin counts, capped by the physical traction (the grip
-- limit aGrip without its estimate share, at most shoulder's grip), today's
-- aGrip elsewhere. The driving profile takes it only while an overtake is
-- live (VEH.passPower; the gentle-road cruise keeps aGrip).
-- (0.4.7 pass-047 4) The envelope is the car's (VEH.powerEnv), not a run's:
-- it carries over from run to run and from the shadowed manual driving
-- (VEH.powerManual) into the next run; without a run (fearless_vwatch's
-- wish, M.passAccel) the same.
-- (0.4.7 pass-047 6, Codex M5) A spin floor counts on its own surface
-- class only (VEH.powerSurf, the wheels' contact now).
function VEH.passAccel(v, aGrip, shoulder)
  local e = st and st.power or VEH.powerEnv
  if not e then return aGrip end
  local traction = aGrip / EST_SHARE
  if shoulder then traction = min(traction, shoulder) end
  return VEH.PW.accel(e, v, aGrip, traction, VEH.powerSurf())
end

-- The wheels' surface class for the envelope's floors: "loose" when any
-- surface in contact is loose, else the main surface's class; the run's
-- contact (vlearn's last step), without a run the wheels now; nil unknown.
function VEH.powerSurf()
  local lrn = LRN()
  if not lrn then return nil end
  local surfs, main
  if st and lrn.contactSurfaces then surfs, main = lrn.contactSurfaces(st.runId)
  elseif lrn.contactNow then surfs, main = lrn.contactNow() end
  if type(surfs) == "table" then
    for i = 1, #surfs do
      if L.surfaceClass(surfs[i]) == "loose" then return "loose" end
    end
  end
  return L.surfaceClass(main)
end

-- The driving profile's acceleration while an overtake of a car driven the
-- same way is live (st.pass, from the commitment until done; 0.4.3 5f):
-- "plan" (the pass's VEH.passAccel, as its plan, the acceptance's need and
-- passStep's checks) or nil (today's accF). Never more than the plan: a
-- profile that asked the traction where nothing is measured made passStep's
-- (a) predict a car faster than it is (test_vown_pass Q2, the lead braking
-- to a stop beside it: (a) went on unrefused).
function VEH.passPower()
  local ps = st.pass
  if not ps or ps.done then return nil end
  -- (0.4.8 N5) "back" while the pass's current choice is not the advance
  -- (passStep's ps.choice, else the lock's, as passFull): the power stays,
  -- the racing share does not (VEH.powerCtx, evadePopts), so the drop back
  -- behind the passed car brakes on the ordinary share the vehicle guard
  -- expects (asphalt's racing 0.7 mu g braked later and drew two guard brakes
  -- at the passed car, test A1); a change of the mode rebuilds ("power")
  local ch = ps.choice or (ps.lock and ps.lock.choice)
  if ch and ch ~= "a" then return "back" end
  return "plan"
end

-- The speed loop's full-throttle acceleration (control.longitudinal aAccel,
-- the pedal's scale) while an overtake is live (VEH.passPower), aFF the
-- plan's acceleration at the car: PEDAL_SHARE of the envelope at v where it
-- knows one (full throttle is what the car showed at full throttle; the
-- plan's percentile, the bins' interpolation and the lane change's lateral
-- share keep the profile under it: a plan within the share asks the full
-- pedal, the car runs ahead of its plan rather than behind). At most
-- ACCEL_FULL (never less pedal than today's). Where nothing is measured:
-- today's scale (the envelope fills from ordinary driving, the 27.11. etkk
-- n 13-35 per bin at 5-30 m/s; a push to full pedal there doubled the loop
-- gain and moved the car ahead of the (a) check's prediction). A weak car planned on its 1.5 m/s^2 got 1.5 / ACCEL_FULL = 0.37
-- of its pedal and drove its pass at about half its power. nil: ACCEL_FULL.
VEH.PEDAL_MIN = 0.5   -- m/s^2: the scale's floor
VEH.PEDAL_SHARE = 0.75
function VEH.passPedal(v)
  local e = st.power or VEH.powerEnv
  if not (e and VEH.passPower()) then return nil end
  local a = VEH.PW.at(e, v)
  if not a then return nil end
  return min(ACCEL_FULL, max(a * VEH.PEDAL_SHARE, VEH.PEDAL_MIN))
end

-- (0.4.19, 72) The speed loop's unwind (control.longitudinal p.unwind):
-- while only the plan's own acceleration binds the profile at the car (lim
-- "none"), the plan asks to accelerate (aFF > 0) and nothing holds the loop
-- (TCS, slide, lift, a shift, a manoeuvre). The profile follows the car's
-- speed there, so a negative I wound in an earlier descent or overshoot
-- never unwound from the speed error: the 0.4.17 Italy drive
-- (spz_hl2_junker) ran ~40 % of its free acceleration at I ~ -0.6..-1.3
-- m/s^2 (throttle 0.1-0.2, 0.45 m/s^2 of the planned 1.65; at I ~ 0 the
-- same car did 2.1). A plain floor at 0 broke 28 tests: a strong car's
-- negative I is its steady state, so only a measured lag unwinds it.
function VEH.iUnwind(lim, aFF, held)
  return lim == "none" and not held and num(aFF) and aFF > 0 or false
end

-- (0.4.7 pass-047 5, 1) Full throttle out: from the committed start until
-- the return begins (the own rear passGap past the passed cars' front) the
-- pedal is full while only the plan's acceleration binds the profile at the
-- car (lim "none": no bend, crest, cap, stop or followed car; below the
-- profile's top speed by FF_NEAR) and the plan asks to accelerate. The own
-- TCS limits the wheels. The plan keeps its acceleration (VEH.passAccel), so
-- the car runs ahead of it, never behind; past PASS_FULL_DV over the plan's
-- speed the profile is rebuilt from the car's speed, so a bend's or a
-- return's ramp ahead binds again from the real speed (round 4: the plan's
-- 2.55 m/s^2 on the pedal scale ACCEL_FULL 4 peaked the throttle at ~0.55,
-- the car did 3.5-3.7 at half pedal and its passes never taught the
-- envelope). Not on the way back (b) nor with no way (lock "none"), not for
-- a passed car out of sight. aLat (m/s^2, the car's yaw rate x speed):
-- not while the car swings out or in beyond PASS_FULL_LAT (0.4.7 S: a
-- close, late start's swing at full pedal over 8 -> 16 m/s tracked 1.2 m
-- wide of its line, the body 1.2 m beyond the paved edge; at the plan's
-- pedal 0.1 m).
VEH.PASS_FULL_DV = 0.5 -- m/s
VEH.PASS_FULL_LAT = 1 -- m/s^2
function VEH.passFull(pr, v, vPlan, lim, aFF, aLat)
  local ps = st.pass
  if not (ps and not ps.done and pr and lim == "none" and num(aFF) and aFF > 0) then return false end
  if num(aLat) and aLat > VEH.PASS_FULL_LAT then return false end
  -- (pass-047 6, Codex m2) the current choice (passStep's ps.choice, else the
  -- lock's), not the "none" log flag: an advance back after a "none" round
  local ch = ps.choice or (ps.lock and ps.lock.choice)
  if ch and ch ~= "a" then return false end
  if num(st.profVMax) and max(v, vPlan) >= st.profVMax - VEH.FF_NEAR then return false end
  local front = nil
  for _, id in ipairs(ps.plan.ids) do
    local cr = VEH.passCar(id)
    if cr then front = max(front or -math.huge, cr.s + cr.hl) end
  end
  local style = VEH.style()
  if not front or pr.s - st.dims.rear >= front + (style.passGap or 5) then return false end
  if v > vPlan + VEH.PASS_FULL_DV then st.profDirty, st.rebWhy = true, "pass_full" end
  return true
end

-- Whether the evader's profiles (evadePopts) are the overtake's: its
-- candidate (the pass's probe decided) or the live pass's record.
function VEH.passCand()
  local ps, po, ev = st.pass, st.passObs, st.ev
  local cur = ev and ev.cur
  if ps and not ps.done then return not cur or cur.id == ps.id end
  return po ~= nil and cur ~= nil and cur.id == po.id
end

-- The driving profile's context g with the pass's acceleration (g.power)
-- while VEH.passPower; st.profPow the mode it was built with (a change
-- rebuilds the profile, driveStep's reb "power").
function VEH.powerCtx(g)
  local mode = VEH.passPower()
  st.profPow = mode
  if mode then
    g.power = function(v, a) return VEH.passAccel(v, a, g.shoulder) end
    -- (0.4.8 N3) the plan's racing share on a loose surface (dirLimit's g.race;
    -- N5: and on asphalt, only while advancing)
    if mode == "plan" then g.race = true end
  end
  return g
end

-- Whether the last frame's throttle was full for the envelope (VEH.powerStep):
-- the speed loop asked for full (st.lastReq, before the TCS cut) and the car
-- got it, or the TCS cut it (the wheels at their grip: the acceleration the
-- car then shows is its traction-limited envelope; a cut only lowers a sample,
-- the plan's side). A part cut above tcsHold without TCS (the shift gate)
-- does not count.
function VEH.powerFull(tcsHold)
  if (st.lastReq or 0) < VEH.PW.FULL then return false end
  return (st.lastThr or 0) >= VEH.PW.FULL or st.tcs.v < tcsHold
end

-- One frame of the full-throttle envelope's learning (fearless/power step;
-- ok: full throttle, no brake, shift, slip, slide, recovery or guard, a plain
-- drive), grade-corrected as VEH.coastStep. A bin that newly counts or whose
-- value moves by POWER_LOG_MOVE logs a "power" record (all counted bins).
VEH.POWER_LOG_MOVE = 0.3
-- (0.4.7 pass-047 4) The car's envelope (created once, kept across runs and
-- the watch: newState's st.power only refers to it).
function VEH.powerEnvOf()
  VEH.powerEnv = VEH.powerEnv or VEH.PW.new()
  return VEH.powerEnv
end

-- (L1, docs/learning-plan.md 3) The envelope in the car's profile (fearless/power
-- dump / restore, fearless/profile's power field): a run's start takes the
-- profile's envelope unless the car's already is that profile's (VEH.powerKey);
-- one learned before any profile (the watch, keyless: this car's) is added on
-- top, one of another profile is replaced (never two cars in one envelope).
-- Without a stored envelope a keyless one stays as it is (today's). The
-- envelope then goes into the profile (VEH.powerSave), which the run's profile
-- messages carry (fearless_vdrive): (Codex L1 review E) powerStep saves a new
-- sample at most every POWER_SAVE_T s of sim time (a dump serialises the
-- whole envelope; full throttle closes a sample every 0.3 s), and M.stopped
-- saves once more right before the run's final profile goes out.
function VEH.powerLoad(profile)
  if type(profile) ~= "table" or type(profile.key) ~= "string" or VEH.powerKey == profile.key then return end
  local cur = VEH.powerKey == nil and VEH.powerEnv or nil
  if profile.power ~= nil or VEH.powerKey ~= nil then VEH.powerEnv = VEH.PW.restore(profile.power, cur) end
  VEH.powerKey = profile.key
  VEH.powerSave(profile)
end

VEH.POWER_SAVE_T = 5 -- s

-- The car's envelope into profile when it changed since the last save there;
-- true when it saved.
function VEH.powerSave(profile)
  local e = VEH.powerEnv
  if type(profile) ~= "table" or type(e) ~= "table" or profile.key ~= VEH.powerKey then return false end
  if VEH.powerSaved == profile and VEH.powerSavedVer == e.ver and VEH.powerSavedEnv == e then return false end
  VEH.powerSaved, VEH.powerSavedVer, VEH.powerSavedEnv = profile, e.ver, e
  local d = VEH.PW.dump(e)
  if d then profile.power = d end
  return true
end

-- One frame into envelope e (the grade from the body's direction; fl: a
-- traction-limited frame, fearless/power's floor): the "power" record's
-- fields {v, a, n, and the floors fv, fa, fn} when a bin newly counts or
-- moved by POWER_LOG_MOVE since logged (the caller's table of logged values,
-- updated), else nil.
-- (pass-047 6, Codex m1 / M5) span: the measuring stretch (the run's id,
-- "watch"); a floor frame's surface class keys its floor.
function VEH.powerLearn(e, logged, k, dt, ok, fl, span)
  local fx, fy, dz = vec("getDirectionVector")
  local n3 = fx and sqrt(fx * fx + fy * fy + dz * dz) or 0
  local grade = n3 > 1e-6 and dz / n3 or nil
  local cls = fl and VEH.powerSurf() or nil
  local a = VEH.PW.step(e, dt, num(k.u) and k.u or 0, grade, ok and grade ~= nil, fl, span, cls)
  if not a then return nil end
  local f, moved = {}, false
  for _, part in ipairs({{"", VEH.PW.bins(e)}, {"f", VEH.PW.floors(e, cls)}}) do
    local pre, list = part[1], part[2]
    for _, b in ipairs(list) do
      local key = pre .. b.v
      if not logged[key] or abs(logged[key] - b.a) >= VEH.POWER_LOG_MOVE then moved = true end
    end
    if #list > 0 then
      local vs, as, ns = {}, {}, {}
      for i, b in ipairs(list) do vs[i], as[i], ns[i] = b.v, round2(b.a), b.n end
      if pre == "" then f.v, f.a, f.n = vs, as, ns else f.fv, f.fa, f.fn = vs, as, ns end
    end
  end
  if not moved then return nil end
  for _, b in ipairs(VEH.PW.bins(e)) do logged["" .. b.v] = b.a end
  for _, b in ipairs(VEH.PW.floors(e, cls)) do logged["f" .. b.v] = b.a end
  return f
end

function VEH.powerStep(c, k, dt, ok)
  st.power = st.power or VEH.powerEnvOf()
  st.powerLogged = st.powerLogged or {}
  local f = VEH.powerLearn(st.power, st.powerLogged, k, dt, ok, nil, st.runId or "run")
  if f and c and c.send then c.send("power", st.runId, f) end
  local last = st.powerSaveT
  if (last == nil or st.t - last >= VEH.POWER_SAVE_T - 1e-9) and VEH.powerSave(st.profile) then
    st.powerSaveT = st.t
  end
end

-- (0.4.7 pass-047 4) The shadowed manual driving's frame into the car's
-- envelope (fearless_vwatch tick, M.powerWatch): the 16:05:07 pass (gravel,
-- the customer's) did 4.0 m/s^2 at full throttle where the plan assumed the
-- grip estimate's 2.2-2.5, and nothing learned it: the AI's own pass plans
-- with that estimate under the pedal's scale ACCEL_FULL (its pedal stayed at
-- ~0.5), and the manual driving fed nothing. A frame counts as the AI's
-- (VEH.powerStep) where the game tells it: the player's throttle full
-- (throttle_input and the game's throttle at PW.FULL: a cut of the game's
-- traction control or ESC, tcsActive / escActive, does not count - its
-- acceleration is that controller's), no brake, parking brake or clutch, no
-- shift (isShifting, the gear index changed), no slide (the rear axle's slip
-- angle under SLIDE_ON, as the AI's slide <= 0), the bend's load under
-- POWER_LAT. Wheelspin past the own TCS's working slip (control tcsCoef at
-- the asphalt's slip under TCS_HOLD: the AI would have cut there) is the
-- car's shown floor (fearless/power addFloor), not its envelope: it raises
-- the plan to what the car did at that speed, capped by the traction aGrip /
-- EST_SHARE, and never lowers today's (the 16:05:07 pass spun its rear
-- wheels at 2x the car's speed throughout). Returns ok, floor; powerManual
-- the "power" fields when one is due.
VEH.MAN_PEDAL_OFF = 0.02 -- brake, parking brake and clutch under this: released
function VEH.powerManualOk(k, geo)
  local function on(key)
    local x = electric(key)
    return x == true or (num(x) and x > 0)
  end
  local thr, thrG = electric("throttle_input"), electric("throttle")
  if not (num(thr) and thr >= VEH.PW.FULL) or (num(thrG) and thrG < VEH.PW.FULL) then return false end
  for _, key in ipairs({"brake_input", "brake", "parkingbrake_input", "clutch_input"}) do
    local x = electric(key)
    if num(x) and x > VEH.MAN_PEDAL_OFF then return false end
  end
  if on("tcsActive") or on("escActive") or electric("isShifting") == true then return false end
  local gear = electric("gearIndex")
  local shifted = VEH.manGear ~= nil and gear ~= VEH.manGear
  VEH.manGear = gear
  if shifted then return false end
  local beta = k.u > 0.5 and atan2(C.lateralAt(k.w, k.r, geo.rear), k.u) or 0
  if not (abs(beta) < C.SLIDE_ON and abs(k.r * k.u) <= VEH.POWER_LAT) then return false end
  -- (the driven wheels past the own TCS's working slip, the asphalt's: traction-limited, a floor)
  return true, C.tcsCoef(drivenSlip(), max(k.u, 0), nil) < TCS_HOLD
end

function VEH.powerManual(dt)
  -- (the wheel geometry once per car: geometry walks the wheels)
  VEH.manGeo = VEH.manGeo or geometry()
  local geo = VEH.manGeo
  local k = kinematics(geo)
  if not k or not num(dt) or dt <= 0 then return nil end
  VEH.manLogged = VEH.manLogged or {}
  local ok, fl = VEH.powerManualOk(k, geo)
  return VEH.powerLearn(VEH.powerEnvOf(), VEH.manLogged, k, dt, ok, fl, "watch")
end

function VEH.passDecisionOutcome(c, dec)
  local out = dec.out
  out.onc_t = dec.oncT
  c.send("dec_out", st.runId, out)
  local enc = dec.enc
  if not enc then return end
  -- (q131 B3) a return with the oncoming car under ENC_NEAR_T s counts for the encounter; its summary follows the last
  -- outcome, a delayed one (VEH.passDecisionFlush) included
  if num(dec.oncT) and dec.oncT < VEH.ENC_NEAR_T then enc.near = true end
  if num(dec.oncT) then enc.oncMin = min(enc.oncMin or dec.oncT, dec.oncT) end
  enc.open = enc.open - 1
  VEH.encSend(c, enc)
end

-- (q131 B3) The encounter (lead id + track gen) summary `enc`, one per encounter: opened by its first decision
-- (VEH.passDecisionOpen), counted by VEH.passDecision and VEH.passDecisionClose, ended by VEH.encEnd, sent once no
-- outcome of its decisions is pending. Without a plan row (no arm was ever drawn) there is nothing to compare: not sent.
VEH.ENC_NEAR_T = 1.0 -- s: a return closer than this to the oncoming car is "near"
-- t1: when it ended (default now; a lead lost or replaced: when it was last the lead, so the free driving after it
-- never counts as time behind it).
function VEH.encEnd(c, enc, how, t1)
  if enc.fin then return end
  enc.fin, enc.t1 = how, t1 or st.t
  if st.enc == enc then st.enc = nil end
  VEH.encSend(c, enc)
end

-- (q155) The encounter's near surrogates for the learner, beside the near flag, sampled while its own lead (id and
-- track generation) is the lead: the smallest gap to it and the smallest time to reach it (gap / closing speed, its
-- speed known) while following behind it (a started pass closes on the lead by design: not sampled), and the hardest
-- own braking (the speed's smoothed derivative, m/s^2, negative). A frame without that lead breaks the derivative.
VEH.ENC_A_TAU = 0.25 -- s: the own speed's per-frame steps are noisy; their derivative is smoothed over this
VEH.ENC_A_MAX = 15 -- m/s^2: a step beyond this is a hit or a teleport (the crash flag's), not braking
VEH.ENC_A_DT = 0.5 -- s: a longer step (a pause, a reset) has no derivative
VEH.ENC_TTC_DV = 0.1 -- m/s: closing slower than this is no time to reach
function VEH.encSample(id, gap, v, vL)
  local enc = st.enc
  if not (enc and not enc.fin) then return end
  local t = st.t
  if not (num(v) and num(t) and id ~= nil and id == enc.tgt and VEH.trackGen(id) == enc.gen) then
    enc.aT = nil
    return
  end
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if num(gap) and not (st.pass and not st.pass.done) then
    enc.gapMin = min(enc.gapMin or gap, gap)
    if num(vL) and not (tr and tr.vUnk) and v - vL > VEH.ENC_TTC_DV then
      local ttc = max(gap, 0) / (v - vL)
      enc.ttcMin = min(enc.ttcMin or ttc, ttc)
    end
  end
  local tP, vP = enc.aT, enc.aV
  local dt = tP and t - tP
  if dt and dt > 0 and dt <= VEH.ENC_A_DT then
    local a = (v - vP) / dt
    if abs(a) <= VEH.ENC_A_MAX then
      local a0 = enc.aF or 0
      enc.aF = a0 + (a - a0) * min(1, dt / VEH.ENC_A_TAU)
      enc.aMin = min(enc.aMin or 0, enc.aF)
    end
  end
  enc.aT, enc.aV = t, v
end

function VEH.encSend(c, enc)
  if not enc.fin or enc.open > 0 or enc.sent then return end
  enc.sent = true
  if not enc.arm then return end
  -- (q131 review F4) ts = the vehicle clock it is sent at (t0 / t1 are the same clock: the dataset places them on
  -- the GE clock from the record's ge_t less (ts - t))
  c.send("enc", st.runId, {arm = enc.arm, mid = enc.mid, opt = enc.opt, t0 = VEH.n2(enc.t0), t1 = VEH.n2(enc.t1),
    ts = VEH.n2(st.t),
    ["end"] = enc.fin, behind = VEH.n2(max(0, (enc.passT or enc.t1) - enc.t0)), starts = enc.starts, aborts = enc.aborts,
    crash = enc.crash == true, near = enc.near, gap_min = VEH.n2(enc.gapMin), ttc_min = VEH.n2(enc.ttcMin),
    a_min = VEH.n2(enc.aMin), onc_min = VEH.n2(enc.oncMin)})
end

-- A leave can be confirmed after the pass ends, with a snapshot from within
-- it. Keep the outcome only while that same return can still be confirmed.
function VEH.passDecisionFlush(c, force)
  local dec, cand = st.passDecisionReturn, st.oppCand
  if dec and (force or not (st.opp and cand and cand.t <= dec.ended)) then
    st.passDecisionReturn = nil
    VEH.passDecisionOutcome(c, dec)
  end
end

function VEH.passDecisionOpen(kind, tgt, gen, c)
  st.passDecisionN = (st.passDecisionN or 0) + 1
  local did = kind:sub(1, 1) .. st.passDecisionN
  local enc = st.enc
  if enc and not (enc.tgt == tgt and enc.gen == gen) then
    if c then VEH.encEnd(c, enc, "dropped", enc.seenT) end
    enc = nil
  end
  if not enc or enc.fin then
    enc = {tgt = tgt, gen = gen, t0 = st.t, seenT = st.t, starts = 0, aborts = 0, near = false, open = 0}
    st.enc = enc
  end
  enc.open = enc.open + 1
  st.passDecision = {did = did, kind = kind, tgt = tgt, gen = gen, t0 = st.t, seq = 0, enc = enc}
  return did
end

function VEH.passDecisionClose(c, did, res, f)
  local dec = st.passDecision
  if not (dec and dec.did == did) then return end
  st.passDecision = nil
  -- (q131 review F2) the draw policy is kept for the lead's track generation: no clear here (VEH.passExplore
  -- redraws only on a new id or gen), so the next attempt of the encounter has the same policy and arm
  local n2, started = VEH.n2, dec.started
  local dmg = st.hitDmg and st.hitDmg.d
  dec.ended = st.t
  dec.out = {did = dec.did, res = res, t_wait = n2((started or st.t) - dec.t0),
    t_man = started and n2(st.t - started), gap = f and n2(f.gap), why = f and f.why,
    dmg = num(dmg) and num(dec.dmg0) and n2(max(0, dmg - dec.dmg0)) or nil, flex = dec.flex,
    side = dec.side, gapS_min = n2(dec.gapSMin), tail_pred = dec.tailPred, dv0 = n2(dec.dv0), dvDec = dec.dvDec,
    level = dec.level or st.level}
  if started and st.opp and res ~= "end" then
    VEH.passDecisionFlush(c, true)
    st.passDecisionReturn = dec
  else
    VEH.passDecisionOutcome(c, dec)
  end
  -- (q131 B3) the encounter: a finished pass ends it, an abort or back is counted (the lead stays)
  local enc = dec.enc
  if enc and started then
    if res == "done" then
      enc.passT = started
      VEH.encEnd(c, enc, "passed")
    elseif res == "abort" or res == "back" then
      enc.aborts = enc.aborts + 1
    end
  end
end

function VEH.passDecisionRunEnd(c)
  if not (c and c.send) then return end
  VEH.passDecisionFlush(c, true)
  local dec = st.passDecision
  if dec then VEH.passDecisionClose(c, dec.did, "end") end
  if st.enc then VEH.encEnd(c, st.enc, "run_end") end
end

function VEH.passDecisionLead(c, id)
  local dec = st.passDecision
  local e = st.explore
  if e and e.pass and (e.pass.id ~= id or e.pass.gen ~= VEH.trackGen(id)) then e.pass = nil end
  -- a started pass ends through passLog's done/abort/back while st.pass is
  -- still set: a started decision without st.pass lost its end (closed so
  -- the next opportunity is not swallowed)
  if dec and dec.started and not st.pass then
    VEH.passDecisionClose(c, dec.did, "abort", {why = "lost"})
    return
  end
  if dec and not dec.started and (dec.tgt ~= id or dec.gen ~= VEH.trackGen(id)) then
    VEH.passDecisionClose(c, dec.did, "gone")
  end
  -- (q131 B3) the encounter ends when its track is lost or replaced ("gone") or another lead took over while it is
  -- still tracked ("dropped"); never under a started pass, whose own end closes it
  local enc = st.enc
  dec = st.passDecision
  if enc and id == enc.tgt and VEH.trackGen(id) == enc.gen then enc.seenT = st.t end
  if enc and not (dec and dec.started) then
    if VEH.trackGen(enc.tgt) ~= enc.gen then
      VEH.encEnd(c, enc, "gone", enc.seenT)
    elseif id ~= nil and id ~= enc.tgt then
      VEH.encEnd(c, enc, "dropped", enc.seenT)
    end
  end
end

-- The learned file is looked up once per VM. A missing, broken or refused file leaves the models off.
function VEH.passnetState()
  local s = VEH.pnState
  if s then return s end
  local ok, w = pcall(require, "fearless/passnet_weights")
  if not ok then
    s = {on = 0, why = tostring(w):find("not found", 1, true) and "missing" or "load_error"}
  else
    local loaded, file, why = pcall(VEH.PN.loadFile, w)
    if loaded and file then
      local champ, chall = file.champ, file.chall
      s = {on = (champ or chall) and 1 or 0, id = champ and champ.id, model = champ,
        chall = chall, challId = chall and chall.id, open = file.open, format = file.format}
    else
      s = {on = 0, why = loaded and tostring(why) or "load_error"}
    end
  end
  VEH.pnState = s
  return s
end

-- One "passnet" event per run start: whether the model is on, its id, why not, and how it decides (mode, below).
function VEH.passnetStart(c)
  local ok, s = pcall(VEH.passnetState)
  if not (ok and c and c.send) then return end
  local drive = s.model and s.model.drive or s.chall and s.chall.drive
  c.send("passnet", st.runId, {on = s.on, id = s.id, why = s.why, chall = s.challId, format = s.format,
    mode = drive and (st.explore and "learning" or "learned") or nil, level = st.level})
end

-- The model's verdict for a dec row's x, rounded for the log (m = {id, go, c, n, d, w}); nil when it is off or has
-- no verdict. Never raises, never read by a decision (VEH.passModel takes its own).
function VEH.passnetVerdict(x, model)
  local ok, m = pcall(function()
    local o = model and VEH.PN.eval(model, x)
    if not o then return nil end
    local r3 = function(a) return math.floor(a * 1000 + 0.5) / 1000 end
    return {id = model.id, go = o.go and 1 or 0, c = r3(o.crash), n = r3(o.near), d = r3(o.done), w = VEH.n2(o.wait)}
  end)
  return ok and m or nil
end

-- q97 (docs/briefs/q97_model_drives.md): the model decides, only with weights that say drive = true. "learned" (data
-- mode off): every lead follows it, nothing is drawn. "learning" (data mode on, st.explore): the leads with an explore
-- policy are experiments the model does not hold, a further PM_RULE_P of them follow the rules, the rest a model.
VEH.PM_K = 0.6       -- the sight scale of a plan the model releases (plan.pmK; data mode's own is plan.explore.k)
VEH.PM_HOLD_S = 6    -- s: the model holds a pass the rules would start at most this long in total per lead
VEH.PM_RULE_P = 0.1  -- the share of data mode's leads that follow the rules alone

-- Whether lead id follows the rules alone: data mode's own draw for it (VEH.passExplore) just above the experiments'.
function VEH.pmRule(id)
  local e = st.explore
  local d = e and e.pass
  return d and d.id == id and d.u ~= nil and d.u >= e.p and d.u < e.p + VEH.PM_RULE_P or false
end

-- The model's record of lead id's track (and generation): {gen, held (s), arm}.
function VEH.pmLead(id)
  st.pmLeads = st.pmLeads or {}
  local gen, L = VEH.trackGen(id), st.pmLeads[id]
  if not L or L.gen ~= gen then
    L = {gen = gen, held = 0}
    st.pmLeads[id] = L
  end
  return L
end

function VEH.pmArm(plan)
  local s, e = VEH.passnetState(), st.explore
  -- The old files follow the current experiment and rule policy, including when a lead returns.
  local L = s.format == 2 and VEH.pmLead(plan.id)
  local arm = L and L.arm
  if not arm then
    if type(VEH.passExplore(plan.id)) == "table" then
      arm = "draw"
    elseif VEH.pmRule(plan.id) then
      arm = "rule"
    else
      arm = e and s.chall and e.rng() < 0.5 and "chall" or "champ"
    end
    if L then L.arm = arm end
  end
  local model
  if arm == "champ" then model = s.model
  elseif arm == "chall" then model = s.chall end
  return arm, model and model.drive == true and model or nil
end

-- A model hold lasts until the next round, whatever that round decides.
function VEH.pmCharge()
  local L = st.pmHold
  if L then L.held, st.pmHold = L.held + st.t - L.t, nil end
end

-- Sample the pass planner's surface-scaled limits at the own speed (q109): the acceleration is the wish profile's
-- (VEH.passAccel: the measured engine power where it is known, capped by the traction), not the tyres' alone.
function VEH.passAbilities(v)
  local g = gripCtx(st.profile)
  g.race = true
  local acc = VEH.n2(VEH.passAccel(v, (dirLimit(g, "accel", v)), g.shoulder))
  local brk = VEH.n2(dirLimit(g, "brake", v))
  local lat = VEH.n2(dirLimit(g, "lat", v))
  if num(acc) and num(brk) and num(lat) then return {aAcc = acc, aBrk = brk, aLat = lat} end
end

-- The raw x of plan p now, the values its dec row logs (mode, the own speed v, the lead's, the pass's time and
-- sight needs, the road's half width hw, the abilities).
function VEH.pmX(p, v, hw)
  local n2 = VEH.n2
  local a = p.abilities or {}
  return {mode = p.mode, v = n2(v), vL = n2(p.vL), tPass = n2(p.tPass), ids = #p.ids,
    hw = n2(hw), sight = n2(st.sightDist), need = n2(p.need), needSpawn = n2(p.needSpawn), gapMode = p.gap and 1 or 0,
    aAcc = a.aAcc, aBrk = a.aBrk, aLat = a.aLat}
end

-- Whether the model would go with plan p now, from the values its dec row logs; nil without a verdict.
function VEH.pmGo(p, v, hw, model)
  local ok, go = pcall(function()
    local o = VEH.PN.eval(model, VEH.pmX(p, v, hw))
    return o and o.go
  end)
  if ok then return go end
  return nil
end

-- The model's say after the rules' choice (plan, hold "sight" | nil, choice; all = the group's plan and its gap
-- returns): returns the three again. A sight hold is released by the same choice (choose, held: VEH.passRound's)
-- over the plans it would go with at sight scale PM_K; every one of them failed the unscaled check. A pass the
-- rules would start is held "model", PM_HOLD_S per lead, never behind a standing one. plan.pm for the dec row:
-- "go", "wait", "spent" (it would wait, its time is used up), "try" (it would wait, an experiment: not held, and
-- its sight scale is the experiment's own) or "rule" (it has no say: the draw, a standing lead it would wait behind).
function VEH.passModel(all, plan, hold, choice, choose, held, v, hw)
  if VEH.passCalm() then return plan, hold, choice end -- (q103 phase B) the calm side: the rules alone, no release
  local arm, model = VEH.pmArm(plan)
  -- (q131 D2) an mfv 3 model judges the option too: near and lanes plans and the sight scale of a held far one
  if model and model.mfv == 3 then return VEH.passModelOpt(model, plan, hold, choice, held, v, hw) end
  if plan.mode ~= "oncoming" then return plan, hold, choice end
  if arm == "draw" or arm == "rule" then
    local champ = VEH.passnetState().model
    if not (champ and champ.drive == true) then return plan, hold, choice end
    if arm == "rule" then
      plan.pm = "rule"
      return plan, hold, choice
    end
    local go = VEH.pmGo(plan, v, hw, champ)
    plan.pm = go and "go" or go == false and "try" or nil
    return plan, hold, choice
  end
  if not model then return plan, hold, choice end
  if hold then
    for _, p in ipairs(all) do
      local go = VEH.pmGo(p, v, hw, model)
      p.pm = go and "go" or go == false and "wait" or nil
      p.pmK = go and VEH.PM_K or nil
    end
    local pick, still, why = choose(all[1])
    if pick.pmK and not still and not held(pick) then return pick, nil, why end
    for _, p in ipairs(all) do p.pmK = nil end
    return plan, hold, choice
  end
  local go, L = VEH.pmGo(plan, v, hw, model), VEH.pmLead(plan.id)
  if go then
    -- (the acceptance asks more sight on the real line than this plan's check: the scale there too, else a pass
    -- with more sight could start later than one the model released from a sight hold)
    plan.pm, plan.pmK = "go", VEH.PM_K
  elseif go == false and plan.standing then
    plan.pm = "rule"
  elseif go == false and L.held >= VEH.pmHoldS() then
    plan.pm = "spent"
  elseif go == false then
    plan.pm, hold = "wait", "model"
    L.t, st.pmHold = st.t, L
  end
  return plan, hold, choice
end

-- (q131 D2) VEH.passModel for an arm model with mfv 3 (plan, hold "sight" | nil, choice, held, v, hw): the model
-- chooses (VEH.PN.choose) among the plan as it stands and, for an oncoming plan held by its sight with "k" open, the
-- plan at each sight scale of VEH.OPT_K whose sight check passes. The plan's own side was chosen in VEH.passRound.
--  - none goes: today's wait ("rule" behind a standing lead, "spent" once PM_HOLD_S is used, else a "model" hold);
--    a sight hold stays, the verdict "wait";
--  - the plan as it stands: pm "go" (a sight hold stays: the plan cannot start against its sight);
--  - a scaled plan: plan.pmK = k, pm "go", the hold released.
-- The group's gap returns are not chosen among in mfv 3. A model without a verdict leaves the plan to the rules.
function VEH.passModelOpt(model, plan, hold, choice, held, v, hw)
  local pmK = plan.pmK
  local ok, i, verdicts, k = pcall(function()
    local cands = {{x = VEH.pmX(plan, v, hw), side = plan.mode == "oncoming" and "far" or plan.mode}}
    if plan.mode == "oncoming" and hold == "sight" then
      for _, o in ipairs(VEH.optOpen()) do
        if o == "k" then
          for _, scale in ipairs(VEH.OPT_K) do
            plan.pmK = scale
            if not held(plan) then cands[#cands + 1] = {x = cands[1].x, side = "far", k = scale} end
          end
        end
      end
    end
    plan.pmK = pmK
    local pick, vs = VEH.PN.choose(model, cands)
    return pick, vs, pick and cands[pick].k
  end)
  plan.pmK = pmK
  if not ok then return plan, hold, choice end
  if i then
    plan.pm = "go"
    if k then plan.pmK, hold = k, nil end
    return plan, hold, choice
  end
  if not (verdicts and verdicts[1]) then return plan, hold, choice end
  if hold then
    plan.pm = "wait"
  elseif plan.standing then
    plan.pm = "rule"
  elseif VEH.pmLead(plan.id).held >= VEH.pmHoldS() then
    plan.pm = "spent"
  else
    local L = VEH.pmLead(plan.id)
    plan.pm, hold = "wait", "model"
    L.t, st.pmHold = st.t, L
  end
  return plan, hold, choice
end

-- The model's verdict and sight scale of plan old kept on its fresh plan and on their common gap returns.
function VEH.pmKeep(old, fresh)
  fresh.pm, fresh.abilities = old.pm, old.abilities
  -- (Codex review: a pass whose shape changed, its gap gone, was not the one judged: the rules' own sight check)
  if VEH.passShape(fresh) == VEH.passShape(old) then fresh.pmK = old.pmK end
  fresh.pmSide = old.pmSide -- (q131 D review G1) the side the model chose stays tied to the lead's generation
  for _, a in ipairs(fresh.alts or {}) do
    a.abilities = old.abilities
    for _, b in ipairs(old.alts or {}) do
      if VEH.passShape(a) == VEH.passShape(b) then a.pm, a.pmK = b.pm, b.pmK end
    end
  end
end

-- The feature snapshot is built only when a decision is emitted.
function VEH.passDecision(c, f, plan, v, hw, check, abilities)
  local phase, id = f.phase, f.id
  if phase == "done" or phase == "abort" or phase == "back" then
    local dec = st.passDecision
    if dec and dec.started and dec.tgt == id then VEH.passDecisionClose(c, dec.did, phase, f) end
    return
  end
  if id == nil or not (phase == "prep" or phase == "skip" or phase == "start") then return end
  VEH.passDecisionLead(c, id)
  local dec = st.passDecision
  local did = dec and dec.did
  if not dec then
    did = VEH.passDecisionOpen("pass", id, VEH.trackGen(id), c)
    dec = st.passDecision
  end
  local act = phase == "start" and "start" or "wait"
  local why = f.why or f.sight_by or (phase == "prep" and "prep" or nil)
  -- (q109) Keep a change of fitted options visible even when the wait reason is the same.
  local flex, prev = plan and plan.flex, dec.rowFlex
  local sameFlex = flex == prev or flex and prev and flex.want == prev.want and flex.p == prev.p
    and flex.got == prev.got and #flex.fit == #prev.fit and flex.void == prev.void
    and flex.freeWhy == prev.freeWhy
  -- (q131 review F8) a change of the option's side, void or the candidate sides is a new row too
  local rowKey = plan and table.concat({tostring(plan.mode), tostring(plan.optVoid), table.concat(plan.cand or {}, ","), tostring(plan.pmK),
    tostring(plan.pm)}, "|") or ""
  if act == "wait" and (dec.started or (dec.act == act and dec.why == why and sameFlex and dec.rowKey == rowKey)) then
    return
  end
  dec.seq, dec.act, dec.why = dec.seq + 1, act, why
  dec.rowFlex, dec.rowKey = flex, rowKey
  if flex or act == "start" then dec.flex = flex end
  if act == "start" then
    if not dec.started and dec.enc then dec.enc.starts = dec.enc.starts + 1 end
    dec.started, dec.dmg0 = st.t, st.hitDmg and st.hitDmg.d
    dec.level = st.level -- (q103) the accepted pass keeps its level to its end
  end
  local explore = plan and plan.explore
  if explore == nil then explore = VEH.passExplore(id) end
  if act == "start" then f.explore = explore end
  local n2 = VEH.n2
  local lead = st.lead and st.lead.id == id and st.lead or nil
  local planSight = (phase == "prep" or f.hold) and plan or nil
  local okB = f.back
  local a = plan and plan.abilities or abilities or {}
  local s = VEH.passnetState()
  local arm, model, opt, cand
  local verdict = s.model
  if plan then
    arm, model = VEH.pmArm(plan)
    if arm == "chall" then verdict = s.chall end
    local style = VEH.style()
    local side = plan.mode == "oncoming" and "far" or plan.mode
    local pol = arm == "draw" and VEH.passExplore(plan.id) or nil
    opt = {side = side, k = VEH.passSightScale(plan), tail = style.reserveTail, gapS = 0, runT = style.runT,
      src = arm, p = pol and pol.p or 1, knob = pol and pol.knob or nil, void = pol and plan.optVoid or nil,
      voidWhy = pol and plan.optVoid and plan.voidWhy or nil}
    cand = plan.cand or {side}
  end
  local x = {mode = plan and plan.mode, v = n2(v), vL = n2(plan and plan.vL or f.vL or lead and lead.vL),
    gapL = n2(not plan and f.gap or lead and lead.gap), ids = plan and #plan.ids or f.cars,
    gapMode = plan and (plan.gap and 1 or 0), dPass = plan and n2(plan.dPass), tPass = n2(f.tPass or plan and plan.tPass),
    sight = n2(f.sight or planSight and st.sightDist),
    need = f.why ~= "fit" and n2(f.need or planSight and planSight.need) or nil,
    needSpawn = n2(f.needSpawn or planSight and planSight.needSpawn),
    boldMin = n2(check and check.boldMin or planSight and planSight.boldMin),
    div = n2(f.div), marginA = n2(check and check.marginA), marginB = n2(check and check.marginB),
    okB = okB ~= nil and (okB and 1 or 0) or nil, tm = n2(f.tm or check and check.tm),
    vt = n2(f.vt), vlat = n2(f.vlat), hw = n2(f.hw or hw), aAcc = a.aAcc, aBrk = a.aBrk, aLat = a.aLat}
  -- (q131 D review) the option's sight scale is part of x: `m` scores the scaled pass an mfv 3 model judged
  if opt then x.k = opt.k end
  -- (q132b, item 3) the encounter keeps the arm of the first plan row of its lead and track generation: a later plan
  -- of the same encounter (a re-plan after an abort or a lost return, another arm's draw) must not rewrite the arm
  -- its outcome is compared with (the owner's 0.4.23 log: a draw encounter ended with the champ arm)
  if plan and dec.enc and not dec.enc.armPlan then
    dec.enc.arm, dec.enc.mid, dec.enc.opt, dec.enc.armPlan = arm, model and model.id, opt, true
  end
  -- (q131 review F7) an encounter of plan-less wait rows still has its arm (format 2 keeps it in pmLead, so the later
  -- plan rows use the same one): else its summary would be dropped
  if not plan and dec.enc and not dec.enc.arm and s.format == 2 then
    local a2, m2 = VEH.pmArm({id = id})
    dec.enc.arm, dec.enc.mid = a2, m2 and m2.id
  end
  -- (q131 B3) the own speed now (this frame's, VEH.oppStep; x.v is the pass's planned speed) less the lead's: on the
  -- row (the dataset's column) and, the start's, on the outcome
  local dvDec = num(st.oppV) and x.vL and n2(st.oppV - x.vL) or nil
  if act == "start" then
    -- the start's: the plan's side and the planned time margin to the oncoming car at the return (check.tm; huge or
    -- absent without one: nil)
    dec.side = opt and opt.side
    dec.dvDec = dvDec
    local tm = check and check.tm
    dec.tailPred = num(tm) and tm < math.huge and n2(tm) or nil
  end
  c.send("dec", st.runId, {dv = 1, kind = dec.kind, fv = 2, did = did, seq = dec.seq,
    tgt = id, gen = dec.gen, act = act, why = why, x = x, explore = explore, m = VEH.passnetVerdict(x, verdict),
    arm = arm, mid = model and model.id, opt = opt, cand = cand, dvDec = dvDec,
    pm = plan and plan.pm, flex = flex, run = st.run and st.run.id == id and n2(st.run.t) or nil,
    level = dec.level or st.level})
end

-- One "pass" log record; with key (the skip logs) only when key changed
-- or PASS_LOG_REPEAT s after its last record (a long refusal stays
-- visible), then with n = the identical skips not logged since.
function VEH.passLog(c, f, key, plan, v, hw, check, abilities)
  VEH.passDecision(c, f, plan, v, hw, check, abilities)
  if f.phase == "skip" and f.why ~= "busy" then VEH.dbgCand("pass", false, f.why, f.id) end
  if key then
    if st.passKey == key then
      if st.t - (st.passKeyT or st.t) < (f.why == "sight" and VEH.PASS_LOG_REPEAT_SIGHT or VEH.PASS_LOG_REPEAT) then
        st.passKeyN = (st.passKeyN or 0) + 1
        return
      end
      f.n = st.passKeyN
    end
    st.passKey, st.passKeyT, st.passKeyN = key, st.t, 0
  end
  c.send("pass", st.runId, f)
end

-- The skips after which the pass is no longer wanted (VEH.passSkip drops
-- the pass-ready gap): nothing to gain behind the lead ("gain"), the lead
-- not ahead any more ("lead"). The others leave it wanted but not possible
-- yet, the ready gap kept: "busy" (another decision first), "horizon"
-- (no plan within the reach yet), "junction", "cross", "fit" (no lane
-- counts and the passing side too narrow now: the lead may move aside).
VEH.PASS_UNWANTED = {gain = true, lead = true, standing = true, moving = true}

-- Whether a pass of the lead is wanted (0.4.3 Q2, st.passWant: the lead's
-- id once its last plan said the gain is there, a plan or a skip other than
-- PASS_UNWANTED): before any probe exists the car asks the long window and
-- scans the sight (VEH.parkFrame), so the decision does not wait for them
-- (on the short window the wish track ends before tPass at 22 m/s,
-- "horizon"; the first probe's decision ended on the short window's sight;
-- the long window arriving mid-decision moved the line, "moved").
-- (q124c) The route a near pass needs ahead of the car, m: to its return (plan.sRet) and the profile's braking
-- from the speed it is driven at (as VEH.brakeWant) and a margin. The committed line is cut from the window at the
-- commit and the profile plans a stop at its end, so the pass must not find that end within its braking distance.
-- nil for another mode.
VEH.NEAR_WIN_MARGIN = 60
function VEH.nearWinNeed(plan, pw, v)
  if not (plan and plan.mode == "near" and plan.path and num(plan.sRet) and st.win and pw and num(v)) then return nil end
  local sRet = plan.sRet
  if plan.path ~= st.win then
    local q = P.pointAt(plan.path, plan.sRet)
    sRet = P.project(st.win, q.x, q.y, nil, q.z).s
  end
  local vp = max(v, num(plan.vWish) and plan.vWish or v)
  local a = st.lim and st.lim.brake
  local brake = num(a) and a > 0 and vp * vp / (2 * a) + vp * WIN.DELAY_S or 0
  return min(WIN.MAX_LEN, max(0, sRet - pw.s) + brake + VEH.NEAR_WIN_MARGIN)
end

function VEH.passWanted()
  local w, lead = st.passWant, st.lead
  return w ~= nil and lead ~= nil and lead.id == w and not st.pass
end

-- Whether the wanted pass still waits for the long window it asked
-- (VEH.winWant): the window shorter than the want (less WANT_STEP's
-- rounding), at most PASS_WIN_WAIT s from the want's start (GE answered in
-- ~0.45 s; a route end that never gives it costs that once per lead). A
-- window arriving mid-decision moved the line at the car (the evader's
-- "moved", its retry ~1.15 s at 16 m/s).
VEH.PASS_WIN_WAIT = 1
VEH.NEAR_WIN_GAP = 0.5 -- s
function VEH.passWinWait(plan, pw, v)
  local len, w = st.winWant, st.win
  -- (q124c) a near plan waits for the window its own want asks (VEH.nearWinNeed), at most PASS_WIN_WAIT s from the
  -- first round it was planned: the committed line is cut from that window, the profile stops at its end
  local nw = plan and pw and VEH.nearWinNeed(plan, pw, v)
  if not nw then st.nearWin = nil end -- (another mode's plan: the near attempt is over)
  if nw then
    -- (one attempt's rounds keep its clock; a gap of VEH.NEAR_WIN_GAP s between rounds, a skip, the commit or the
    -- pass's end ends it)
    local nwin = st.nearWin
    if not (nwin and nwin.id == plan.id and st.t - nwin.last < VEH.NEAR_WIN_GAP) then
      nwin = {id = plan.id, t = st.t}
      st.nearWin = nwin
    end
    nwin.last = st.t
    return w ~= nil and num(w.length) and w.length < nw - VEH.WANT_STEP and st.t - st.nearWin.t < VEH.PASS_WIN_WAIT or false
  end
  if not (VEH.passWanted() and num(len) and w and num(w.length)) then return false end
  return w.length < min(len, WIN.MAX_LEN) - VEH.WANT_STEP and st.t - (st.passWantT or st.t) < VEH.PASS_WIN_WAIT
end

-- Whether the window is still the one an evasion's end installed (anchored to the car's place) and its line
-- still runs beside the lead (tr: its track; the line a body width or more from it: a car back into a gap from
-- the oncoming lane), at most PASS_WIN_WAIT s: a pass planned on it sees the lead beside its line and plans no
-- move out (0.4.8 X-C1: fix L's scan between leads removed the one-round sight hold that had waited for the
-- next window; the plan on the end's window was refused "divider", the car stood across the centre line and
-- the oncoming car hit it).
function VEH.passEndWin(tr)
  local e, w, d = st.winEnd, st.win, st.dims
  if not (e and e.win == w and st.t - e.t < VEH.PASS_WIN_WAIT and d and num(tr.x) and num(tr.y)) then return false end
  return abs(P.project(w, tr.x, tr.y, nil, tr.z).lat) >= 2 * d.halfWidth
end

-- The skip values logged (fearless/pass plan's "gain" and "horizon": the
-- wish speed, the lead's, the gap to it; horizon's cars, tPass, need, dRet,
-- bound and its branch sub).
-- (0.4.7 pass-047 3: gapId, dFront, dRear the last gap return judged, nb the bold sight's need of a horizon
-- "need", gapRef 1 / queue the group's bound when a refused gap return ended the group; gapWhy and the per-car
-- list gaps from fearless/pass gapInfo; 0.4.8 N3: trkD, trkV, trkMin, trkMinD the wish track's reach and speed at
-- its horizon and its least speed and where, fearless/pass trackInfo)
VEH.PASS_SKIP_KEYS = {"vWish", "vL", "gap", "cars", "tPass", "need", "dRet", "bound", "hw", "room", "gapId",
  "dFront", "dRear", "nb", "gapRef", "queue", "trkD", "trkV", "trkMin", "trkMinD",
  "jleg", "jown"}

-- No pass now (why: plan's, "busy"): no probe for the evader. A skip
-- other than "busy" is the pass's decline of the lead (st.passNo, the
-- parked probe's precedence: VEH.passFirst).
function VEH.passSkip(c, id, why, info, v, hw, abilities)
  st.passObs, st.passPlan, st.passSince, st.nearWin = nil, nil, nil, nil
  if why ~= "busy" then st.passNo = {id = id, t = st.t} end
  if VEH.PASS_UNWANTED[why] then VEH.readyOff() end
  local f = {phase = "skip", why = why, id = id}
  if type(info) == "table" then
    for _, key in ipairs(VEH.PASS_SKIP_KEYS) do f[key] = VEH.n2(info[key]) end
    if type(info.sub) == "string" then f.sub = info.sub end
    if type(info.gapWhy) == "string" then f.gapWhy, f.gaps = info.gapWhy, info.gaps end
    f.np = VEH.RS.needLog(info.np)
  end
  VEH.passLog(c, f, tostring(id) .. ":" .. tostring(why), nil, v, hw, nil, abilities)
  return false
end

-- A plan seen on another path (a candidate, the driving path): its s
-- values projected there (the cars' centres at plan.t, sIn, sEnd, sRet).
function VEH.passView(plan, path)
  if path == plan.path then return plan end
  local function sOn(s)
    local q = P.pointAt(plan.path, s)
    return P.project(path, q.x, q.y, nil, q.z).s
  end
  local v = {}
  for key, x in pairs(plan) do v[key] = x end
  v.cars = {}
  for i, cr in ipairs(plan.cars or {}) do
    local cc = {}
    for key, x in pairs(cr) do cc[key] = x end
    cc.s = sOn(cr.s)
    v.cars[i] = cc
  end
  v.s, v.sIn, v.sEnd, v.sRet, v.path = sOn(plan.s), sOn(plan.sIn), sOn(plan.sEnd), sOn(plan.sRet), path
  -- the return beyond the path's end (a short candidate's): sRet clamps
  -- there, sRetPast keeps how far beyond it the plan's return lies (0.4.3
  -- Q2 review: passAccept's short-path rule never saw a clamped sRet)
  local q = P.pointAt(plan.path, plan.sRet)
  local pr = P.project(path, q.x, q.y, nil, q.z)
  local e = path.pts[path.n]
  local over = (q.x - e.x) * pr.tx + (q.y - e.y) * pr.ty
  if pr.i == path.n - 1 and over > 0 then v.sRetPast = over end
  return v
end

-- The plan's passed cars as a skip set.
function VEH.passIds(plan)
  local out = {}
  for _, id in ipairs(plan.ids or {}) do out[id] = true end
  return out
end

-- (0.4.19 68b) The mode, passed car ids in order, and the car ahead of the return gap.
function VEH.passShape(plan)
  return tostring(plan.mode) .. ":" .. table.concat(plan.ids or {}, ",") .. ":"
    .. (plan.gap and tostring(plan.gap.front) or "")
end

-- The oncoming lane interval of a pass on path from s: s0, s1, iv or nil.
function VEH.passInterval(path, s, view)
  return VEH.RS.interval(path, {halfWidth = st.dims.halfWidth}, {rhd = st.rhd == true, from = s,
    to = view.sRet + st.dims.rear + 10, at = view.sIn})
end

-- (q124c) The near plan for lead, or nil: a refused one is asked again every VEH.NEAR_RETRY_T s (sooner when the window
-- changed); the planner's refusal is logged as a rate-limited near_ skip row.
function VEH.passNearAsk(c, lead, pw, v, wish, abilities)
  local nr = st.nearNo
  if nr and nr.id == lead.id and nr.win == st.win and st.t - nr.t < VEH.NEAR_RETRY_T then return nil end
  local near, nearWhy, nearRes = VEH.nearPlan(pw, v, wish, abilities, lead.id)
  st.nearNo = not near and {id = lead.id, win = st.win, t = st.t} or nil
  if not near and type(nearWhy) == "string" and nearWhy:sub(1, 5) == "near_" then
    -- (the planner's refusal, rate-limited: the rows the room is learnt from)
    local r = type(nearRes) == "table" and nearRes or {}
    -- (its own key: the oncoming plan's skip rows keep their repeat counts)
    local key = tostring(lead.id) .. ":" .. tostring(nearWhy)
    if st.nearKey ~= key or st.t - (st.nearKeyT or 0) >= VEH.PASS_LOG_REPEAT then
      st.nearKey, st.nearKeyT = key, st.t
      c.send("pass", st.runId, {phase = "skip", why = nearWhy, side = "near", id = lead.id, at = VEH.n2(r.s),
        vNeed = VEH.n2(r.vNeed), e = VEH.n2(r.e), eP = VEH.n2(r.eP), need = VEH.n2(r.need), uCar = VEH.n2(r.uCar),
        hw = VEH.n2(r.hw), wide = r.wide, fR = VEH.n2(r.fR), mx = VEH.n2(r.mx), sx = VEH.n2(r.sx), rn = r.rn})
    end
  end
  return near
end

-- (q131 D2) The side of a pass an mfv 3 model drives (the lead's arm "champ" | "chall", "side" open, a default plan
-- oncoming or near): the other side's plan, if it holds (default oncoming: the near plan, asked as the flip does;
-- default near: the oncoming plan), and the model's choice (VEH.PN.choose, the default first, no sight scale) between
-- the two. Returns the plan taken and nearHeld (the near plan when it was asked, so the row's cand lists it).
function VEH.passSide(c, k, lead, pw, v, wish, abilities, plan, far0, nearHeld)
  -- (no mfv 3 model in the file: the arm is drawn where it always was, VEH.passModel)
  local s = VEH.passnetState()
  if not ((s.model and s.model.mfv == 3) or (s.chall and s.chall.mfv == 3)) then return plan, nearHeld end
  local arm, model = VEH.pmArm({id = lead.id})
  if not (model and model.mfv == 3 and (arm == "champ" or arm == "chall")) then return plan, nearHeld end
  local open = false
  for _, knob in ipairs(VEH.optOpen()) do open = open or knob == "side" end
  if not open then return plan, nearHeld end
  local function side(p) return p.mode == "oncoming" and "far" or p.mode end
  -- (sticky, as the draw's pol.side: the side the model took for this lead's generation is kept while its plan
  -- holds; costs close to each other would otherwise flip the side, and the probe with it, round to round. The lock
  -- "far" holds only while the far plan is clear (VEH.nearClear): one that cannot start (an oncoming car known, the
  -- sight below the need) is chosen afresh, L.side following the new choice; the lock "near" holds while the near
  -- plan does. A plan the model's choice decided carries plan.pmSide, so its probe is tied to the lead's generation
  -- like a scaled plan's, q131 D review G1.)
  local L = VEH.pmLead(lead.id)
  local function mark(p)
    p.pmSide = true
    return p
  end
  if L.side == "far" and far0 and VEH.nearClear(far0) then return mark(far0), nearHeld end
  if L.side == "near" and plan.mode == "near" then return mark(plan), nearHeld end
  local other
  if plan.mode == "oncoming" then
    nearHeld = nearHeld or VEH.passNearAsk(c, lead, pw, v, wish, abilities)
    other = nearHeld
  else
    other = far0
  end
  if not other or other == plan then return plan, nearHeld end
  if L.side == "near" and other.mode == "near" then return mark(other), nearHeld end
  -- (the model's inputs hold the sight, which the plan's own round takes after this)
  if st.sightDist == nil then st.sightDist = VEH.sightScan(k) end
  plan.abilities, other.abilities = abilities, abilities
  local ok, i = pcall(function()
    return VEH.PN.choose(model, {{x = VEH.pmX(plan, v, pw.hw), side = side(plan)},
      {x = VEH.pmX(other, v, pw.hw), side = side(other)}})
  end)
  if not ok or i == nil then return plan, nearHeld end
  local took = i == 2 and other or plan
  L.side = side(took)
  return mark(took), nearHeld
end

-- At each new observation (after parkRound): the committed pass's step, or
-- the plan of a pass of the car ahead (st.passObs, st.passPlan). Returns
-- true when the driving path changed.
VEH.LANE_STUCK_T = 3 -- s
function VEH.passRound(c, k, pr)
  VEH.pmCharge()
  if st.pass then st.standBack = nil return VEH.passStep(c, k, pr) end
  if st.passCaps then st.passCaps, st.profDirty = nil, true end
  if st.standBack and VEH.passStandRecheck(c, k, pr) then return false end
  local ev, lead = st.ev, st.lead
  local tracks = st.traffic and st.traffic.tracks
  local tr = lead and tracks and tracks[lead.id]
  -- (a rejected velocity, fearless/traffic tr.velBad: no lead to pass yet, 0.4.3 5e case E)
  if not (ev and st.win and st.dims and tr and not tr.velBad and (tr.class == "lead" or tr.class == "stopped")) then
    -- (a new plan later starts its own time bound: VEH.passLate)
    st.passObs, st.passPlan, st.passSince, st.passWant = nil, nil, nil, nil
    VEH.readyOff()
    return false
  end
  -- (q103 phase B) the levels under PASS_MIN (30, 40 %) never overtake a moving car: it is followed (a standing one
  -- is gone round as before)
  if tr.class == "lead" and VEH.passNoMoving() then
    st.passObs, st.passPlan, st.passSince, st.passWant = nil, nil, nil, nil
    VEH.readyOff()
    return false
  end
  local v = max(k.u, 0)
  -- (q115) lane driving on a one-way road changes lanes itself: a pass only once no lane gets the car on
  local lp = VEH.lanePickOn()
  if lp and not (lp.stuck and st.t - lp.stuck >= VEH.LANE_STUCK_T) and not (ev.cur or ev.rec) then
    st.passObs, st.passPlan, st.passSince, st.passWant = nil, nil, nil, nil
    VEH.readyOff()
    return false
  end
  local ok, abilities = pcall(VEH.passAbilities, v)
  if not ok then abilities = nil end
  -- At a held standstill, the parked planner can choose either side and cover the whole queue.
  local queue = st.standQueue
  if queue and queue.id == lead.id and not queue.started then
    return VEH.passSkip(c, lead.id, st.crossStop and "cross" or "busy", nil, k.u, pr.hw, abilities)
  end
  -- a standing car's pass planned style.stuckWait ago and never committed
  -- (fearless/evader refused every line, e.g. "moved" from a standstill
  -- close behind it): declined, the parked probe's car (VEH.passFirst)
  if VEH.passLate(tr) then return VEH.passSkip(c, lead.id, "late", nil, k.u, pr.hw, abilities) end
  local po = st.passObs
  -- a decision runs on the probe it started with
  if po and ev.cur and ev.cur.id == po.id then return false end
  -- a standing car the pass declined since it stands is the parked probe's
  -- (VEH.passFirst): its pending plan dropped, no new one (VEH.passYields)
  if VEH.passYields(tr) then return VEH.passSkip(c, lead.id, "standing", nil, k.u, pr.hw, abilities) end
  -- one obstacle at a time: another one decided or passed, a parked car ahead
  if ev.rec or ev.cur or st.pkObs then return VEH.passSkip(c, lead.id, "busy", nil, k.u, pr.hw, abilities) end
  -- a crossing car yielded to (fearless/cross, 10.6): no pass now
  if st.crossStop then return VEH.passSkip(c, lead.id, "cross", nil, k.u, pr.hw, abilities) end
  local pw = P.project(st.win, k.rx, k.ry, st.winHint, k.z)
  -- a road whose lanes are not known is planned as fearless/pass does for
  -- lf = nil (two-way, the divider at the centre: the reservation and the
  -- sight check, 0.4.3 motorway play test) when the passing side beside the
  -- lead fits the car (VEH.passFits; 0.4.3 5f case A: the half-width gate
  -- passUnknownHw 5 kept the car 55 s behind a slow lead on a 5.8 m road
  -- with 1.48 m to spare and no oncoming car)
  if not VEH.laneKnown(st.win) then
    local fit, info = VEH.passFits(tr, P.pointAt(st.win, pw.s).hw, pw.s)
    if not fit then return VEH.passSkip(c, lead.id, "fit", info, k.u, pw.hw, abilities) end
  end
  VEH.junctions(st.win)
  local wish = VEH.wishProf(st.win, pw.s, v)
  local plan, why, gain = VEH.PS.plan(st.traffic, st.win, wish, {s = pw.s, v = v, dims = st.dims, lat = pw.lat},
    VEH.style(), {id = lead.id, now = st.t, rhd = st.rhd == true, stopA = stopCap(), explore = VEH.passExplore(lead.id)})
  -- (q124c) the near side over the shoulder when the oncoming lane is not clearly free (or none was planned)
  local far0 = plan and plan.mode == "oncoming" and plan or nil
  local nearHeld
  if not (plan and VEH.nearClear(plan)) and not (plan and plan.mode ~= "oncoming") then
    nearHeld = VEH.passNearAsk(c, lead, pw, v, wish, abilities)
    if nearHeld then plan, why = nearHeld, nil end
  end
  -- (q131 C1) The side flip of an option draw: the side today's choice would not take, where its plan holds (the near
  -- plan is asked as above when the far one was clear); otherwise void, the default side drives.
  -- (q131 review F3) The first round the flip applies stores the side taken (pol.side): later rounds of the policy aim
  -- at it (near: ask, rate-limited; far: the oncoming plan); a stored side that does not hold this round is void.
  local pol = st.explore and VEH.passExplore(lead.id)
  local void, voidWhy
  if type(pol) == "table" and pol.flip and plan then
    local stored = pol.side
    local want = stored
      or (plan.mode == "near" and "far" or plan.mode == "oncoming" and VEH.nearClear(plan) and "near" or nil)
    if want == "near" and plan.mode == "oncoming" then
      nearHeld = VEH.passNearAsk(c, lead, pw, v, wish, abilities)
      if nearHeld then plan, why = nearHeld, nil end
    elseif want == "far" and plan.mode == "near" and far0 then
      plan, why = far0, nil
    end
    local took = plan.mode == "near" and "near" or plan.mode == "oncoming" and "far" or nil
    if want and took == want then
      pol.side = want
    else
      void = true
      -- (q153) why the flip did not hold, for the row
      voidWhy = stored and "lost" or took == nil and "lanes" or want == "far" and "no_far" or "no_near"
      -- (q153) A side flip infeasible in its first round (no side stored yet, a near or oncoming plan) is drawn again as
      -- the k knob: among the feasible open knobs, p = e.p / (#open - 1) / nk. This round's plan was made with the
      -- default k (its row stays void); the new policy table applies from the next round, so this plan keeps its own.
      local open, e = VEH.optOpen(), st.explore
      local hasK = false
      for _, knob in ipairs(open) do hasK = hasK or knob == "k" end
      if not stored and took and hasK and #open > 1 and e.pass and e.pass.policy == pol then
        local ks = e.optK or VEH.OPT_K
        local nk = #ks
        e.pass.policy = {u = pol.u, knob = "k", k = ks[min(nk, 1 + math.floor(e.rng() * nk))],
          p = e.p / (#open - 1) / nk, redraw = "side"}
        voidWhy = "redraw"
      end
    end
  end
  -- (q131 D2) A champion or challenger with an mfv 3 model chooses the side too
  if plan and type(pol) ~= "table" and (plan.mode == "oncoming" or plan.mode == "near") then
    plan, nearHeld = VEH.passSide(c, k, lead, pw, v, wish, abilities, plan, far0, nearHeld)
  end
  -- (q103 phase B review) the levels without passes: the group of a plan holds standing cars only
  if plan and VEH.passNoMoving() then
    plan = VEH.passStillOnly(plan, tracks)
    if not plan then why, gain = "moving", nil end
  end
  local wanted = (plan or not VEH.PASS_UNWANTED[why]) and lead.id or nil
  if wanted ~= st.passWant then st.passWant, st.passWantT = wanted, st.t end
  if not plan then return VEH.passSkip(c, lead.id, why, gain, v, pw.hw, abilities) end
  -- (q131 C1) the sides evaluated this round whose plans held, for the decision row
  local cand = {}
  if far0 then cand[#cand + 1] = "far" end
  if nearHeld then cand[#cand + 1] = "near" end
  if plan.mode == "lanes" then cand[#cand + 1] = "lanes" end
  local explore = st.explore
  -- the decision takes time (the ground probes) while the car still follows:
  -- the end padded by the lead's travel over the decision's age (the
  -- longest one measured for this lead; for a new lead, or after a pass
  -- ended, the car's running estimate st.passAgeEst, PASS_AGE0 before the first)
  local measured = st.passAge and st.passAge.id == lead.id and st.passAge.a
  local age = measured or st.passAgeEst or VEH.PASS_AGE0
  local agePad = min(VEH.PASS_PAD_MAX, max(0, plan.vL or 0) * age * VEH.PASS_AGE_K)
  -- and by the shortfall an acceptance measured on the candidate's line
  local short = st.passShort and st.passShort.id == lead.id and st.passShort.d or 0
  local young = st.passShortYoung and st.passShortYoung.id == lead.id and st.passShortYoung.byShape
  -- (and the group pass's gap return fallbacks, fearless/pass plan.alts, 0.4.7 pass-047 6d)
  local all = {plan}
  for _, a in ipairs(plan.alts or {}) do all[#all + 1] = a end
  for _, p in ipairs(all) do
    p.path = st.win
    p.abilities = abilities
    p.cand, p.optVoid, p.voidWhy = cand, void, voidWhy
    p.usedMeasuredAge = measured and true or nil
    -- (0.4.19 68b) Both shortfalls measure the extra pad above the age pad.
    -- (q93) a moving lead passed into a free lane, no oncoming car tracked: room for it to speed up (PASS_SPARE)
    -- (q106) and the long spare when it fits the window (VEH.passLong)
    -- (q151) A tracked oncoming car no longer blocks it when its meeting point with the own car lies beyond the line
    -- (VEH.passOncFar, per length); why it failed goes to the flex row (freeWhy, the first reason).
    local pad0 = agePad + max(short, young and young[VEH.passShape(p)] or 0)
    local function far(len) return not plan.oncAny or VEH.passOncFar(p, pad0, len, v) end
    local base = p.mode == "oncoming" and not p.gap and not plan.alts and not p.standing
    local free = base and far(VEH.PASS_SPARE)
    local freeWhy = p.mode == "oncoming" and not free
      and (p.gap and "gap" or not far(VEH.PASS_SPARE) and "onc" or plan.alts and "alts" or "standing") or nil
    p.long = free and far(VEH.PASS_LONG) and VEH.passLong(p, pad0, VEH.PASS_LONG) or nil
    if explore then VEH.passFlexPlan(p, pad0, free, lead.id, far, freeWhy) end
    p.spare = p.long and (p.flex and p.flex.got or VEH.PASS_LONG)
      or free and (p.vL or 0) >= VEH.PASS_SPARE_V and VEH.PASS_SPARE or nil
    local pad = pad0 + (p.spare or 0)
    if pad > 0 then
      p.sEnd, p.sRet, p.dPass = p.sEnd + pad, p.sRet + pad, p.dPass + pad
      p.pad = pad
    end
  end
  -- (the time bound runs while the own car stands: a moving car's plan is
  -- planned again from each new place, a standing car's never changes)
  if not (st.passSince and st.passSince.id == plan.id) or v >= STILL_V then st.passSince = {id = plan.id, t = st.t} end
  -- the pass waits for the long window (VEH.passWinWait) and a two-way
  -- one for its sight before the probe (0.4.3 Q2): the plan stays pending
  -- (VEH.passLate, the parked probe's skip) without an evader attempt the
  -- acceptance would refuse "sight" or the window move "moved" (each retry
  -- ~1.1 s); the acceptance still checks the sight on the real line
  -- (or the respawned car's need, plan.needSpawn: style.sightTrust, 0.4.3 5f)
  -- (0.4.8 fix L) a lead's first round: the scan's result in force (VEH.sightScan), parkFrame exposes it after
  if st.sightDist == nil then st.sightDist = VEH.sightScan(k) end
  local function sightHeld(p)
    return p.mode == "oncoming" and not VEH.passSightStart(st.sightDist, p.need, p.needSpawn,
      VEH.passBold(p.need, VEH.passIds(p), p.boldMin, p.boldDiv, VEH.RS.SIGHT_HYST, p), VEH.passSightScale(p), p.boldDiv,
      VEH.passPlainFirst(p))
  end
  local endWin = VEH.passEndWin(tr)
  local winHold = VEH.passWinWait(plan, pw, v) or endWin
  local gapFirst = VEH.passGapFirstOn(lead.id)
  -- The plan taken of p and its gap returns: plan, hold, choice.
  local function choose(p)
    local hold = winHold and "window" or sightHeld(p) and "sight" or nil
    -- Keep a group whose sight holds, including bold sight, when no oncoming
    -- car is tracked. With one tracked, keep the 6e preference for a clean gap.
    local keepGroup = not gapFirst and not hold and not p.oncAny
    local choice = p.alts and keepGroup and not VEH.passClean(p) and "bold_group" or nil
    if p.alts and hold ~= "window" and not keepGroup then
      for _, a in ipairs(p.alts) do
        if VEH.passClean(a) then return a, nil, choice end
      end
      if hold == "sight" or gapFirst then
        for _, a in ipairs(p.alts) do
          if not sightHeld(a) then return a, nil, choice end
        end
      end
      if gapFirst then p = p.alts[#p.alts] end
    end
    return p, hold, choice
  end
  local hold, choice
  plan, hold, choice = choose(plan)
  if hold ~= "window" then
    plan, hold, choice = VEH.passModel(all, plan, hold, choice, choose, sightHeld, v, pw.hw)
  end
  if hold then
    st.passObs, st.passPlan = nil, plan
    local f = {phase = "skip", why = hold, hold = true, id = plan.id, sight = VEH.n2(st.sightDist),
      need = VEH.n2(plan.need), needSpawn = VEH.n2(plan.needSpawn), np = VEH.RS.needLog(plan.np),
      len = VEH.n2(st.win.length), endWin = endWin or nil}
    if hold == "sight" then
      VEH.sightBlk(f)
      VEH.boldWhyLog(f, st.sightDist, plan.needSpawn,
        VEH.passBold(plan.need, VEH.passIds(plan), plan.boldMin, plan.boldDiv, VEH.RS.SIGHT_HYST, plan),
        VEH.passSightScale(plan))
    end
    VEH.passLog(c, f, tostring(plan.id) .. ":" .. hold, plan, v, pw.hw)
    return false
  end
  local obs = VEH.PS.probe(st.win, {s = pw.s, front = st.dims.front}, plan,
    {now = st.t, shoulder = plan.mode ~= "near" and (VEH.passShoulder(pw.s, plan)) or nil, near = plan.nearReach,
      reach = VEH.nearWinNeed(plan, pw, v)})
  local q = P.pointAt(st.win, plan.sIn)
  obs.fx, obs.fy, obs.win, obs.seq = q.x, q.y, st.win, st.seq
  if st.explore or plan.pmK or plan.pmSide then obs.exploreGen = VEH.trackGen(plan.id) end
  ev.handled[obs.id] = nil -- an earlier pass of the same car
  st.passObs, st.passPlan = obs, plan
  if st.passPrep ~= obs.id then
    st.passPrep = obs.id
    VEH.passLog(c, {phase = "prep", why = choice, id = plan.id, ids = #plan.ids, mode = plan.mode, dPass = VEH.n2(plan.dPass),
      tPass = VEH.n2(plan.tPass), need = VEH.n2(plan.need), vL = VEH.n2(plan.vL), vWish = VEH.n2(plan.vWish)},
      nil, plan, v, pw.hw)
  else
    VEH.passDecision(c, {phase = "prep", id = plan.id}, plan, v, pw.hw)
  end
  return false
end

-- Whether a candidate starts with the car already out (0.4.3 Q2-c): the
-- driving path's own body over the divider at the car's front (fearless/
-- reserve interval from the car: it begins at or behind the front), and
-- the candidate within the evader's COMMIT_LAT of it at the car and at the
-- front (no sideways jump). At 11 m/s a car still on its way into the lane
-- from the full road's line, closing at 15 m/s, was refused "divider" with
-- the divider 3.7 m behind its front and passed at the retry ~1 s later.
function VEH.passOut(sol, d)
  local path = st.path
  if not (path and sol and sol.path and num(sol.s)) then return false end
  local ps = P.pointAt(sol.path, sol.s)
  local pr = P.project(path, ps.x, ps.y, nil, ps.z)
  local s0 = VEH.RS.interval(path, {halfWidth = d.halfWidth}, {rhd = st.rhd == true, from = pr.s,
    to = pr.s + d.front + 1})
  if not (s0 and s0 <= pr.s + d.front) then return false end
  for _, ds in ipairs({0, d.front}) do
    local q = P.pointAt(sol.path, sol.s + ds)
    local pq = P.project(path, q.x, q.y, nil, q.z)
    if abs(pq.lat) > EVR.COMMIT_LAT then return false end
  end
  return true
end

-- (0.4.7 pass-047 6d) A group pass (fearless/pass plan without a gap, with
-- plan.alts) the acceptance refused for a reason a retry of the same plan
-- meets again (PASS_GROUP_HARD): the lead's next plans take its gap returns
-- first (VEH.passRound, st.passGapFirst = {id = the lead's id, why, car,
-- t}, dropped with another lead). The sight, the divider or a rebuild retry
-- the group. (0.4.7 pass-047 6e, Codex X-m1) bound to the refusal's cause:
-- dropped once the car it named (the oncoming, stopped or validate car)
-- left the tracking, and in any case PASS_GAP_FIRST_T s after the refusal
-- (a later refusal sets it anew): before, it stayed on for the same lead
-- after the oncoming car had gone.
VEH.PASS_GROUP_HARD = {no_exit = true, oncoming = true, stopped = true, validate = true, shoulder = true,
  gap_first = true}
VEH.PASS_GAP_FIRST_T = 8
function VEH.passGroupRefused(plan, why, car)
  if plan and not plan.gap and plan.alts and #plan.alts > 0 and VEH.PASS_GROUP_HARD[why] then
    st.passGapFirst = {id = plan.id, why = why, car = car, t = st.t}
  end
end

-- (0.4.7 pass-047 6e) Whether plan p (fearless/pass plan) passes cleanly:
-- off a two-way road, or the sight seen now (st.sightDist) meets its need
-- without the bold need (VEH.passSightStart: "seen" or "trust"), and no
-- known oncoming car meets its line (p.onc). VEH.passRound's order and the
-- acceptance's (a bold group with a clean gap return: "gap_first").
-- (q103 phase B) Below 100 % a NEW pass (its choice, its hold, its acceptance) is asked the level's extra sight, the
-- scale on the need (LV.of(L).sightX > 1): the model's release (plan.pmK) and data mode's scale are off there. The
-- re-checks of an accepted pass (committed true: passStep's sight rounds) never take it: they keep the 100 % need
-- (the level change itself waits for the pass's end, VEH.setLevel). Nil at 100 %: the scale as before.
function VEH.passCalm()
  local L = st.level
  return num(L) and L < VEH.LV.DEFAULT
end

-- (q103 phase B review) The levels under PASS_MIN (30, 40 %): a moving car is followed, never passed (neither by a
-- pass nor by a lane change); a standing one is gone round as before.
function VEH.passNoMoving()
  return VEH.passCalm() and not VEH.LV.of(st.level).passes
end

-- The plan, or the first of its fallbacks (plan.alts: the gap returns over the group's first cars), whose passed cars
-- all stand (below STILL_V, or the track's class stopped / parked: fearless/pass still()); nil when none does.
function VEH.passStillOnly(plan, tracks)
  local function still(p)
    for _, c in ipairs(p.cars or {}) do
      local tr = tracks and tracks[c.id]
      if not ((num(c.v) and c.v < STILL_V) or tr and (tr.class == "stopped" or tr.class == "parked")) then return false end
    end
    return true
  end
  if still(plan) then return plan end
  for _, a in ipairs(plan.alts or {}) do
    if still(a) then
      a.alts = nil
      return a
    end
  end
  return nil
end

function VEH.passSightScale(plan, committed)
  if not committed and VEH.passCalm() then return VEH.LV.of(st.level).sightX end
  local k = plan.pmK or plan.explore and plan.explore.k
  if k then return k end
  -- (q163) every lead above 100 % without an experiment's own scale: the level's, 1 - SIGHT_CUT f
  local f = VEH.levelF()
  return f > 0 and 1 - VEH.Q163.SIGHT_CUT * f or nil -- (above 100 % only: the calm side's sightX below)
end

-- Whether the plain need is tried first (VEH.passSightOk plainFirst): a plan the model released, and the level's scale
-- (q163), so a pass the 100 % rules would start is never refused for the scaled check's extra conditions.
function VEH.passPlainFirst(plan)
  return plan.pmK ~= nil or not (plan.explore and plan.explore.k) and VEH.levelF() > 0
end

-- The model's hold per lead (s): PM_HOLD_S, shorter above 100 %, longer below (q163).
function VEH.pmHoldS() return VEH.PM_HOLD_S - VEH.Q163.HOLD_CUT * VEH.levelF() end

function VEH.passClean(p)
  local k = VEH.passSightScale(p)
  local by = p.mode ~= "oncoming" and "seen"
    or VEH.passSightStart(st.sightDist, p.need, p.needSpawn, k and {min = p.boldMin, free = false}, k, p.boldDiv)
  return by ~= nil and by ~= "bold" and not p.onc
end

-- The first of a group pass's gap returns (plan.alts) that passes cleanly
-- (VEH.passClean), else nil.
function VEH.passCleanAlt(plan)
  if plan.gap then return nil end
  for _, a in ipairs(plan.alts or {}) do
    if VEH.passClean(a) then return a end
  end
  return nil
end

-- Whether the lead id's gap returns go first (st.passGapFirst, above): a
-- flag of another lead, past PASS_GAP_FIRST_T or whose car left the
-- tracking is dropped.
function VEH.passGapFirstOn(id)
  local g = st.passGapFirst
  if g == nil then return false end
  local tracks = st.traffic and st.traffic.tracks
  if g.id ~= id or not num(g.t) or st.t - g.t > VEH.PASS_GAP_FIRST_T
    or (g.car ~= nil and not (type(tracks) == "table" and tracks[g.car])) then
    st.passGapFirst = nil
    return false
  end
  return true
end

-- fearless/evader ctx.accept for an overtake (10.5 decisions 4, 5): the
-- oncoming lane's interval free and seen ("oncoming", "sight"), the moving
-- footprints ("validate") and a way back unless (a)'s margin is wide.
function VEH.passAccept(c, cons, sol, pw, v)
  st.resPend, st.passPend = nil, nil
  local plan = st.passPlan
  if not plan then return false, "lost" end
  if (st.explore or plan.pmK or plan.pmSide) and st.passObs and st.passObs.exploreGen ~= VEH.trackGen(plan.id) then return false, "lost" end
  if VEH.leadBraking(plan.id) >= VEH.GAP_BACK_LEAD_A then
    VEH.passLog(c, {phase = "skip", why = "lead_braking", id = plan.id},
      tostring(plan.id) .. ":lead_braking", plan, sol.v, pw and pw.hw)
    return false, "lead_braking"
  end
  local d, style, T = st.dims, VEH.style(), st.traffic
  -- Refresh from the car after a probe delay or a window change. Keep measuring
  -- against the original probe's back, even if acceptance runs twice to confirm.
  local probeWin = st.passObs and st.passObs.win or plan.path
  local movedWindow = probeWin ~= st.win
  if pw and (plan.path ~= st.win or st.t - plan.t > VEH.PASS_REPLAN_AGE) then
    local fresh, freshWhy = VEH.PS.plan(T, st.win, VEH.wishProf(st.win, pw.s, v), {s = pw.s, v = v, dims = d, lat = pw.lat},
      style, {id = plan.id, now = st.t, rhd = st.rhd == true, stopA = stopCap(), explore = plan.explore,
      near = plan.mode == "near" or nil})
    if fresh and plan.mode == "near" then
      if fresh.mode == "near" then fresh.near, fresh.nearReach = plan.near, plan.nearReach else fresh = nil end
    end
    -- (a gap return the sight hold took over its group pass, 0.4.7 pass-047 6d: the fresh plan's fallback)
    if fresh and plan.gap and not fresh.gap then
      for _, a in ipairs(fresh.alts or {}) do
        if #a.ids == #plan.ids and a.gap and a.gap.front == plan.gap.front then
          fresh = a
          break
        end
      end
    end
    -- the probe's back on the path it was built on (a window rebuilt since moves s)
    local sBack = st.passObs and st.passObs.probe and st.passObs.probe.sBack or plan.sEnd
    local back = P.pointAt(probeWin, sBack)
    local anchor = P.project(st.win, back.x, back.y, nil, back.z)
    local rolledWindow = not plan.standing and st.passObs and (st.passObs.reanchored or st.passObs.seq ~= st.seq
      and abs(anchor.s - sBack) > VEH.PASS_SHORT_TOL)
    if rolledWindow and (anchor.s <= pw.s or anchor.s >= st.win.length
      or abs(anchor.lat + devAt(st.win, anchor)) > anchor.hw
      or back.tx * anchor.tx + back.ty * anchor.ty <= 0
      or abs(P.pointAt(st.win, anchor.s).z - back.z) > VEH.ROUTE_SHIFT_DZ) then
      return false, "moved"
    end
    local sEnd = nil
    if fresh then
      local q = P.pointAt(st.win, fresh.sEnd)
      sEnd = P.project(probeWin, q.x, q.y, nil, q.z).s
    end
    -- the decision's age for the next probe's pad (the longest one of this car)
    local age = st.t - plan.t
    if not (st.passAge and st.passAge.id == plan.id and st.passAge.a >= age) then
      st.passAge = {id = plan.id, a = age}
    end
    -- (0.4.10 game test 4.12.) the car's running estimate, kept across leads and pass ends: the decision's age
    -- is the car's (the ground probes, the retry's wait), not the lead's; a new lead's first probe padded by it
    -- (before: PASS_AGE0 0.5 s against ~1.1 s measured, every new lead's and every abort's first probe "rebuild")
    -- (per run: st is new at each run's start; passPadClear leaves it)
    if num(age) and age >= 0 then
      local a = min(VEH.PASS_AGE_EST_MAX, max(VEH.PASS_AGE_EST_MIN, age))
      local e = st.passAgeEst or VEH.PASS_AGE0
      st.passAgeEst = e + VEH.PASS_AGE_W * (a - e)
    end
    -- sBack is the probe's back: the end of the constraint the evader's line
    -- keeps out of the lead's lane (the plan's padded sEnd, the own rear
    -- passGap ahead of the passed cars' front); sEnd the fresh plan's own
    -- end on the same path. One within PASS_SHORT_TOL beyond the back is
    -- taken at the back (below): the end check on the candidate's line
    -- (PS.endOn) then measures the real end against it with the same
    -- tolerance (not twice), and validate sweeps the line's footprints
    -- (q131 review F1) a fresh plan of another mode (oncoming -> lanes at a 2+1 stretch) is never the same pass
    local samePass = fresh and fresh.id == plan.id and #fresh.ids == #plan.ids and fresh.mode == plan.mode
    if samePass and rolledWindow then
      samePass = (fresh.gap == nil) == (plan.gap == nil)
        and (not fresh.gap or fresh.gap.front == plan.gap.front)
      for i, id in ipairs(plan.ids) do
        if fresh.ids[i] ~= id then samePass = false break end
      end
    end
    -- sEnd and sBack are both on the probe's window, so a window rebuilt since
    -- changes nothing here: a later end than the probed back is still refused
    -- (the next observation's probe covers it).
    -- (q93) the spare is the pass's, not the decision's: the start is judged without it
    -- (and a probe with the spare is not taken for a return into a gap)
    if plan.spare and fresh and fresh.gap then samePass = false end
    if not (samePass and sEnd <= sBack - (plan.spare or 0) + VEH.PASS_SHORT_TOL) then
      -- (0.4.8 fix K R1) the age pad already at PASS_PAD_MAX (the 15:56 case: a long decision at speed) cannot grow
      -- to cover a shortfall: the part of it (+ the tolerance) the next age pad does not cover goes to passShort,
      -- the next pad at least this pad plus the shortfall (before: the same plan refused again and again)
      local short = nil
      local agePad = min(VEH.PASS_PAD_MAX, max(0, plan.vL or 0) * st.passAge.a * VEH.PASS_AGE_K)
      if samePass and num(sEnd) and num(sBack)
        and agePad >= VEH.PASS_PAD_MAX - 1e-6 then
        local prev = st.passShort and st.passShort.id == plan.id and st.passShort.d or 0
        short = min(VEH.PASS_SHORT_MAX, max(prev, (plan.pad or 0) + sEnd - sBack + VEH.PASS_SHORT_TOL - agePad))
        st.passShort = {id = plan.id, d = short}
      elseif samePass and plan.usedMeasuredAge and num(sEnd) and num(sBack) then
        -- (0.4.19 68b) With this lead's measured age already in the probe, learn the remaining growth
        -- for the same pass shape. The next age pad already covers part of the needed pad.
        local shape = VEH.passShape(plan)
        if shape == VEH.passShape(fresh) then
          local young = st.passShortYoung
          local prev = young and young.id == plan.id and young.byShape[shape] or 0
          local need = (plan.pad or 0) + sEnd - sBack + VEH.PASS_SHORT_TOL - agePad
          local d = min(VEH.PASS_SHORT_YOUNG_MAX, max(prev, need))
          if d > prev then
            if not young or young.id ~= plan.id then
              young = {id = plan.id, byShape = {}}
              st.passShortYoung = young
            end
            young.byShape[shape], short = d, d
          end
        end
      end
      VEH.passLog(c, {phase = "skip", why = "rebuild", id = plan.id, age = VEH.n2(age), sEnd = VEH.n2(sEnd),
        sBack = VEH.n2(sBack), pad = VEH.n2(plan.pad), short = VEH.n2(short), freshWhy = freshWhy,
        movedWindow = movedWindow or nil}, tostring(plan.id) .. ":rebuild",
        plan, v, pw.hw)
      return false, "rebuild"
    end
    -- the fresh plan ends where the committed constraint does (the probe's back)
    local sB = anchor.s
    if sB > fresh.sEnd then
      local dS = sB - fresh.sEnd
      fresh.sEnd, fresh.sRet, fresh.dPass, fresh.pad = sB, fresh.sRet + dS, fresh.dPass + dS, max(0, dS)
      fresh.spare, fresh.long = plan.spare, plan.long
    elseif fresh.sEnd > sB then
      -- within the tolerance beyond the back: the end at the back, the return's end kept
      fresh.dPass, fresh.sEnd = fresh.dPass - (fresh.sEnd - sB), sB
    end
    fresh.flex = plan.flex -- (q109) the rebuilt plan keeps the probed line's draw and length.
    fresh.cand, fresh.optVoid, fresh.voidWhy = plan.cand, plan.optVoid, plan.voidWhy -- (q131 C1, q153)
    fresh.path = st.win
    VEH.pmKeep(plan, fresh)
    plan, st.passPlan = fresh, fresh
  end
  local view = VEH.passView(plan, sol.path)
  local ego = {s = sol.s, v = sol.v, dims = d}
  -- the drive once committed (the passed cars' leadStop and comfortV off,
  -- the lane mode's and the path's caps on: VEH.wishProf driven): on the
  -- candidate's line (its lane change slows a pass from a following speed),
  -- so its end may come later than the plan's on the window; the oncoming
  -- fit and the sight need hold on it as well as on the evader's profile
  -- (0.4.3 Q2-c: a lane slow cap the check did not know aborted the start
  -- 0.02 s later, passStep checking on the driven profile)
  -- (pass-047 6, Codex M3) a line that needs the shoulder: its gates (no
  -- oncoming car in reach, the surveyed ground) hold at the acceptance too
  if st.passObs and st.passObs.shoulderPass and VEH.passLineShoulder(sol, view) then
    local okS, whyS = VEH.passShoulder(pw and pw.s or sol.s, plan)
    if not okS then
      VEH.passLog(c, {phase = "skip", why = "shoulder", id = plan.id, sub = whyS},
        tostring(plan.id) .. ":shoulder", plan, sol.v, pw and pw.hw)
      VEH.passGroupRefused(plan, "shoulder")
      return false, "shoulder"
    end
  end
  -- (q124c) the near side's line must stay on the surveyed ground
  if plan.mode == "near" then
    local okN, sN = VEH.nearLineOk(sol, plan)
    if not okN then
      VEH.passLog(c, {phase = "skip", why = "near_ground", id = plan.id, sub = VEH.n2(sN)},
        tostring(plan.id) .. ":near_ground", plan, sol.v, pw and pw.hw)
      VEH.passGroupRefused(plan, "near_ground")
      return false, "near_ground"
    end
  end
  local wp, wLead, wStop = VEH.wishProf(sol.path, sol.s, sol.v, plan.ids, plan)
  -- (0.4.5 PA) the committed rounds' profile follows the car ahead of the
  -- passed ones (wLead): one that never leaves the oncoming interval
  -- (fearless/reserve tOut huge) is refused here, not given up a round later
  local iv0 = nil
  if plan.mode == "oncoming" then
    local a0, a1, ivA = VEH.passInterval(sol.path, sol.s, view)
    iv0 = {a0, a1, ivA}
    local tIn, tOut = nil, nil
    -- (only for that lead's stop: a candidate path ending before the
    -- return is the "rebuild" below, measured again on a longer one)
    local short = (view.sRetPast or 0) > 0 or num(sol.path.length) and sol.path.length < view.sRet
    if ivA and wStop and not short then tIn, tOut = VEH.RS.times(sol.path, wp, ego, ivA) end
    if tIn and tIn ~= math.huge and tOut == math.huge then
      VEH.passLog(c, {phase = "skip", why = "no_exit", id = plan.id, lead = wLead, stopS = VEH.n2(wStop),
        s1 = VEH.n2(a1), sEnd = VEH.n2(view.sEnd)}, tostring(plan.id) .. ":no_exit", plan, sol.v, pw and pw.hw)
      VEH.passGroupRefused(plan, "no_exit")
      return false, VEH.passLongNo(plan) or "no_exit"
    end
  end
  local sReal = VEH.PS.endOn(T, sol.path, wp, ego, view, style, st.t)
  -- no end only because the candidate's path ends before the pass's return
  -- (a short window's): measured again on a longer one, no shortfall kept
  -- (0.4.3 Q2: PASS_SHORT_MAX on a 310 m path padded every later probe;
  -- passView's sRetPast: the view's sRet clamps at the path's end)
  if not sReal and ((view.sRetPast or 0) > 0 or num(sol.path.length) and sol.path.length < view.sRet) then
    VEH.passLog(c, {phase = "skip", why = "rebuild", id = plan.id, sEnd = VEH.n2(view.sEnd),
      len = VEH.n2(sol.path.length)}, tostring(plan.id) .. ":path", plan, sol.v, pw and pw.hw)
    return false, VEH.passLongNo(plan) or "rebuild"
  end
  if not sReal or sReal > view.sEnd - (plan.spare or 0) + VEH.PASS_SHORT_TOL then
    local prev = st.passShort and st.passShort.id == plan.id and st.passShort.d or 0
    local short = min(VEH.PASS_SHORT_MAX, prev + (sReal and sReal - view.sEnd + (plan.spare or 0) + VEH.PASS_SHORT_TOL
      or VEH.PASS_SHORT_MAX))
    st.passShort = {id = plan.id, d = short}
    VEH.passLog(c, {phase = "skip", why = "rebuild", id = plan.id, sEnd = VEH.n2(view.sEnd), sReal = VEH.n2(sReal),
      short = VEH.n2(short)}, tostring(plan.id) .. ":short", plan, sol.v, pw and pw.hw)
    return false, "rebuild"
  end
  local skip = VEH.passIds(plan)
  local R, why, car = nil, nil, nil
  -- merged into the reservation under way (VEH.resHeld): accepted over the
  -- union of both intervals on the new line, the held one's cars skipped too
  local held = VEH.resHeld(sol.list)
  local s0, s1, iv, own = nil, nil, nil, nil
  if iv0 then
    s0, s1, iv = iv0[1], iv0[2], iv0[3]
    own = s0
  end
  if held then
    s0, s1, iv = VEH.resUnion(iv, sol.path, sol.s, held)
    for id in pairs(held.skip or {}) do skip[id] = true end
  end
  if s0 then
    -- (0.4.5 PD: a gap pass's front car and the cars moving ahead of it in
    -- the lane, the platoon beyond the gap, are checked on wp alone, which
    -- follows the front car; the candidate's profile has no stop for them,
    -- the cars beside its line. Review, Major: only those whose body stays
    -- in the return lane, fearless/pass inLane; one reaching the pass
    -- line's band beside it stays checked)
    local skipA = skip
    local gf = plan.gap and T.tracks[plan.gap.front]
    if gf and num(gf.x) and num(gf.y) then
      skipA = {}
      for k2, v2 in pairs(skip) do skipA[k2] = v2 end
      local sF = P.project(sol.path, gf.x, gf.y, nil, gf.z).s
      for tid, tr in pairs(T.tracks) do
        if tid == plan.gap.front or tr.class == "lead" and num(tr.x) and num(tr.y) and num(tr.speed)
          and tr.speed >= VEH.TR.STILL_V and P.project(sol.path, tr.x, tr.y, nil, tr.z).s >= sF
          and VEH.PS.inLane(plan, sol.path, tr, st.t) then
          skipA[tid] = true
        end
      end
    end
    local ok, rwhy, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, T, sol.path, sol.prof, ego, iv, style, st.t, {skip = skipA})
    if ok then ok, rwhy, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, T, sol.path, wp, ego, iv, style, st.t, {skip = skip}) end
    -- from the divider's crossing: passStep checks again until then
    local needA, needB = VEH.RS.sightNeed(iv, ego, sol.prof, style, {commit = true}),
      VEH.RS.sightNeed(iv, ego, wp, style, {commit = true})
    local need = max(needA, needB)
    -- (the need's parts of the profile that sets it, for the log: 0.4.7 pass-047 2)
    local np = VEH.RS.needInfo(iv, ego, needA >= needB and sol.prof or wp, {commit = true})
    local needSpawn = max(VEH.RS.sightNeedSpawn(iv, ego, sol.prof, style, {commit = true}),
      VEH.RS.sightNeedSpawn(iv, ego, wp, style, {commit = true}))
    -- (the bold sight's hard minimum: the faster of both profiles, 0.4.5 PC 3)
    local mA0, dv = VEH.RS.boldNeed(iv, ego, sol.prof, style, {stopA = stopCap()})
    local mB0 = VEH.RS.boldNeed(iv, ego, wp, style, {stopA = stopCap()})
    local boldMin = mA0 and mB0 and max(mA0, mB0)
    local bold = VEH.passBold(need, skip, boldMin, dv, VEH.RS.SIGHT_HYST, plan)
    R = {id = st.passObs and st.passObs.id or cons.id, s0 = s0, s1 = s1, sight = st.sightDist, need = need,
      needSpawn = needSpawn, np = np, skip = skip, pass = true, path = sol.path, bold = bold, boldMin = boldMin}
    -- closing on the lead with the divider near: the car would be out before
    -- a lead's speeding up shows (passStep's abort "rebuild"); the retry
    -- comes nearer the lead, with the divider further ahead or following
    local vO = max(sol.v or 0, 0)
    -- (the pass's own divider: a merged one's union may begin behind the car)
    R.div = own and own - (sol.s + d.front) or nil
    local divT = num(style.passDividerT) and style.passDividerT or VEH.PASS_DIVIDER_T
    local early = R.div ~= nil and vO > (plan.vL or 0) + VEH.PASS_DIVIDER_DV and R.div < vO * divT
    -- (the bold style, passDividerT: the body already over the divider at
    -- the car on the line it drives and on the candidate, which leaves it
    -- without a jump: no wait for a divider already behind it; VEH.passOut)
    if early and R.div <= 0 and num(style.passDividerT) and VEH.passOut(sol, d) then early = false end
    -- (after RS.check of every tracked car: the trust branch's condition, 0.4.3 5f)
    R.by = ok and VEH.passSightStart(R.sight, need, needSpawn, bold, VEH.passSightScale(plan), dv,
      VEH.passPlainFirst(plan)) or nil
    -- (no car: the profile never leaves the interval, fearless/reserve tOut huge)
    -- ("stopped": the car RS.check met stands or creeps, reserve stopped; 0.4.7 pass-047)
    why = not ok and (id == nil and "no_exit" or rwhy == "stopped" and "stopped" or "oncoming")
      or not VEH.picOk() and "picture" or not R.by and "sight"
      or early and "divider"
      -- Keep the 6e clean-gap preference when a tracked oncoming car is ahead.
      or R.by == "bold" and plan.oncAny and VEH.passCleanAlt(plan) and "gap_first" or nil
    car = id
  end
  local okA, mA, okB, mB, rejA, tmA
  if not why then
    local _, id
    okA, _, id, mA, rejA, tmA = VEH.PS.validate(T, sol.path, wp, ego, style, st.t, {plan = view, sRet = view.sRet})
    if not okA then why, car = "validate", id end
  end
  if not why then
    okB, mB = VEH.PS.backTrack(T, sol.path, ego, view, style, st.t, {stopA = stopCap()})
    -- no way back: only with a wide margin of (a)
    if not okB and not (mA >= (style.passMargin or 30)) then why = "validate" end
  end
  if why then
    local f = {phase = "skip", why = why, id = plan.id, car = car, sight = R and VEH.n2(R.sight),
      need = R and VEH.n2(R.need), needSpawn = R and VEH.n2(R.needSpawn), np = R and VEH.RS.needLog(R.np),
      div = R and VEH.n2(R.div), back = okB,
      -- (validate's meeting time and grown lateral margin, fearless/pass rej: 0.4.7 pass-047 5)
      vt = rejA and VEH.n2(rejA.t), vlat = rejA and VEH.n2(rejA.lat),
      -- (validate's time to the oncoming car's meeting after the return, 0.4.7 int-047)
      tm = num(tmA) and tmA < math.huge and VEH.n2(tmA) or nil}
    if why == "sight" then
      VEH.sightBlk(f)
      if R then VEH.boldWhyLog(f, R.sight, R.needSpawn, R.bold, VEH.passSightScale(plan)) end
    end
    VEH.passLog(c, f, tostring(plan.id) .. ":" .. why, plan, sol.v, pw and pw.hw,
      {boldMin = R and R.boldMin, marginA = mA, marginB = mB})
    VEH.passGroupRefused(plan, why, car)
    -- (q106) refused on the long line: the next decision comes soon, on the usual one (VEH.passLong)
    return false, why ~= "oncoming" and why ~= "picture" and VEH.passLongNo(plan) or why
  end
  st.resPend = R
  st.passPend = {id = st.passObs and st.passObs.id or cons.id, plan = plan, sight = R and R.sight,
    need = R and R.need, needSpawn = R and R.needSpawn, np = R and R.np, by = R and R.by, bold = R and R.bold,
    div = R and R.div, v = sol.v, hw = pw and pw.hw, boldMin = R and R.boldMin, tm = tmA,
    marginA = mA, marginB = mB, okB = okB == true}
  return true
end

-- (0.4.8 fix K R1) The probe pads of lead id are one decision's: cleared when a pass
-- of it starts or ends (before: kept for the lead's life, a later start carried ~45 m of stale pad). The car's
-- running decision age (st.passAgeEst) is no lead's and stays.
function VEH.passPadClear(id)
  if st.passShort and st.passShort.id == id then st.passShort = nil end
  if st.passShortYoung and st.passShortYoung.id == id then st.passShortYoung = nil end
  if st.passAge and st.passAge.id == id then st.passAge = nil end
end

-- The commitment of an overtake (VEH.committed): st.pass, its log.
function VEH.passCommitted(c, rec)
  local pp = st.passPend
  st.passPend = nil
  if not (pp and pp.id == rec.id and VEH.PS.trackOf(rec.id) ~= nil) then return end
  local plan = pp.plan
  st.passObs, st.passPlan, st.passPrep, st.passKey, st.passSince, st.passWant = nil, nil, nil, nil, nil, nil
  st.nearWin = nil
  st.pass = {id = rec.id, plan = plan, t0 = st.t, crossed = false, back = pp.okB}
  VEH.passPadClear(plan.id)
  st.profDirty = true -- (the passed cars' slow cap off: rebuildProfile)
  VEH.readyOff()
  VEH.passLog(c, VEH.boldLog(VEH.nearTag(plan, {phase = "start", id = plan.id, ids = #plan.ids, mode = plan.mode,
    dPass = VEH.n2(plan.dPass),
    tPass = VEH.n2(plan.tPass), sight = VEH.n2(pp.sight), need = VEH.n2(pp.need), needSpawn = VEH.n2(pp.needSpawn),
    np = VEH.RS.needLog(pp.np), sight_by = pp.by, div = VEH.n2(pp.div), pmK = plan.pmK, spare = plan.spare,
    vAcc = VEH.n2(pp.v), marginA = VEH.n2(pp.marginA),
    marginB = VEH.n2(pp.marginB), back = pp.okB, s = VEH.n2(plan.s), sIn = VEH.n2(plan.sIn), sEnd = VEH.n2(plan.sEnd),
    sRet = VEH.n2(plan.sRet), sLead = VEH.n2(plan.cars[1].s), vL = VEH.n2(plan.vL), age = VEH.n2(st.t - plan.t),
    gap = plan.gap and {front = plan.gap.front, dFront = VEH.n2(plan.gap.dFront), dRear = VEH.n2(plan.gap.dRear),
      cars = plan.gap.cars, platoon = plan.gap.platoon} or nil}),
    pp.by, pp.needSpawn, pp.bold, VEH.passSightScale(plan)), nil, plan, pp.v, pp.hw, pp)
end

-- A passed car on the driving path now: {s (centre), v, hl, d (from the route)} or nil.
function VEH.passCar(id)
  local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[id]
  if not (tr and num(tr.x) and num(tr.y)) then return nil end
  local q = P.project(st.path, tr.x, tr.y, nil, tr.z)
  local sp = num(tr.speed) and tr.speed or 0
  local age = num(tr.t) and max(0, st.t - tr.t) or 0
  -- behind the path's start (a passed car behind the window): along its tangent
  local p1 = st.path.pts[1]
  local s = q.s
  local d = q.lat + devAt(st.path, q)
  if q.i == 1 and s <= p1.s + 1e-6 then
    s = p1.s + (tr.x - p1.x) * q.tx + (tr.y - p1.y) * q.ty
    -- (0.4.8 fix D, C1) its offset there from the route's centre (fearless/traffic tr.d, the same reference):
    -- the window's first point's lat and dev read a follower 55 m behind it in the start lane at -1.35 for 1.75
    if num(tr.d) then d = tr.d end
  end
  return {s = s + sp * age, v = sp, hl = (num(tr.len) and tr.len or 4.5) / 2, d = d,
    hw = (num(tr.wid) and tr.wid > 0 and tr.wid or VEH.TR.DEFAULT_WID) / 2}
end

-- (q131 B3) The started decision's least body gap (m) to a passed car while the bodies overlap along the road:
-- the own rear axle's lateral dCar against the car's, less both half widths. Per frame, one comparison.
function VEH.passBeside(dec, pr, dCar, cr)
  local d = st.dims
  if pr.s + d.front <= cr.s - cr.hl or pr.s - d.rear >= cr.s + cr.hl then return end
  local g = abs(dCar - cr.d) - d.halfWidth - (cr.hw or VEH.TR.DEFAULT_WID / 2)
  if dec.gapSMin == nil or g < dec.gapSMin then dec.gapSMin = g end
end

-- A frame without a new observation: a pass not yet over the divider ends
-- once the traffic picture is invalid or stale (VEH.picOk: a failed or
-- missing getObjects returns no observation, so passStep's check before the
-- divider would not run; re-review of 5e/5f #2).
-- Before the divider is read from the car's own position now (VEH.passOver,
-- pr: the rear axle on the driving path), not the last observation's
-- ps.crossed: a car already over it (e.g. at the commitment) goes on under
-- the pass's own rules, its crossing taken now (re-review 3 of 5e/5f).
function VEH.passPicture(c, k, pr)
  local ps = st.pass
  if not (ps and not ps.crossed and not VEH.picOk()) then return end
  if pr and st.dims and VEH.passOver(ps, pr) then
    ps.crossed, ps.tCross = true, st.t
    return
  end
  VEH.passEnd(c, k, "abort", "picture", {v = VEH.n2(max(k.u or 0, 0))})
end

-- (0.4.6 L review) The committed pass's ground before the divider, every
-- frame (pr: the rear axle on the driving path; view optional): its line
-- taken on a moved ground probe (fearless/evader rec.bgWait) crosses the
-- divider only once its own background probe accepted it. A refusal gives
-- the pass up ("ground"), as does a verdict still out with the front
-- PASS_GROUND_T from the divider or over it ("ground_late"; the retry's
-- first decision probes again, evader abort). Returns passEnd's result, nil
-- when the pass goes on.
function VEH.passGround(c, k, pr, view)
  local ps, er = st.pass, st.ev and st.ev.rec
  if not (ps and not ps.crossed and er and pr and st.dims) then return nil end
  local v = max(k.u or 0, 0)
  if er.groundBad then return VEH.passEnd(c, k, "abort", "ground", {v = VEH.n2(v)}) end
  if not er.bgWait then return nil end
  view = view or VEH.passView(ps.plan, st.path)
  local a0 = VEH.passInterval(st.path, pr.s, view)
  local dd = a0 and a0 - (pr.s + st.dims.front) or 0
  local A = EVR.DIV_ACC
  local tD = dd > 0 and (math.sqrt(v * v + 2 * A * dd) - v) / A or 0
  if tD > VEH.PASS_GROUND_T and not VEH.passOver(ps, pr, view) then return nil end
  return VEH.passEnd(c, k, "abort", "ground_late", {v = VEH.n2(v), tDiv = VEH.n2(tD)})
end

-- Whether committed pass ps's body is over the divider with the rear axle at
-- pr on the driving path (passStep's crossing): an oncoming-lane pass once
-- the front reaches the reservation's interval from the car to the plan's
-- way in (none left: over), another once the body leaves the lead's lane.
-- view: VEH.passView(ps.plan, st.path) when at hand.
function VEH.passOver(ps, pr, view)
  local plan, d = ps.plan, st.dims
  if plan.mode == "oncoming" then
    view = view or VEH.passView(plan, st.path)
    local s0 = VEH.RS.interval(st.path, {halfWidth = d.halfWidth}, {rhd = st.rhd == true, from = pr.s,
      at = view.sIn})
    return not s0 or pr.s + d.front >= s0
  end
  local dCar = pr.lat + devAt(st.path, pr)
  return abs(dCar - plan.dLead) + d.halfWidth >= plan.laneHalf
end

-- Ends the committed pass early (phase "abort" or "back"): the evader's
-- record given up (retried), the reservation released (VEH.resKeep), the
-- window without the constraints drives and the car follows again. Returns
-- true (the driving path changed) when the window was rebuilt.
-- (0.4.7 pass-047 6b, Codex C1) The return into the current gap: the own
-- car out past the divider, already ahead of a passed car (the way back
-- behind it refused "alongside", (a) out of reach). The queue's cars (the
-- passed ones and the gap's front car) on the driving path now: none
-- alongside the own body, one behind it and one ahead at least (else no gap:
-- "behind" | "clear", the pass's own choices decide; none ahead and an oncoming car the cause: the rear alone,
-- q164d); the nearest one behind
-- and ahead braking at their seen rate (fearless/guard LEAD_BRAKE_A) to a
-- stop, the own car from v braking after the reaction (none while the
-- guard brakes it) at max(fearless/pass GAP_BRAKE, stopCap) (0.4.8 fix K
-- G1b) to the one ahead's last speed. ok when over PASS_GAPNOW_T the
-- own rear stays passGap ahead of the one behind from PASS_GAPNOW_MERGE_T
-- on (before it: sideGap, and not slower than it while under passGap) and
-- the own front min(minGap, passGap / 2) (G1b) behind the one ahead. -> ok,
-- info {why ("alongside" | "behind" | "clear" | "rear" | "front" | "fits"), id,
-- back, front, dRear, dFront (the least ones, m)}
function VEH.passGapNowT(plan, pr, v, style, d, noReact, onc)
  local tracks = st.traffic and st.traffic.tracks or {}
  local ids = {}
  for _, id in ipairs(plan.ids or {}) do ids[#ids + 1] = id end
  if plan.gap and plan.gap.front then ids[#ids + 1] = plan.gap.front end
  local f0, r0 = pr.s + d.front, pr.s - d.rear
  local back, ahead = nil, nil
  for _, id in ipairs(ids) do
    local cr = VEH.passCar(id)
    if cr then
      local tr = tracks[id]
      local a = tr and num(tr.accel) and max(0, -tr.accel) or 0
      cr.id, cr.a, cr.v = id, a >= VEH.GD.LEAD_BRAKE_A and a or 0, max(0, cr.v)
      if cr.s + cr.hl <= r0 then
        if not back or cr.s > back.s then back = cr end
      elseif cr.s - cr.hl >= f0 then
        if not ahead or cr.s < ahead.s then ahead = cr end
      else
        return false, {why = "alongside", id = id}
      end
    end
  end
  if not back then return false, {why = "behind"} end
  -- (q164d, G1b s802 92) ahead of every queue car: no slot's front car to judge. The pass's own end decides
  -- ("clear") unless an oncoming car refused the way on (onc): then the return into the start lane is judged on
  -- the rear alone, the own car not braking (vT = v below). With the oncoming car respawned out there the way on
  -- (the planned return far ahead) stayed refused after the last passed car was behind, nothing took the car back
  -- and the guard braked it to a stop in the oncoming lane (head-on at 16.9 s, 801 and 802 both 8-36 m behind).
  -- Not for any other refusal (a passed car speeding up, a thin margin): that pass goes on to its own end.
  if not ahead and not onc then return false, {why = "clear", back = back.id} end
  local function travel(cr, t)
    if cr.a > 0 then
      local tS = cr.v / cr.a
      if t >= tS then return cr.v * cr.v / (2 * cr.a) end
      return cr.v * t - cr.a * t * t / 2
    end
    return cr.v * t
  end
  local vT = not ahead and v or ahead.a > 0 and 0 or min(v, ahead.v)
  -- (0.4.8 fix K G1b) the own braking into the slot: the car's real hard
  -- braking (stopCap, the guard's stop), not the gentle GAP_BRAKE, and no
  -- reaction while the guard already brakes the car (st.vehBrake). The
  -- return is checked only when neither way is left (choice none), and the
  -- alternative is the guard's stop at that same rate out in the oncoming
  -- lane (head-on, the worst outcome); at ~37 m/s with the slot's front car
  -- 30-43 m ahead (closing ~18 m/s) GAP_BRAKE and the reaction refused the
  -- slot on the front every frame while the guard braked the car out there.
  -- The closest front gap needed is the slot's done gap (passGap / 2, as
  -- passStep's "done"), at most minGap: it comes at about equal speeds after
  -- that braking, in the own lane, and the following then drops back from
  -- the car (VEH.gapEaseOn); a misjudged metre there is a nudge at a small
  -- speed difference, the stop out there a head-on.
  local braking = st.vehBrake ~= nil and st.vehBrake.action == "brake"
  local tR = (braking or noReact) and 0 or VEH.GD.REACT + (style.obsDelay or 0)
  -- (0.4.8 Codex fix 1) the car's real capability as the ceiling: a
  -- stopCap under GAP_BRAKE (low grip, hot brakes) is all the car has (over
  -- it, stopCap as G1b); the following after the return brakes into the slot at this same rate
  -- (info.aO -> VEH.gapEaseOn -> VEH.gapLead's slot.a)
  local cap = stopCap()
  local aO = num(cap) and cap > 0 and cap or VEH.PS.GAP_BRAKE
  local passGap = style.passGap or 5
  local minGap = min(style.minGap or 4, passGap / 2)
  -- (0.4.8 fix K G1, the customer's 15:56:48) the rear need timed to the
  -- merge: the own body is still out in the oncoming lane until about
  -- PASS_GAPNOW_MERGE_T, so the passed car behind it needs only no overlap
  -- (sideGap) and a gap that does not shrink (the own car not slower) until
  -- then, passGap (the bold choice) from the merge on. Before, max(passGap,
  -- vRear REAR_T) 9.5 m from t = 0 refused the slot at a 0.8-4 m gap
  -- growing ~10 m/s; noneWay "stop" then braked the car to a stop in the
  -- oncoming lane (head-on, the worst outcome).
  local rearNeed, rearMin = passGap, style.sideGap or 0.5
  local info = {back = back.id, front = ahead and ahead.id or nil, dRear = math.huge, dFront = math.huge, aO = aO}
  local xo, vo, t = 0, v, 0
  while t <= VEH.PASS_GAPNOW_T + 1e-9 do
    local dRear = (r0 + xo) - (back.s + back.hl + travel(back, t))
    info.dRear = min(info.dRear, dRear)
    local rearOk = dRear >= rearNeed
    if not rearOk and t < VEH.PASS_GAPNOW_MERGE_T - 1e-9 then
      local vB = back.a > 0 and max(0, back.v - back.a * t) or back.v
      rearOk = dRear >= rearMin and vo >= vB
    end
    if not rearOk then
      info.why, info.id, info.dRear = "rear", back.id, VEH.n2(info.dRear)
      return false, info
    end
    if ahead then
      local dFront = (ahead.s - ahead.hl + travel(ahead, t)) - (f0 + xo)
      info.dFront = min(info.dFront, dFront)
      if dFront < minGap then
        info.why, info.id, info.dRear, info.dFront = "front", ahead.id, VEH.n2(info.dRear), VEH.n2(info.dFront)
        return false, info
      end
    end
    local dt = VEH.PASS_GAPNOW_DT
    local vN = t + dt <= tR and vo or max(vT, vo - aO * dt)
    if vN > vo then vN = vo end
    xo, vo, t = xo + (vo + vN) / 2 * dt, vN, t + dt
  end
  info.why = "fits"
  info.dRear, info.dFront = VEH.n2(info.dRear), ahead and VEH.n2(info.dFront) or nil
  return true, info
end

-- (q141, 0.4.29 log 20261213_012516 ge_t 974.9) The slot refused on its front only, while the car does not brake
-- yet: the reaction (REACT + obsDelay) is the perception of a car not known before, not the pass's own decision
-- to return into a slot whose front car it has followed for seconds. This is the last resort (the way on and the
-- way back both refused, the guard's stop out in the oncoming lane the alternative), so it is judged again with
-- the braking starting at once: the 0.5 s of full throttle at ~15 m/s closing was ~8 m of the slot (the car
-- went alongside the front car, the slot gone, and stopped in the oncoming lane: head-on). info.now: the
-- return holds only with the braking from this frame (VEH.gapEaseOn brakes into the slot at info.aO).
function VEH.passGapNow(plan, pr, v, style, d, onc)
  local ok, info = VEH.passGapNowT(plan, pr, v, style, d, false, onc)
  if ok or not info or info.why ~= "front" or VEH.PASS_GAPNOW_NOW == false then return ok, info end
  local ok2, info2 = VEH.passGapNowT(plan, pr, v, style, d, true, onc)
  if ok2 then
    info2.now = true
    return true, info2
  end
  return ok, info
end

-- (0.4.8 fix A F3, the customer's 23:15: d4 A3.3) the standing escape: a
-- pass after the divider standing (k.u < PARK_SPEED) PASS_STAND_T with a
-- corner over the divider ends "back" / "stand" (the lane line takes the car
-- back; the evader's back-off runs again once st.pass is gone) when the start
-- lane is free: no car on it by its body (its d within max(laneHalf, its
-- half-width + the own + sideGap) of the passed car's lane, as fearless/pass
-- backWay) alongside the own body, ahead of the own front within
-- PASS_STAND_RAMP + minGap, or behind the own rear within BO.REAR_FAR faster
-- than BO.REAR_V. Before, nothing ended such a pass: the way back at v 0
-- never moved, the guard waited for the cars facing the own car, they waited
-- for it (41 s, until the customer took over). -> free, info {why
-- ("alongside" | "ahead" | "behind" | "free"), id, gap (m)}
-- (0.4.8 fix E, Codex's re-review) the followers (cars behind the own rear
-- faster than BO.REAR_V) judged against the own car's real return: it
-- settles behind the start lane's nearest car ahead past the ramp (its speed
-- and gap: VEH.passStandRearOk's lead), the follower braking at most
-- VEH.passStandFollowA(stood) (stood: s standing in the escape). info adds
-- the binding follower's prediction: fid, fgap, fv, aF (m/s^2), vL (the
-- follow speed, nil: none ahead), margin (m, the least predicted gap), vMin
-- (the follower's predicted lowest speed).
VEH.PASS_STAND_T = 1 -- s
VEH.PASS_STAND_CRAWL_MIN = 1 -- m/s (0.4.8 fix G2: the crawl's cap floor, VEH.passStandRecheck)
VEH.PASS_STAND_RAMP = 15 -- m
VEH.PASS_STAND_AWAY_DV = 2 -- m/s
function VEH.passStandFree(plan, pr, style, d, stood, go)
  local tracks = st.traffic and st.traffic.tracks or {}
  local f0, r0 = pr.s + d.front, pr.s - d.rear
  local reach = VEH.PASS_STAND_RAMP + (style.minGap or 4)
  local crawl = VEH.PS and VEH.PS.BACK_CRAWL or 4
  local lead, fol = nil, {}
  for id, tr in pairs(tracks) do
    local cr = VEH.passCar(id)
    local hw = num(tr.wid) and tr.wid / 2 or 0.95
    if cr and num(cr.d) and num(plan.dLead)
      and abs(cr.d - plan.dLead) < max(plan.laneHalf or 1.75, hw + d.halfWidth + (style.sideGap or 0)) then
      local ahead, behind = cr.s - cr.hl - f0, r0 - (cr.s + cr.hl)
      if ahead < 0 and behind < 0 then return false, {why = "alongside", id = id} end
      -- (0.4.8 fix E: a car on the ramp moving away faster than the crawl is the lead the own car follows, no
      -- blocker: a stream of fast followers otherwise leaves no gap behind the last one gone)
      local away = (cr.v or 0) >= crawl + VEH.PASS_STAND_AWAY_DV and ahead >= (style.minGap or 4)
      if ahead >= 0 and ahead < reach and not away then
        return false, {why = "ahead", id = id, gap = VEH.n2(ahead)}
      end
      if ahead >= 0 and (not lead or ahead < lead.gap) then lead = {gap = ahead, v = max(0, cr.v or 0)} end
      if behind >= 0 and (cr.v or 0) > VEH.BO.REAR_V then
        -- (0.4.8 fix H2, Codex: the track's age, s on the traffic clock: a follower tracked after the go has
        -- not been reacting since the go)
        local clk = st.traffic and st.traffic.clock
        fol[#fol + 1] = {id = id, gap = behind, v = cr.v, a = num(tr.accel) and tr.accel or 0,
          age = num(clk) and num(tr.first) and max(0, clk - tr.first) or nil}
      end
    end
  end
  local aF = VEH.passStandFollowA(stood)
  local info = {why = "free", aF = VEH.n2(aF), vL = lead and VEH.n2(lead.v)}
  for _, f in ipairs(fol) do
    local ok, m, vMin = VEH.passStandRearOk(f.gap, f.v, style, {aF = aF, lead = lead, accel = f.a, go = go,
      age = f.age})
    if not ok or not info.margin or m < info.margin then
      info.fid, info.fgap, info.fv, info.margin, info.vMin = f.id, VEH.n2(f.gap), VEH.n2(f.v), VEH.n2(m),
        VEH.n2(vMin)
    end
    if not ok then
      info.why, info.id, info.gap = "behind", f.id, VEH.n2(f.gap)
      return false, info
    end
  end
  return true, info
end

-- (0.4.8 fix E, the customer: never stopped head-on in the oncoming lane)
-- The follower's braking the escape may ask: PASS_STAND_FOLLOW_A for the
-- first STAND_BOLD_T s standing, then rising linearly to STAND_BOLD_A
-- (traffic's hard but sure braking) at STAND_BOLD_T2.
VEH.STAND_BOLD_T = 3 -- s
VEH.STAND_BOLD_T2 = 8 -- s
VEH.STAND_BOLD_A = 8 -- m/s^2 (0.4.8 fix H: the game's AI traffic brakes readily; was 7)
function VEH.passStandFollowA(stood)
  local a0 = VEH.PASS_STAND_FOLLOW_A
  if not num(stood) or stood <= VEH.STAND_BOLD_T then return a0 end
  local f = min(1, (stood - VEH.STAND_BOLD_T) / (VEH.STAND_BOLD_T2 - VEH.STAND_BOLD_T))
  return a0 + (VEH.STAND_BOLD_A - a0) * f
end

-- (0.4.8 fix D, C1, Codex) Whether a car gap m behind the own rear on the start lane at vF stays at least minGap
-- behind the own merge from a stand: the own car crawls back over the ramp (PASS_STAND_RAMP at fearless/pass
-- BACK_CRAWL), then accelerates at the profile's acceleration (VEH.passAccel over the grip's); the follower keeps
-- vF for PASS_STAND_REACT, then brakes at most PASS_STAND_FOLLOW_A down to the own speed. A fixed 80 m let a car
-- 95 m behind at 39 m/s into the own rear (the guard ignores hits from behind).
-- (0.4.8 fix E, Codex) o = {aF (the follower's braking, default PASS_STAND_FOLLOW_A), lead = {gap (m ahead of
-- the own front), v} (the start lane's car the own car returns behind: the own speed capped so that it can
-- still slow at PASS_STAND_LEAD_B to the lead's speed at the follow gap max(minGap, v headway), not free
-- acceleration), accel (the follower's measured rate over the reaction, clamped to +-PASS_STAND_FOL_ACC)}; the
-- follower brakes down to the own speed and on with it while the own car slows to the lead's; go = {since (s since
-- the own car went), u (its speed now), ramp (m of the ramp driven)}: the recheck under way (VEH.passStandRecheck),
-- the reaction's time already gone; age (s, 0.4.8 fix H2: the follower track's age, capping the reaction gone:
-- a follower first seen after the go). -> ok, margin (m, the least gap), vMin (the follower's lowest speed)
VEH.PASS_STAND_FOLLOW_A = 3 -- m/s^2
VEH.PASS_STAND_REACT = 0.5 -- s (0.4.8 fix H: the game's AI traffic reacts quickly; was 1)
VEH.PASS_STAND_DT = 0.05 -- s
VEH.PASS_STAND_TMAX = 30 -- s
VEH.PASS_STAND_LEAD_B = 3 -- m/s^2
VEH.PASS_STAND_FOL_ACC = 3 -- m/s^2
function VEH.passStandRearOk(gap, vF, style, o)
  o = o or {}
  local minGap = (style and style.minGap) or 4
  local crawl = VEH.PS and VEH.PS.BACK_CRAWL or 4
  local aF = max(VEH.PASS_STAND_LEAD_B, num(o.aF) and o.aF or VEH.PASS_STAND_FOLLOW_A)
  local L = o.lead
  local fg = L and max(minGap, L.v * ((style and style.headway) or 0.5)) or 0
  local aR = num(o.accel) and max(-VEH.PASS_STAND_FOL_ACC, min(VEH.PASS_STAND_FOL_ACC, o.accel)) or 0
  local g = st.profG
  local go = o.go
  local react = go and max(0, VEH.PASS_STAND_REACT - min(go.since, num(o.age) and o.age or go.since))
    or VEH.PASS_STAND_REACT
  local ramp = VEH.PASS_STAND_RAMP - (go and go.ramp or 0)
  local u, sO, sF, vf, t, dt = go and go.u or 0, 0, -gap, vF, 0, VEH.PASS_STAND_DT
  local margin, vMin = gap, vF
  while t < VEH.PASS_STAND_TMAX do
    local aG = g and dirLimit(g, "accel", u) or 2
    local a = VEH.passAccel and VEH.passAccel(u, aG) or aG
    if not num(a) or a <= 0 then a = 1 end
    local cap = sO < ramp and max(crawl, go and go.u or 0) or V_MAX
    if L then cap = min(cap, L.v + math.sqrt(2 * VEH.PASS_STAND_LEAD_B * max(0, L.gap + L.v * t - sO - fg))) end
    u = min(cap, u + a * dt)
    sO = sO + u * dt
    if t < react then vf = max(0, vf + aR * dt)
    elseif vf > u then vf = max(u, vf - aF * dt) end
    sF = sF + vf * dt
    t = t + dt
    margin, vMin = min(margin, sO - sF), min(vMin, vf)
    -- (settled: the follower no faster than the own car; the own car slows to a lead at most PASS_STAND_LEAD_B,
    -- no harder than aF, so the follower then keeps the gap; run on past a short one for the least margin)
    if vf <= u and t >= react then break end
  end
  return margin >= minGap, margin, vMin
end

-- (0.4.8 fix G2) The distance (m) along the path from pr until the own
-- body's nearer side at its front reaches the divider (the path's offset
-- there, dev, and the car's off it, less the half-width towards the own
-- lane: the car tracks the path), or nil when the path does not cross it
-- within its samples.
function VEH.standDivRoom(pr)
  local d, path = st.dims, st.path
  if not (d and path and path.pts and pr and num(pr.s)) then return nil end
  local rhd = st.rhd == true
  for i = max(1, pr.i or 1), #path.pts do
    local p = path.pts[i]
    if num(p.s) and p.s >= pr.s + d.front then
      local div = 0
      if p.narrow then
        div = rhd and LN.LANE_NARROW_CROSS or -LN.LANE_NARROW_CROSS
      elseif num(p.hw) and p.hw > 0 then
        div = LN.divider(p.lf, p.lb, min(p.hw, LN.hwMax(p)), rhd) or 0
      end
      local o = (num(p.dev) and p.dev or 0) + (num(pr.lat) and pr.lat or 0) + (rhd and -d.halfWidth or d.halfWidth)
      if (rhd and o <= div) or (not rhd and o >= div) then return max(0, p.s - d.front - pr.s) end
    end
  end
  return nil
end

-- (0.4.8 N5b) The room of the standing escape's crawl along the arc the car
-- drives (its heading's change per metre since the last round, sb.th /
-- sb.thS): the travel until a body corner reaches the divider (as
-- VEH.acrossDiv), or nil (no turn measured yet, none within ARC_MAX). The
-- path's room (VEH.standDivRoom) assumes the body follows the planned line;
-- at a crawl the steering turns in far tighter (fix H2's case: ~0.2-0.35 per
-- m against the line's, a corner over the divider after 0.45 m where the
-- path said 1.0 m), so the crawl ran faster than its hold could stop.
VEH.STAND_ARC_MAX, VEH.STAND_ARC_DS, VEH.STAND_ARC_REBASE = 3, 0.05, 2
function VEH.standArcRoom(k, sb, s)
  local d, path = st.dims, st.path
  if not (d and path and path.pts and num(k.fx) and num(k.fy) and num(s)) then return nil end
  local th = atan2(k.fy, k.fx)
  -- the reference stays until the car has moved > 2 cm (a slow crawl's tiny steps accumulate, the last turn
  -- rate is kept meanwhile); a step back or over STAND_ARC_REBASE (the route window's s re-based) restarts it
  local step = num(sb.th) and num(sb.thS) and s - sb.thS or nil
  if step and step > 0.02 and step <= VEH.STAND_ARC_REBASE then
    local dth = th - sb.th
    dth = atan2(math.sin(dth), math.cos(dth))
    sb.kap, sb.th, sb.thS = dth / step, th, s
  elseif not step or step < 0 or step > VEH.STAND_ARC_REBASE then
    sb.kap, sb.th, sb.thS = nil, th, s
  end
  local kap = sb.kap
  if not kap then return nil end
  local rhd = st.rhd == true
  local x, y, ds = k.rx, k.ry, VEH.STAND_ARC_DS
  for i = 0, VEH.STAND_ARC_MAX / ds do
    for _, q in ipairs(EV.corners(x, y, math.cos(th), math.sin(th), d.front, d.rear, d.halfWidth)) do
      local pq = P.project(path, q.x, q.y, nil, k.z)
      local p = path.pts[pq.i]
      if p then
        local div = 0
        if p.narrow then
          div = rhd and LN.LANE_NARROW_CROSS or -LN.LANE_NARROW_CROSS
        elseif num(p.hw) and p.hw > 0 then
          div = LN.divider(p.lf, p.lb, min(p.hw, LN.hwMax(p)), rhd) or 0
        end
        local o = pq.lat + devAt(path, pq)
        if (rhd and o > div) or (not rhd and o < div) then return i * ds end
      end
    end
    x, y, th = x + ds * math.cos(th), y + ds * math.sin(th), th + kap * ds
  end
  return nil
end

-- (0.4.8 fix E, Codex: recheck until the own car is back in lane) After a
-- back/stand (st.standBack = {plan, standT, t0, held}), while the own body is
-- still wholly past the divider (VEH.acrossDiv(k, true)), each observation
-- judges the start lane again (VEH.passStandFree, its stand time going on;
-- under way from the own speed and the ramp driven, the followers' reaction
-- counted from the go - re-predicting a fresh stand held it at once):
-- a car that now fails it holds the own car standing (a 0 m/s cap over the
-- path: st.passCaps, "stand_hold"; 0.4.8 fix G2: and a hard stop at the car,
-- st.standHoldS, braked at stopCap() at once - the cap alone slowed it too
-- gently, a corner crossed the divider and the follower hit, Codex), two consecutive free rounds let it go
-- ("stand_go"; 0.4.8 fix H2: was the next free round). Once a corner has reached the divider it commits (stopping
-- astride the divider is worse): st.standBack ends. -> true while it is on
-- (no new pass is planned meanwhile)
function VEH.passStandRecheck(c, k, pr)
  local sb = st.standBack
  if not VEH.acrossDiv(k, true) then
    st.standBack, st.standHoldS = nil, nil
    return false
  end
  local go = not sb.held and {since = st.t - sb.t0, u = max(0, k.u or 0), ramp = max(0, pr.s - sb.s0)} or nil
  local free, fi = VEH.passStandFree(sb.plan, pr, VEH.style(), st.dims, st.t - sb.standT, go)
  -- (0.4.8 fix H2, Codex: stand_go then stand_hold one observation on, a car gone by slowing below the moving-away
  -- threshold) a hold resumes only after two consecutive free observations (sb.free); the first keeps the hold
  local resume = free
  if not free then
    sb.free = nil
  elseif sb.held then
    sb.free = (sb.free or 0) + 1
    resume = sb.free >= 2
  end
  if free and not resume then
    st.passCaps, st.profDirty = {{pr.s - 50, pr.s + 200, 0}}, true
  elseif not free then
    st.passCaps, st.profDirty = {{pr.s - 50, pr.s + 200, 0}}, true
    -- (at the car: the profile's end, braked past it at the full stopping capability, obsHard)
    st.standHoldS = pr.s - 0.5
    if not sb.held then
      sb.held = true
      VEH.passLog(c, {phase = "stand_hold", id = sb.plan.id, why = fi.why, car = fi.id, gap = fi.gap, aF = fi.aF,
        margin = fi.margin, t = VEH.n2(st.t - sb.t0)})
    end
  else
    -- (0.4.8 fix G2) the crawl before the commit: slow enough to stop at stopCap() before a corner reaches the
    -- divider if the next observation (one round on) holds it; at least PASS_STAND_CRAWL_MIN
    local room, T, a = VEH.standDivRoom(pr), max(0.05, st.t - (sb.tR or st.t - 0.1)), max(stopCap(), 1)
    -- (0.4.8 N5b) the arc the car drives, when shorter
    local arc = VEH.standArcRoom(k, sb, pr.s)
    if arc and (not room or arc < room) then room = arc end
    if room then
      local vC = max(VEH.PASS_STAND_CRAWL_MIN, -a * T + sqrt(a * a * T * T + 2 * a * room))
      st.passCaps, st.profDirty = {{pr.s - 50, pr.s + 200, vC}}, true
      sb.room, sb.vC = room, vC
    end
  end
  sb.tR = st.t
  if resume and sb.held then
    -- (going again: the followers' reaction starts anew)
    sb.held, sb.t0, sb.s0, sb.free, st.standHoldS = nil, st.t, pr.s, nil, nil
    VEH.passLog(c, {phase = "stand_go", id = sb.plan.id, why = fi.why, t = VEH.n2(st.t - sb.t0)})
  end
  return true
end

function VEH.passEnd(c, k, phase, why, extra, urgent)
  local ps = st.pass
  -- (q124c) a near pass beside a passed car keeps its side line whatever the abort: only the speed changes, the body
  -- drops back (the guard brakes for the car beside it) and the return behind or ahead goes as it does
  if (phase == "abort" or phase == "back") and ps.plan.mode == "near" then
    local pr = project(k)
    local vB = VEH.nearBeside(pr)
    -- (both standing beside each other for NEAR_STAND_T s: no gap would ever open, the pass ends)
    if not (vB and vB < 0.5 and k.u < 0.5) then ps.nearStand = nil else ps.nearStand = ps.nearStand or st.t end
    if vB and not (ps.nearStand and st.t - ps.nearStand >= VEH.NEAR_STAND_T) then
      VEH.nearCap(c, k, pr, vB, why)
      return false
    end
  end
  if phase == "back" then
    local dist, ttc, id, clear = VEH.passBackMeeting(max(0, k.u))
    extra.oncGap, extra.ttc, extra.onc, extra.oncClear = VEH.n2(dist), VEH.n2(ttc), id, clear
    extra.kMilli = VEH.n2(P.pointAt(st.path, project(k).s).k * 1000)
  end
  st.passCaps, st.profDirty, st.nearWin = nil, true, nil
  -- (q106) an early return keeps the pass until the body is back in its lane (passStep: the record ended -> "done")
  if phase == "early" then ps.early = true else st.pass = nil end
  -- (0.4.8 N2b) the way back behind the lead: the late slow cap's floor (VEH.retFloor)
  st.passBack = phase == "back" and {id = ps.plan.id} or nil
  if ps.crossed then st.passOutT = st.t end -- (q156o: VEH.swerveStep waits for the return into the lane)
  VEH.passPadClear(ps.plan.id)
  local f = {phase = phase, why = why, id = ps.plan.id, t = VEH.n2(st.t - ps.t0), crossed = ps.crossed}
  VEH.nearDone(ps, f)
  for key, x in pairs(extra or {}) do f[key] = x end
  VEH.passLog(c, f)
  local io = evadeIo(c)
  EVR.abort(st.ev, {seq = st.seq}, io, why, true)
  if not st.ev.cur then io.cancel(nil) end
  -- its reservation released by the keep rule of reserveStep (VEH.resKeep,
  -- the record given up above): a "back" decided on the gap and the speed,
  -- or an abort, with a corner still over the divider holds it until the
  -- body is back in its lane, at most PASS_SETTLE_T (0.4.2 review)
  local R = st.reserve
  if R and VEH.resOwns(R, ps.id) then
    local keep = VEH.resKeep(R, k)
    if keep then
      R.kept = keep
      VEH.resLog(c, "keep", R, {why = keep, ended = why})
    else
      st.reserve = nil
      VEH.resLog(c, "release", R, {why = why})
    end
  end
  local pend = st.pending
  st.pending = nil
  local pts = pend and pend.pts or (st.win and st.win.srcPts) or nil
  local win = pts and buildWindow(pts, c)
  if win then
    st.win, st.winHint = win, nil
    st.winEnd = {win = win, t = st.t} -- anchored to the car's place (VEH.passEndWin)
    if pend then st.goalW = validGoal(pend.goalDist) end
    -- Stand and emergency gap returns also need the immediate steering path.
    -- (q165 review) an abort's way back is urgent: no curvature limit timed on the passed car
    setDrive(st.win, c, why, (phase == "back" or phase == "early") and "pass_back" or nil, ps.plan.id, nil,
      phase == "abort" or (phase == "back" and (urgent or why ~= "back")))
  end
  VEH.leadStep(c, k, project(k))
  return win ~= nil
end

-- (q93) m: a committed pass keeps its planned end while the own rear is this far ahead of the passed car there (the
-- plan's passGap is the start's). The return itself takes over a second, the gap still opening, and PS.validate
-- sweeps it against the passed car. PC logs 6.12.: an end 4-15 m late on a free road, +11-17 m/s, turned back.
VEH.PASS_END_GAP = 1
-- m, m/s: the planned end this much later behind a lead at least this fast, no oncoming car tracked (~0.3 s more
-- out). Not for a return into a gap (a later end comes closer to the gap's front car) nor a standing queue.
VEH.PASS_SPARE, VEH.PASS_SPARE_V = 10, 8
-- (q106) PC logs 7.12.: 27 of the 38 passes given up on a free road had a lead that sped up (15.9 -> 21.8 m/s in
-- 2.7 s) past the planned end, the own car at full throttle. Driven on, all 27 would have been done: 9 at the planned
-- end, 25 within 35 m of it. The end is planned this much later (m) behind a lead at least this fast (m/s), and the
-- car returns as soon as it is clear (VEH.passEarly), so the longer line costs no time out there.
VEH.PASS_LONG, VEH.PASS_LONG_V = 35, 2
VEH.PASS_LONG_OK = {back = true, moved = true, speed = true}
-- The long spare for plan p (pad: its other pads, m): inside the window, and after an attempt that was refused
-- (a longer line needs more sight, ground and road) only every second one.
function VEH.passLong(p, pad, length)
  if (p.vL or 0) < VEH.PASS_LONG_V or p.sRet + pad + length > st.win.length then return false end
  local no = st.passLongOff
  if no and no.id == p.id and st.t - no.t < VEH.PASS_LONG_OFF_T then return false end
  local re = st.ev and st.ev.retries and st.ev.retries[VEH.PS.id(p.id)]
  return not re or VEH.PASS_LONG_OK[re.reason] or (re.attempt or 0) % 2 == 0
end

-- (q109) 10 names the usual line, whose spare still depends on the lead and lane.
-- (q151) fit first, then the held or lazy draw (VEH.passFlexDraw); a row with one length carries void "no_fit", a held
-- want that no longer fits void "lost" (got falls back to the rule's); far(len): the oncoming meeting beyond the line.
function VEH.passFlexPlan(p, pad, free, id, far, freeWhy)
  local usual, long, extra = VEH.PASS_SPARE, VEH.PASS_LONG, VEH.PASS_FLEX[3]
  local fit = {usual}
  if p.long then fit[#fit + 1] = long end
  local extraFits = free and (not far or far(extra)) and VEH.passLong(p, pad, extra)
  if extraFits then fit[#fit + 1] = extra end
  local got = p.long and long or usual
  local draw = VEH.passFlexDraw(id, fit)
  local want, void = draw and draw.want, draw == nil and "no_fit" or nil
  if want then
    if want == usual or want == long and p.long or want == extra and extraFits then got = want else void = "lost" end
  end
  p.long = got ~= usual and true or nil
  p.flex = {want = want, p = draw and draw.p, fit = fit, got = got, void = void, freeWhy = freeWhy}
end
-- (q151) Whether every tracked oncoming car is still short of the own car when a line of this length (m) ends: the own
-- return ends at tOut = plan.tPass + plan.ramp / vEnd (the speed profile's pass end, bends included), the longer line
-- (pad + length) later at vEnd, and the car's front, closing at its speed, is then still beyond the own front (the end
-- of the line, own length) after PASS_ONC_FAR_T s (at least reserveTail). A track older than PASS_ONC_AGE or with an
-- unreliable speed or heading is not far, a car fully behind is skipped, one beside the own car is not far. No car
-- found, or no timing in the plan: not far.
VEH.PASS_ONC_FAR_T = 3 -- s
VEH.PASS_ONC_AGE = 0.3 -- s
-- (v: the own speed now)
function VEH.passOncFar(p, pad, length, v)
  local d, found = st.dims, false
  local vEnd = num(p.vEnd) and p.vEnd or 0
  if not (d and num(p.s) and num(p.sRet) and num(p.tPass) and num(p.ramp) and vEnd > 0) then return false end
  local front = p.s + d.front
  local limit = p.sRet + pad + length + d.front + d.rear
  local tail = max(VEH.style().reserveTail or 2, VEH.PASS_ONC_FAR_T)
  local tEnd = p.tPass + p.ramp / vEnd + (pad + length) / vEnd + tail
  for id, tr in pairs(st.traffic and st.traffic.tracks or {}) do
    if tr.class == "oncoming" then
      local c = VEH.passCar(id)
      local age = num(tr.t) and max(0, st.t - tr.t) or 0
      if not c then return false end
      -- (a car fully behind is skipped even when its track is old: it no longer meets the line)
      if c.s + c.hl >= p.s - d.rear then
        if tr.velBad or tr.vUnk or tr.dirBad or age > VEH.PASS_ONC_AGE then return false end
        found = true
        -- (passCar moves a track on by speed * age along the path: away from the own car for an oncoming one)
        local sNow = c.s - 2 * c.v * age
        if not (sNow - c.hl - c.v * tEnd > limit) then return false end
        -- (and the first version's, at the own speed now: the closing distance of the same seconds before it; the lane
        -- test of a 5 m/s car 330 m ahead met a guard brake with the timed check alone)
        local gap = sNow - c.hl - front
        if not (v and v > 0 and gap > 0 and front + gap * v / (v + c.v) > limit + tail * (v + c.v)) then return false end
      end
    end
  end
  return found
end
-- A long line refused by the acceptance: the usual one for PASS_LONG_OFF_T s (a decision's round and its quick
-- retry), the refusal's reason "pass_long" (fearless/evader QUICK_REFUSE); nil for a usual line.
VEH.PASS_LONG_OFF_T = 1.5 -- s
function VEH.passLongNo(plan)
  if not plan.long then return nil end
  st.passLongOff = {id = plan.id, t = st.t}
  return "pass_long"
end
VEH.PASS_EARLY_DV = 2 -- m/s faster than every passed car
VEH.PASS_EARLY_MAX = 20 -- s: the longest wait for the body off the oncoming side after an early return,
VEH.PASS_EARLY_SLOW = 5 -- m/s: below this
VEH.PASS_EARLY_GAP = 0.5 -- m ahead of them at the decision
VEH.PASS_EARLY_A = 1 -- m/s^2 a passed car may speed up beyond its measured acceleration until the return begins
VEH.PASS_EARLY_LEFT = 8 -- m before the planned end: later the line's own return is as good
VEH.PASS_EARLY_T = 1.5 -- s of own travel kept to a car ahead in the start lane, beside the braking to its speed
-- (q106) Whether a pass on a long line can return now (gap: the own rear ahead of the passed cars' front, m): past
-- them, passGap clear where the new line leaves the passing lane (the rebuilt window holds the driven line over its
-- anchor first, VEH.anchorReach), and the start lane free ahead and beside.
function VEH.passEarly(plan, view, pr, v, gap, style, d)
  local rec = st.ev and st.ev.rec
  if not (plan.long and gap and gap >= VEH.PASS_EARLY_GAP and pr.s - d.rear < view.sEnd - VEH.PASS_EARLY_LEFT
    and rec and #rec.list == 1 and VEH.picOk() and not st.crossStop) then return false end
  local passed = VEH.passIds(plan)
  local tH = VEH.anchorReach(v) / max(v, 1)
  for id, tr in pairs(st.traffic and st.traffic.tracks or {}) do
    local cr = VEH.passCar(id)
    if cr and passed[id] then
      local a = max(0, num(tr.accel) and tr.accel or 0) + VEH.PASS_EARLY_A
      local g = pr.s - d.rear - cr.s - cr.hl
      if v < cr.v + a * tH + VEH.PASS_EARLY_DV or g + (v - cr.v) * tH - a * tH * tH / 2 < (style.passGap or 5) then
        return false
      end
    elseif cr and num(cr.d) and num(plan.dLead) and tr.class ~= "off" then
      local hw = num(tr.wid) and tr.wid / 2 or 0.95
      local ahead = cr.s - cr.hl - (pr.s + d.front)
      if abs(cr.d - plan.dLead) < max(plan.laneHalf or 1.75, hw + d.halfWidth + (style.sideGap or 0))
        and cr.s + cr.hl > pr.s - d.rear - (style.passGap or 5) - max(0, cr.v - v) * (tH + VEH.PASS_EARLY_T) then
        local vc = num(tr.cosPsi) and tr.cosPsi < 0 and -cr.v or cr.v
        local dv = max(0, v - vc)
        if ahead < v * VEH.PASS_EARLY_T + dv * dv / (2 * VEH.PS.GAP_BRAKE) then return false end
      end
    end
  end
  return true
end
VEH.PASS_EXIT_HOLD = 0.5 -- s
-- (q132b, the owner's 0.4.23 drive, GE 223) A lost pass (the planned end closed, the way back chosen) whose way back
-- is the speed match: the car brakes from the pass speed to the passed car's speed in the oncoming lane, tRet s,
-- then drives the return ramp. At motorway speed (50 -> 25 m/s) that is more time out there than the oncoming car
-- leaves, and the car ended at 4 m/s in its lane. The return behind the passed car now (fearless/pass backTrack
-- opts.preferNow, braking in the own lane under the following bound) replaces it only when a model says the way back
-- is too late. Three ways out of the oncoming lane are timed against the meeting with the oncoming car:
--   * the speed match: tMatch = its braking time tRet + its return ramp at the match speed. Its meeting time is that
--     of its own profile, not the constant-speed ttc: braking to the passed car's speed slows the closing, so the
--     oncoming car is met later than ttc says (the q51C returns at ttc 5.8 s are met at 7.8 s and clear in 6.5 s);
--   * the way on ahead of the passed car (reach its nose + passGap at the surplus speed, then the whole body over the
--     return ramp): tAhead, met at ttc (the car does not slow);
--   * the return now: tNow = the return ramp at the own speed.
-- The return now replaces the way back when the way back is late (tMatch + PREF_NOW_MARGIN_T after its meeting), the
-- way on is no better than the meeting (tAhead >= ttc: the way on ahead of the gap wins as before, X-C1) and the
-- return now is out earlier than the way back. The swap takes a return that meets the following bound at once; a
-- return under the bound (info.soft) is allowed too: with both the way back and the way on late, a tight return
-- behind the passed car beats meeting the oncoming car in its lane.
-- -> prefer, {tMatch, tMeet, tAhead, tNow, ttc}
VEH.PREF_NOW_MARGIN_T = 0.5 -- s: the way back's tail (body length over the ramp, track noise) before the meeting
function VEH.passReturnNowPrefer(plan, pr, v, style, d, ttc, dOnc, info)
  if not (num(ttc) and num(dOnc) and info and num(info.tRet) and num(info.vRet)) then return false end
  local nose, vP = nil, 0
  for _, id in ipairs(plan.ids or {}) do
    local cr = VEH.passCar(id)
    if cr and (not nose or cr.s + cr.hl > nose) then nose, vP = cr.s + cr.hl, max(0, cr.v) end
  end
  if not nose then return false end
  local tMatch = info.tRet + CN.rampReach(info.vRet) / max(info.vRet, 1)
  -- the meeting along the way back's own profile: the own front brakes from v to vRet in tRet s, then keeps vRet;
  -- the oncoming car (dOnc nose to nose now, closing at v + vO) drives at vO
  local vO = ttc > 0 and dOnc / ttc - v or 0
  local tMeet = 0
  if ttc > 0 then
    local aB = info.tRet > 0 and (v - info.vRet) / info.tRet or 0
    local metBraking = (v + info.vRet) / 2 * info.tRet + vO * info.tRet
    if aB > 1e-6 and metBraking >= dOnc then
      tMeet = ((v + vO) - math.sqrt(max(0, (v + vO) * (v + vO) - 2 * aB * dOnc))) / aB
    else
      tMeet = info.tRet + (dOnc - metBraking) / max(info.vRet + vO, 1)
    end
  end
  local dv = v - vP
  local tAhead = math.huge
  if dv > 0.5 then
    local dist = max(0, nose + (style.passGap or 5) - (pr.s - d.rear))
    tAhead = dist / dv + CN.rampReach(v) / max(v, 1)
  end
  local tNow = CN.rampReach(v) / max(v, 1)
  return tMatch + VEH.PREF_NOW_MARGIN_T > tMeet and tAhead >= ttc and tNow < tMatch,
    {tMatch = tMatch, tMeet = tMeet, tAhead = tAhead, tNow = tNow, ttc = ttc}
end
-- (q164d, G1b s802 92) Whether the way on ahead of the passed cars still beats the meeting with the oncoming car
-- although the planned profile's own return is late (fearless/pass noneWay "guard"): the own rear passGap past the
-- nose of the last passed car at the surplus speed, then the return into the start lane over PASS_GAPNOW_MERGE_T
-- (VEH.passGapNow's own timing for that return), PASS_AHEAD_MARGIN_T before the meeting ttc. Then the return right
-- after the last passed car (VEH.passGapNow, no front car) is the way out, and the guard's brake out in the
-- oncoming lane would only spoil it (41 -> 26 m/s before the car was past 802: the lane came too late, the car
-- slowed to a stop in the oncoming lane, head-on). Not with a slot's front car ahead (passGapNow judges that one).
-- (q164d) Whether an oncoming car refused the way on: the car carA that refused it, or noneId, the car noneWay's guard
-- brakes for (the early return of VEH.passGapNow must open whenever VEH.passAheadFits released that brake).
function VEH.passOncoming(T, carA, noneId)
  for _, id in ipairs({carA or false, noneId or false}) do
    local tr = id and T.tracks[id]
    if tr and tr.class == "oncoming" then return true end
  end
  return false
end
VEH.PASS_AHEAD_MARGIN_T = 0 -- s: the physical bound (the return done by the meeting); learnable
-- (q156n) The time until the way on ahead is done (see above), or nil when it does not apply: a slot's front car, no
-- passed car, no real speed surplus over the last one (with a: the car brakes at a meanwhile, nil if it never clears).
function VEH.passAheadT(plan, pr, v, d, style, a)
  if plan.gap and plan.gap.front ~= nil then return nil end
  local nose, vP = nil, 0
  for _, id in ipairs(plan.ids or {}) do
    local cr = VEH.passCar(id)
    if cr and (not nose or cr.s + cr.hl > nose) then nose, vP = cr.s + cr.hl, max(0, cr.v) end
  end
  if not nose or v - vP <= 0.5 then return nil end
  local need, vr = max(0, nose + (style.passGap or 5) - (pr.s - d.rear)), v - vP
  if num(a) and a > 0 then
    -- (q156n) the car brakes at a meanwhile: need = vr t - a t^2 / 2 (nil when the surplus runs out first)
    local disc = vr * vr - 2 * a * need
    if disc < 0 then return nil end
    return (vr - sqrt(disc)) / a + VEH.PASS_GAPNOW_MERGE_T
  end
  return need / vr + VEH.PASS_GAPNOW_MERGE_T
end
function VEH.passAheadFits(plan, pr, v, d, style, ttc)
  if not (num(ttc) and ttc > 0) then return false end
  local tAhead = VEH.passAheadT(plan, pr, v, d, style)
  return tAhead ~= nil and tAhead + VEH.PASS_AHEAD_MARGIN_T <= ttc
end
-- (q156n) The time until the way back behind the passed lead (plan.id, at its constant speed) is done: the own car
-- braking at a (stopCap) until its front is minGap behind the lead's rear (the own speed never below 0: past v / a it
-- stands and the lead drives away from it), then the return over PASS_GAPNOW_MERGE_T. nil without the lead; huge when
-- the lead stands and the own car never gets behind it.
function VEH.passBackT(plan, pr, v, d, style, a)
  local cr = plan.id ~= nil and VEH.passCar(plan.id) or nil
  if not (cr and num(a) and a > 0 and num(v)) then return nil end
  local minGap = style.minGap or 4
  local vL, v0 = max(0, cr.v), max(0, v)
  local c = (pr.s + d.front) - (cr.s - cr.hl) + minGap -- > 0: the own front is not yet minGap behind the rear
  local dv = v0 - vL
  local disc = dv * dv + 2 * a * c
  local t = 0
  if disc >= 0 then t = max(0, (dv + sqrt(disc)) / a) end
  local ts = v0 / a
  if t > ts then -- the own car stands before it gets there
    local cs = c + dv * ts - a * ts * ts / 2 -- the same c at ts, the lead's drive on from there
    if cs <= 0 then t = ts elseif vL > 0.01 then t = ts + cs / vL else return math.huge end
  end
  return t + VEH.PASS_GAPNOW_MERGE_T
end
-- (q156n) The time until the own car meets the oncoming one while it brakes at a from now: the bumper distance
-- D = ttc * (v + vo) closes at the own speed (down to a stand at v / a) plus the oncoming speed vo; after the stand only
-- the oncoming car closes it. math.huge when it never arrives (vo ~ 0 and the own car stands short of it).
function VEH.passMeetBrakeT(ttc, v, vo, a)
  if not (num(ttc) and num(v) and num(vo) and num(a) and a > 0 and ttc >= 0) then return nil end
  v, vo = max(0, v), max(0, vo)
  local D, ts = ttc * (v + vo), v / a
  if (v + vo) * ts - a * ts * ts / 2 >= D then -- met while it still rolls: the smaller root of (v+vo)t - a t^2/2 = D
    return ((v + vo) - sqrt(max(0, (v + vo) * (v + vo) - 2 * a * D))) / a
  end
  if vo < 0.01 then return math.huge end
  return (D - v * v / (2 * a)) / vo
end
-- (q156n) Whether way "a" (on ahead) is the better way out of the oncoming lane for the oncoming track trW the guard
-- would brake for: it fits before the meeting (VEH.passAheadFits), or its slack to the meeting (ttc - tA) is no
-- smaller than the guard's: the meeting time while the car brakes at a (VEH.passMeetBrakeT) less the earlier exit of
-- that braking, the way back (VEH.passBackT) or on ahead at the braking (VEH.passAheadT with a).
function VEH.passSlackFits(plan, pr, v, d, style, ttc, trW, a)
  if VEH.passAheadFits(plan, pr, v, d, style, ttc) then return true end
  -- (q156n, Codex P2) the slack is that car's own: ttc (the earliest meeting of any oncoming track) may belong to
  -- another one off the driving line, and its time with trW's speed would mix the two
  local _, ttcW = VEH.oncMeeting(trW, v)
  ttc = ttcW
  if not (num(ttc) and ttc > 0 and num(trW.speed) and num(trW.cosPsi)) then return false end
  local tA = VEH.passAheadT(plan, pr, v, d, style)
  local tMB = VEH.passMeetBrakeT(ttc, v, max(0, -trW.speed * trW.cosPsi), a)
  if not (tA and tMB) then return false end
  local tBrake = VEH.passAheadT(plan, pr, v, d, style, a) or math.huge
  -- the way back counts only while the braking leaves the car a real speed at the exit (>= 0.7 of the lead's): one
  -- that ends crawling out there is the stand this rule exists to avoid (scene B: v 8 against a lead at 18)
  -- (q156o) ... or when it is out before the meeting even so (tB <= tMB): 2.4 m behind the lead's rear at 24 vs 18 m/s,
  -- ttc 2.6, the way back is out at 3.15 s (the meeting while braking 3.80 s) with v ~10 at the exit; refused, way "a"
  -- won with a slack of -1.5 s (tBrake huge), the car sped up alongside and met the oncoming car out there
  local tB, lead = VEH.passBackT(plan, pr, v, d, style, a), plan.id ~= nil and VEH.passCar(plan.id) or nil
  -- (Codex q156o: not one that stands before the gap opens: the merge from a stand is not the 1.3 s passBackT adds)
  local vX = tB and v - a * max(0, tB - VEH.PASS_GAPNOW_MERGE_T)
  if tB and tB < tBrake and lead and (vX >= 0.7 * max(0, lead.v) or tB <= tMB and vX > 0) then
    tBrake = tB
  end
  return ttc - tA >= tMB - tBrake
end
VEH.PASS_RETURN_GRACE = 0.65 -- s from the track's first observation
-- (q117) A conflict with a car being passed this far ahead on the profile (s) is no abort while the divider is still
-- more than PASS_FAR_DIV_T away: the car keeps accelerating in its own lane and the profile is checked again every
-- frame; the last checks before the line stay strict. The logs of 7.12.: 5 of 14 passes died 0.6-2.3 s after the start
-- on a conflict 5-9 s ahead.
VEH.PASS_FAR_T = 3 -- s
VEH.PASS_FAR_DIV_T = 0.7 -- s
function VEH.passFarSkip(plan, id, tConflict, tDiv)
  return id ~= nil and tConflict > VEH.PASS_FAR_T and tDiv > VEH.PASS_FAR_DIV_T and VEH.passIds(plan)[id] == true
end
-- Only cars aligned with our direction can be excluded from a return check.
function VEH.passReturnSkip(plan, tr, reaction, tDiv, tConflict)
  if not (tr and (tr.class == "lead" or tr.class == "stopped") and not tr.dirBad
    and num(tr.cosPsi) and tr.cosPsi > 0) then return nil end
  if plan.gap and tr.id ~= plan.gap.front then
    local car, front = VEH.passCar(tr.id), VEH.passCar(plan.gap.front)
    if car and front and car.s > front.s and VEH.PS.inLane(plan, st.path, tr, st.t) then return "gap_front_skip" end
  end
  -- Leave enough time to abort on our side of the divider.
  if tDiv > reaction and tConflict >= reaction + 1 and num(tr.first) and st.t - tr.first < VEH.PASS_RETURN_GRACE
    and ((tr.gen or 0) > 1 or tr.vUnk or tr.velBad) then return "young_skip" end
end

-- Reserve.check reports the blocking car but no time. Sweep its same two
-- segments only through the reaction horizon to decide whether grace fits.
function VEH.passReturnUrgent(T, cp, ego, iv, style, tr, horizon)
  local tIn, tOut, planned, info, dims = VEH.RS.times(st.path, cp, ego, iv)
  local tLast = min(info.tOf(iv.s1 - dims.front), tOut)
  if tr.velBad then tr = setmetatable({speed = 0, myaw = tr.byaw}, {__index = tr}) end
  local age, buf = max(0, st.t - tr.t), {}
  local opts = {lat0 = style.guardLat0, latRate = (tr.speed or 0) < VEH.TR.STILL_V and 0 or nil}
  local function other(t) return VEH.TR.predict(T, tr, t + age, buf, opts) end
  if tIn < horizon and tOut > tIn
    and VEH.TR.sweep(planned, other, tIn, min(tOut, horizon)) then return true end
  if tLast < horizon and tLast < tOut + (style.reserveTail or 2) then
    local frozen = {}
    for key, value in pairs(planned(tLast)) do frozen[key] = value end
    return VEH.TR.sweep(function() return frozen end, other, tLast, min(tOut + (style.reserveTail or 2), horizon)) ~= nil
  end
  return false
end

-- (q92) A committed bold pass whose sight still meets the bold distances, voided only by a track oncFree cannot
-- clear (a car just appeared, its velocity unknown for a sample, or one read "crossing" for a moment; PC log
-- 6.12.: sight 290 of a 69 m minimum given up 0.48 s in): it has to last PASS_RETURN_GRACE, or until the last
-- moment to stay on our side of the divider (inTime false). RS.check and PS.validate still predict every car.
function VEH.passFreeGrace(c, ps, sight, need, needSpawn, opts, inTime)
  local b = opts.bold
  if not (inTime and b and b.free == false) then return false end
  local free = setmetatable({free = true}, {__index = b})
  if not VEH.passSightOk(sight, need, needSpawn, {bold = free, sightScale = opts.sightScale, div = opts.div,
    plainFirst = opts.plainFirst}) then
    return false
  end
  if not ps.freeT then
    ps.freeT = st.t
    VEH.passLog(c, {phase = "return_check", id = ps.plan.id, why = "free_grace"})
  end
  return st.t - ps.freeT < VEH.PASS_RETURN_GRACE
end

function VEH.passReturnLog(c, ps, id, why)
  ps.returnSkips = ps.returnSkips or {}
  if ps.returnSkips[id] == why then return end
  ps.returnSkips[id] = why
  VEH.passLog(c, {phase = "return_check", id = ps.plan.id, car = id, why = why})
end

-- (q122) A committed oncoming-lane pass whose planned end no longer holds because a passed car speeds up (or another
-- car of our direction, carId, drives where the line comes back): the return moves on instead of the pass turning
-- back. The line's constraint gets more of the same footprint along the road, the plan its cars as they are now
-- and the new end, and the window is solved again; VEH.passEarly still brings the car back as soon as it is clear.
-- Only while the car gets by within style.stretchT s (none: no stretch), no seen oncoming car meets it before that, and one just out of
-- sight leaves time to finish or to drop back behind the lead. PC log 7.12. 20:18: 7 of 14 passes turned back
-- on a free road, full throttle and gaining, one for an end 5 m late. Returns true once the line has changed.
VEH.STRETCH_PAD = 25      -- m: the new end beyond the one the cars' motion gives now
VEH.STRETCH_MAX = 600     -- m: one pass grows by this at most
VEH.STRETCH_TTC = 2.5     -- s: a seen oncoming car is met this much after the car is past (the way back over the line takes 1-2 s)
VEH.STRETCH_BACK_T = 1.5  -- s: dropping back behind the lead takes this and the braking at STRETCH_BACK_A
VEH.STRETCH_BACK_A = 4    -- m/s^2
VEH.STRETCH_CARS = 5
VEH.STRETCH_FRONT = 15    -- m: a gap's front car is this far beyond the new end when the car gets there
function VEH.passStretch(c, pr, v, view, ego, style, carId)
  local ps, rec, T, path = st.pass, st.ev and st.ev.rec, st.traffic, st.path
  local plan = ps.plan
  local lead = VEH.passCar(plan.id)
  if not style.stretchT or plan.mode ~= "oncoming" or plan.standing or not (rec and lead and st.sightNow) then
    return false
  end
  local cons
  for _, cn in ipairs(rec.list or {}) do
    if cn.id == ps.id and not cn.returning then cons = cn end
  end
  if not cons then return false end
  -- the cars to get by, as they are now
  local ids, cars = {}, {}
  for _, id in ipairs(plan.ids) do ids[#ids + 1] = id end
  if carId ~= nil and not VEH.passIds(plan)[carId] then
    local tr = T.tracks[carId]
    if not (tr and tr.class == "lead" and not tr.velBad and not tr.vUnk) or #ids >= VEH.STRETCH_CARS then return false end
    ids[#ids + 1] = carId
  end
  local old = {}
  for _, cr in ipairs(view.cars) do old[cr.id] = cr end
  for i, id in ipairs(ids) do
    local now, tr, cr = VEH.passCar(id), T.tracks[id], {}
    for key, x in pairs(old[id] or {}) do cr[key] = x end
    if now then cr.id, cr.s, cr.v, cr.hl, cr.d, cr.a = id, now.s, now.v, now.hl, now.d, nil end
    cr.hw = tr and num(tr.wid) and tr.wid / 2 or cr.hw or 0.95
    if not num(cr.s) then return false end
    cars[i] = cr
  end
  -- (q126) a pass into the gap behind a front car: that gap still takes the car at the new end, checked below (PC log
  -- 7.12. 22:26: 130 m of it left, the pass dived back between two passed cars and braked 30 -> 20 m/s)
  local gf = plan.gap and plan.gap.front
  if gf and carId == gf then return false end
  local nv = setmetatable({cars = cars, ids = ids}, {__index = view})
  local sReal, tPass = VEH.PS.endOn(T, path, VEH.wishProf(path, pr.s, v, ids, nv), ego, nv, style, st.t, VEH.PASS_END_GAP)
  if not sReal or tPass > style.stretchT then return false end
  if gf then
    -- (where its rear is when the car is back in the lane at the new sRet, at its braking now)
    local fc, ds = VEH.passCar(gf), max(VEH.STRETCH_PAD, sReal + VEH.STRETCH_PAD - view.sEnd)
    local tRet = tPass + (view.sRet - view.sEnd) / max(v, 5)
    local aF = VEH.leadBraking(gf)
    local tB = fc and aF > 0.1 and min(tRet, fc.v / aF) or tRet
    if not fc or fc.s - fc.hl + (fc.v - aF * tB / 2) * tB < view.sRet + ds + VEH.STRETCH_FRONT then return false end
  end
  -- (an end already this far beyond the cars: the conflict is another one, e.g. a car that stops beside the line)
  if sReal < view.sEnd - VEH.STRETCH_PAD + 1 then return false end
  local _, ttc, _, free = VEH.passBackMeeting(v)
  if not free and not (ttc and ttc > tPass + VEH.STRETCH_TTC) then return false end
  local tBack = VEH.STRETCH_BACK_T + max(0, v - lead.v) / VEH.STRETCH_BACK_A
  if st.sightNow < (v + (style.vAssume or 25)) * min(tBack, tPass + 1) then return false end
  local ext = max(VEH.STRETCH_PAD, sReal + VEH.STRETCH_PAD - view.sEnd)
  if (ps.stretch or 0) + ext > VEH.STRETCH_MAX or view.sRetPast or view.sRet + ext > path.length - 5 then return false end
  -- the footprint's last face carried on along the road
  local far, sB = nil, -math.huge
  for _, q in ipairs(cons.footprint) do
    local a = q[3] and q[4] and P.project(path, (q[3].x + q[4].x) / 2, (q[3].y + q[4].y) / 2)
    if a and a.s > sB then far, sB = q, a.s end
  end
  if not far then return false end
  local function offset(q)
    local a = P.project(path, q.x, q.y)
    return a.lat + devAt(path, a)
  end
  local lo, hi = offset(far[4]), offset(far[3])
  local added = #ids > #plan.ids and cars[#cars]
  if added and num(added.d) then
    if cons.side == "left" then lo = min(lo, added.d - added.hw) else hi = max(hi, added.d + added.hw) end
  end
  local function at(s, d)
    local q = P.pointAt(path, s)
    local a = P.project(path, q.x, q.y)
    local lat = d - devAt(path, a)
    return {x = q.x + lat * q.ty, y = q.y - lat * q.tx}
  end
  local fp, s0 = {}, sB
  for i, q in ipairs(cons.footprint) do fp[i] = q end
  while s0 < sB + ext - 1e-6 do
    local s1 = min(s0 + 5, sB + ext)
    fp[#fp + 1] = {at(s0, lo), at(s0, hi), at(s1, hi), at(s1, lo)}
    s0 = s1
  end
  local keep = {fp = cons.footprint, back = cons.back, probeEnd = rec.probeEnd, plan = {}}
  local new = {path = path, s = view.s, sIn = view.sIn, sEnd = view.sEnd + ext, sRet = view.sRet + ext,
    cars = cars, ids = ids, t = st.t, dPass = (plan.dPass or 0) + ext}
  for key, x in pairs(new) do keep.plan[key], plan[key] = plan[key], x end
  -- (the new stretch is the road itself, beyond what the decision's ground probe covered: rec.probeEnd nil)
  cons.footprint, cons.back, rec.probeEnd = fp, at(sB + ext, (lo + hi) / 2), nil
  local w, why = consWindow(st.win.srcPts, c)
  if not w then
    keepLog(c, rec, why)
    cons.footprint, cons.back, rec.probeEnd = keep.fp, keep.back, keep.probeEnd
    for key in pairs(new) do plan[key] = keep.plan[key] end
    return false
  end
  st.win, st.winHint = w, nil
  setDrive(w, c, "pass_stretch")
  -- the reservation follows the new line; a cap and a guard hold left by a round without any way go
  local R, k = st.reserve, kinematics()
  local r0, r1 = VEH.passInterval(w, k and P.project(w, k.rx, k.ry, nil, k.z).s or 0, VEH.passView(plan, w))
  if R and R.id == ps.id and r0 then
    R.path, R.s0, R.s1 = w, r0, r1
    for _, id in ipairs(ids) do R.skip = R.skip or {} R.skip[id] = true end
  end
  if st.passCaps then st.passCaps, st.profDirty = nil, true end
  ps.none, ps.noneWay, ps.noneCar = nil, nil, nil
  ps.stretch = (ps.stretch or 0) + ext
  VEH.passLog(c, {phase = "stretch", id = plan.id, car = carId, crossed = ps.crossed, ext = VEH.n2(ext), v = VEH.n2(v),
    vL = VEH.n2(lead.v), tPass = VEH.n2(tPass), ttc = VEH.n2(ttc), sight = VEH.n2(st.sightNow), ids = #ids})
  return true
end

-- The committed pass at an observation (10.5 decision 6).
function VEH.passStep(c, k, pr)
  local ps = st.pass
  local d, style, T = st.dims, VEH.style(), st.traffic
  local plan = ps.plan
  -- the passed cars now: the lead's rear, the group's front
  local lead = VEH.passCar(plan.id)
  local front = -math.huge
  local dCar = pr.lat + devAt(st.path, pr)
  local dec = st.passDecision
  dec = dec and dec.started and dec.tgt == plan.id and not ps.done and dec or nil
  for _, id in ipairs(plan.ids) do
    local cr = VEH.passCar(id)
    if cr then
      front = max(front, cr.s + cr.hl)
      if dec then VEH.passBeside(dec, pr, dCar, cr) end
    end
  end
  local inLane = abs(dCar - plan.dLead) + d.halfWidth <= plan.laneHalf
  -- (q131 B3) the speed surplus over the lead when the own car first leaves its lane
  if dec and not inLane and dec.dv0 == nil and lead then dec.dv0 = k.u - lead.v end
  local gap = num(front) and pr.s - d.rear - front or nil
  if not VEH.listed(ps.id) then
    -- the evader's record ended (passed and back within the line's bounds)
    if not ps.done then
      -- (ahead: passGap / 2 beyond the passed cars' front, or past it and
      -- pulling away from the lead: 0.4.7 pass-047 1b, a lane pass whose
      -- record ended 2.26 m past at +18 m/s was logged late at once)
      local ahead = gap and (gap >= (style.passGap or 5) / 2
        or gap > 0 and lead and num(lead.v) and k.u > lead.v + VEH.PASS_MATCH_DV)
      ps.tOff = ps.tOff or st.t
      -- far enough ahead, the body still settling into the lane: wait for it
      if ahead and not inLane and st.t - ps.tOff < VEH.PASS_SETTLE_T then return false end
      -- (q106) an early return keeps the lane line until it is off the oncoming side: PASS_SETTLE_T at speed (a narrow
      -- road's line stays over the divider), longer when it stops or crawls on its way
      if ps.early and VEH.acrossDiv(k)
        and st.t - ps.tOff < (k.u < VEH.PASS_EARLY_SLOW and VEH.PASS_EARLY_MAX or VEH.PASS_SETTLE_T) then return false end
      -- (a bad picture: not done while a corner is still on the oncoming
      -- side, VEH.acrossDiv; the record's end may be the picture's, 0.4.4 P6b 1)
      if VEH.picHold() and VEH.acrossDiv(k) then return false end
      ps.done = true
      VEH.passPadClear(plan.id)
      VEH.gapEaseOn(plan)
      VEH.passLog(c, VEH.nearDone(ps, {phase = "done", id = plan.id, gap = VEH.n2(gap), t = VEH.n2(st.t - ps.t0), inLane = inLane,
        v = VEH.n2(max(k.u, 0)), late = not (ahead and inLane) or nil}))
      if st.passCaps then st.passCaps, st.profDirty = nil, true end
      return false
    end
    st.pass = nil
    if st.passCaps then st.passCaps, st.profDirty = nil, true end
    return false
  end
  if ps.done then return false end
  local v = max(k.u, 0)
  local view = VEH.passView(plan, st.path)
  local ego = {s = pr.s, v = v, dims = d}
  local ended = VEH.passGround(c, k, pr, view)
  if ended ~= nil then return ended end
  if plan.mode == "near" then
    ended = VEH.nearStep(c, k, pr, lead)
    if ended ~= nil then return ended end
  end
  if not ps.crossed then
    ps.crossed = VEH.passOver(ps, pr, view)
    if ps.crossed then ps.tCross = st.t end
  end
  if not ps.crossed then
    -- before the divider: any failure gives the pass up (following again),
    -- an invalid or stale traffic picture too (VEH.picOk; also between
    -- observations, VEH.passPicture)
    if not VEH.picOk() then return VEH.passEnd(c, k, "abort", "picture", {v = VEH.n2(v)}) end
    local drift, did = VEH.PS.drift(plan, T, plan.path, st.t)
    local s0, iv, divider, skip = nil, nil, nil, VEH.passIds(plan)
    if plan.mode == "oncoming" then
      local a, _, b = VEH.passInterval(st.path, pr.s, view)
      s0, iv, divider = a, b, a
    end
    -- merged into the reservation under way (VEH.resMerge): checked over the
    -- union, as accepted, until the body is over the divider (the outer
    -- pass out: its record cannot be given up any more, its own checks go
    -- on; not the union's start, 0.4.2 re-review), the outer pass's cars
    -- skipped either way
    local R = st.reserve
    if R and R.prev and R.id == ps.id then
      skip = R.skip or skip
      local u0, u1, ivu = VEH.resUnion(iv, st.path, pr.s, R.prev)
      if u0 and not VEH.acrossDiv(k) then s0, iv, R.s0, R.s1, R.path = u0, ivu, u0, u1, st.path end
    end
    -- (0.4.5 PD) the planned track as the start's (VEH.passAccept's wish
    -- profile): a moving lead ahead of the passed cars followed by its
    -- motion (VEH.wishProf's prof.lead), not its stopping point now as a
    -- fixed wall that ends the track in the oncoming lane (a return into the
    -- gap behind it, fearless/pass plan.gap); the driving profile otherwise
    -- (a lower stop of another kind in it: a narrow road's, a parked car's)
    local cp = VEH.passTrackProf(pr, v, plan)
    if drift > VEH.PASS_DRIFT then
      local sReal = VEH.PS.endOn(T, st.path, cp, ego, view, style, st.t, VEH.PASS_END_GAP)
      if not sReal or sReal > view.sEnd + VEH.PASS_SHORT_TOL then
        if VEH.passStretch(c, pr, v, view, ego, style) then return true end
        return VEH.passEnd(c, k, "abort", "rebuild", {car = did, drift = VEH.n2(drift)})
      end
    end
    local reaction = VEH.GD.REACT + (style.obsDelay or 0)
    local tDiv = math.huge
    if s0 then
      local ok, _, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, T, st.path, cp, ego, iv, style, st.t, {skip = skip})
      if not ok and id ~= nil then
        local _, _, _, info = VEH.RS.times(st.path, cp, ego, iv)
        if divider then tDiv = info.tOf(divider - d.front) end
        local retrySkip = {}
        for tid in pairs(skip) do retrySkip[tid] = true end
        while not ok and id ~= nil do
          local tr = T.tracks[id]
          local why = VEH.passReturnSkip(plan, tr, reaction, tDiv, math.huge)
          if not why or why == "young_skip" and VEH.passReturnUrgent(T, cp, ego, iv, style, tr, reaction + 1) then break end
          VEH.passReturnLog(c, ps, id, why)
          retrySkip[id] = true
          ok, _, id = VEH.measure(VEH.costMeter(), "reserve", VEH.RS.check, T, st.path, cp, ego, iv, style, st.t,
            {skip = retrySkip})
        end
      end
      local need = VEH.RS.sightNeed(iv, ego, cp, style, {commit = true})
      local needSpawn = VEH.RS.sightNeedSpawn(iv, ego, cp, style, {commit = true})
      -- (the bold sight at the committed rounds' margin 0, as the start's with SIGHT_HYST: 0.4.5 PC 3)
      local hm, dv = VEH.RS.boldNeed(iv, ego, cp, style, {stopA = stopCap()})
      local bold = VEH.passBold(need, skip, hm, dv, nil, plan)
      local sight = st.sightDist
      -- (0.4.5 PA) no car: the planned track never leaves the interval (fearless/
      -- reserve tOut huge): "no_exit", with what ends the profile (the lead's stop)
      if not ok and id == nil then
        return VEH.passEnd(c, k, "abort", "no_exit", {lead = st.lead and st.lead.id, lim = st.limName
          and st.limName["end"], stopS = VEH.n2(st.leadStopS), s1 = VEH.n2(iv.s1), v = VEH.n2(v)})
      end
      if not ok then
        local tr = T.tracks[id]
        local oncoming = tr and (tr.class == "oncoming" or tr.class == "stopped" and num(tr.cosPsi) and tr.cosPsi < 0)
        return VEH.passEnd(c, k, "abort", oncoming and "oncoming" or "return_car", {car = id, v = VEH.n2(v)})
      end
      -- a scan between results (unknown) is short sight only once it lasts
      if sight then ps.sightT = st.t end
      local sightOpts = {bold = bold, sightScale = VEH.passSightScale(plan, true), div = dv, plainFirst = VEH.passPlainFirst(plan)}
      local short = sight and not VEH.passSightOk(sight, need, needSpawn, sightOpts)
      if short and divider and tDiv == math.huge then
        local _, _, _, info = VEH.RS.times(st.path, cp, ego, iv)
        tDiv = info.tOf(divider - d.front)
      end
      if short and VEH.passFreeGrace(c, ps, sight, need, needSpawn, sightOpts, tDiv > reaction) then
        short = false
      elseif sight and not short then
        ps.freeT = nil
      end
      if short or not sight and st.t - (ps.sightT or ps.t0) > VEH.PASS_SIGHT_GAP then
        local f = {sight = VEH.n2(sight), need = VEH.n2(need),
          needSpawn = VEH.n2(needSpawn), np = VEH.RS.needLog(VEH.RS.needInfo(iv, ego, cp, {commit = true})),
          v = VEH.n2(v)}
        return VEH.passEnd(c, k, "abort", "sight",
          VEH.boldWhyLog(f, sight, needSpawn, bold, VEH.passSightScale(plan, true), 0))
      end
    end
    local opts = {plan = view, sRet = view.sRet, keep = true}
    while true do
      local okA, _, id, _, rej = VEH.PS.validate(T, st.path, cp, ego, style, st.t, opts)
      if okA then break end
      if divider and tDiv == math.huge then
        local _, _, _, info = VEH.RS.times(st.path, cp, ego, iv)
        tDiv = info.tOf(divider - d.front)
      end
      local tr = T.tracks[id]
      local why = divider and VEH.passReturnSkip(plan, tr, reaction, tDiv, rej and rej.t or 0)
      if divider and not why and VEH.passFarSkip(plan, id, rej and rej.t or 0, tDiv) then why = "far_skip" end
      if not why and id ~= nil and VEH.passStretch(c, pr, v, view, ego, style, id) then return true end
      if not why then
        local wasYoung = tr and tr.class ~= "oncoming" and ps.returnSkips and ps.returnSkips[id] == "young_skip"
        return VEH.passEnd(c, k, "abort", wasYoung and "return_car" or "validate",
          {car = id, v = VEH.n2(v), vt = rej and VEH.n2(rej.t), vlat = rej and VEH.n2(rej.lat)})
      end
      VEH.passReturnLog(c, ps, id, why)
      opts.skip = opts.skip or {}
      opts.skip[id] = true
    end
    return false
  end
  -- (0.4.8 fix A F3) standing out past the divider: back once the start lane is free (VEH.passStandFree)
  if v < PARK_SPEED then ps.standT = ps.standT or st.t else ps.standT = nil end
  if ps.standT and st.t - ps.standT >= VEH.PASS_STAND_T and VEH.acrossDiv(k) then
    local free, fi = VEH.passStandFree(plan, pr, style, d, st.t - ps.standT)
    if free then
      local standT = ps.standT
      st.standBack = {plan = plan, standT = standT, t0 = st.t, s0 = pr.s}
      return VEH.passEnd(c, k, "back", "stand", {v = VEH.n2(v), stood = VEH.n2(st.t - standT),
        choice = ps.choice, aF = fi.aF, vL = fi.vL, fid = fi.fid, fgap = fi.fgap, fv = fi.fv, margin = fi.margin,
        vMin = fi.vMin})
    end
    if fi.why ~= ps.standWhy then
      ps.standWhy = fi.why
      VEH.passLog(c, {phase = "stand", id = plan.id, why = fi.why, car = fi.id, gap = fi.gap, aF = fi.aF,
        vL = fi.vL, margin = fi.margin, vMin = fi.vMin})
    end
  end
  if VEH.passEarly(plan, view, pr, v, gap, style, d) then
    return VEH.passEnd(c, k, "early", "clear", {gap = VEH.n2(gap), v = VEH.n2(v), left = VEH.n2(view.sEnd - pr.s)})
  end
  -- after the divider: (a) on, or the locked choice of (a) and the way back (b)
  local leadRear = lead and lead.s - lead.hl or nil
  local behind = leadRear and pr.s + d.front <= leadRear - (style.minGap or 4)
  local lock = ps.lock
  local cp = VEH.passTrackProf(pr, v, plan)
  local okA, _, carA, mA = VEH.PS.validate(T, st.path, cp, ego, style, st.t, {plan = view,
    sRet = view.sRet, keep = true})
  -- A gap's front car can stop the profile before it leaves the oncoming lane.
  if okA and plan.mode == "oncoming" then
    local _, _, ivA = VEH.passInterval(st.path, pr.s, view)
    if ivA then
      local _, tOut = VEH.RS.times(st.path, cp, ego, ivA)
      if tOut == math.huge then okA, carA, mA = false, nil, nil end
    end
  end
  -- A swept conflict or an unreachable return closes the exit. Lead drift
  -- alone does not: check whether the live track still clears the group
  -- within the corridor that holds the car out of its lane.
  -- A thin margin on the conflict ahead (below passMargin) is the exit closing as well: the car is no longer
  -- clear of it (an oncoming car respawned out there), 51C's way back as before.
  local exitClosing = not okA or num(mA) and mA < (style.passMargin or 30)
  local drift, sReal
  if not exitClosing then
    drift = VEH.PS.drift(plan, T, plan.path, st.t)
    if drift > VEH.PASS_DRIFT then
      sReal = VEH.PS.endOn(T, st.path, cp, ego, view, style, st.t, VEH.PASS_END_GAP)
      exitClosing = not sReal or sReal > view.sEnd + VEH.PASS_SHORT_TOL
      if exitClosing then okA, mA = false, nil end
    end
  end
  local dOnc, ttc, _, noOncoming = VEH.passBackMeeting(v)
  local urgentOncoming = ttc and ttc < VEH.LANE_ENTRY_TTC
  -- (q122) the cars being passed, or one ahead of them, moved the end: the return moves on, no turning back
  if exitClosing and not okA and not urgentOncoming and not lock and (carA ~= nil or drift and drift > VEH.PASS_DRIFT)
    and VEH.passStretch(c, pr, v, view, ego, style, carA) then
    ps.choice, ps.exitT = "a", nil
    return true
  end
  -- (q93) No car in the way, only a return the profile does not reach this round (the gap's front car slowing for
  -- a moment), and the road free of oncoming cars: it has to last PASS_EXIT_HOLD before the pass turns back. Not
  -- for a passed car pulling away (drift): every round more makes that return harder.
  -- Nor for a crossing car yielded to, nor after a round with no way at all (its cap and guard state are passNoneCap's).
  if exitClosing and not okA and carA == nil and drift == nil and noOncoming and behind and not lock
    and not st.crossStop and ps.choice ~= "none" then
    ps.exitT = ps.exitT or st.t
    if st.t - ps.exitT < VEH.PASS_EXIT_HOLD then
      ps.choice = "a"
      return false
    end
  else
    ps.exitT = nil
  end
  local trigger = urgentOncoming and "oncoming" or exitClosing and "exit" or nil
  local okB, mB, _, info = false, nil, nil, nil
  if (trigger or lock and lock.choice == "b") and not (lock and lock.choice == "a" and not behind)
    and not (not lock and okA and mA >= (style.passMargin or 30)) then
    -- soft: out past the divider a way back under the following bound
    -- (fearless/pass backTrack) still beats none, as the last resort
    okB, mB, _, info = VEH.PS.backTrack(T, st.path, ego, view, style, st.t, {stopA = stopCap(), now = true,
      soft = true})
    -- (q132b) a way back that is the speed match, the lost pass's end closed and the oncoming car meeting the car
    -- before it is out of the lane: the return now instead, if it meets the following bound
    local prefer = false
    if okB and info and not info.now and not info.soft and not (okA and mA >= (style.passMargin or 30) / 2) then
      prefer = VEH.passReturnNowPrefer(plan, pr, v, style, d, ttc, dOnc, info)
    end
    if prefer then
      local okP, mP, _, iP = VEH.PS.backTrack(T, st.path, ego, view, style, st.t, {stopA = stopCap(), now = true,
        soft = true, preferNow = true})
      -- (the swap's return meets the following bound, info.bound, or is a soft one: the model has said that both the
      -- way back and the way on end after the meeting)
      if okP and iP and iP.pref then okB, mB, info = okP, mP, iP end
    end
  end
  -- (0.4.7 pass-047 6b, Codex C1) a locked way back (b) that no longer
  -- passes its check is no choice any more: its lock and its speed cap go,
  -- (a) is judged again and the choice made anew (before, the lock held
  -- "b" and its cap: the own car, already ahead of the passed car, slowed
  -- to a stop in the oncoming lane)
  if lock and lock.choice == "b" and not okB then
    VEH.passLog(c, {phase = "unlock", id = plan.id, choice = "b", v = VEH.n2(v), whyB = info and info.why,
      carB = info and info.id})
    ps.lock, lock = nil, nil
    if st.passCaps then st.passCaps, st.profDirty = nil, true end
  end
  if lock and lock.choice == "a" and not okA then
    ps.lock, lock = nil, nil
  end
  local choice, nl = "a", nil
  local noneWay, noneId = nil, nil -- VEH.PS.noneWay's way and car, computed once in the "none" branch
  if trigger or lock then
    choice, nl = VEH.PS.choose({ok = okA, margin = mA}, {ok = okB, margin = mB}, style, lock)
  end
  -- (C1) no way on and none back behind the passed car: the return into the
  -- current gap when the own car is already ahead of a passed car
  if choice == "none" then
    -- (q164d) onc: the car that refused (a) is an oncoming one, or the one noneWay's guard would brake for (carA is
    -- nil when the drive profile ends before the planned return; the way "guard" -> "a" below is the same car)
    noneWay, noneId = VEH.PS.noneWay(T, st.path, st.prof, ego, style, st.t, {stopA = stopCap()})
    local okG, gi = VEH.passGapNow(plan, pr, v, style, d, VEH.passOncoming(T, carA, noneId))
    if okG then
      -- (0.4.8 fix K G1) the slot's front car followed by its motion and
      -- eased back from, as after a done gap pass (VEH.gapEaseOn: no late
      -- lane cap at it): the normal following braked the car from ~35 to
      -- 12 m/s in the slot, the passed car closing in behind it
      VEH.gapEaseOn({gap = {front = gi.front}}, gi.aO)
      return VEH.passEnd(c, k, "back", "gap", {v = VEH.n2(v), back = gi.back, front = gi.front, dRear = gi.dRear,
        dFront = gi.dFront, trigger = trigger, carA = carA})
    end
    ps.gapWhy = gi and gi.why
    -- (0.4.8 fix A F2, the customer's 23:15: d4 A3.2) still behind the passed car: the hard return now behind it
    -- (fearless/pass backTrack opts.hard: an oncoming car its sweep meets does not refuse it) before the guard's
    -- stop out in the oncoming lane (head-on, the worst outcome)
    if behind then
      local okH, mH, _, iH = VEH.PS.backTrack(T, st.path, ego, view, style, st.t, {stopA = stopCap(), now = true,
        soft = true, hard = true})
      if okH then
        choice, nl, okB, mB, info = "b", {choice = "b", margin = mH}, true, mH, iH
      end
    end
  end
  if nl and not ps.lock then
    nl.trigger = trigger
    ps.lock = nl
    VEH.passLog(c, {phase = "lock", id = plan.id, choice = choice, marginA = VEH.n2(mA), marginB = VEH.n2(mB),
      v = VEH.n2(v), trigger = trigger, ttc = VEH.n2(ttc), carA = not okA and carA or nil,
      drift = VEH.n2(drift), sReal = VEH.n2(sReal), sEnd = VEH.n2(view.sEnd),
      whyB = not okB and info and info.why or nil,
      carB = not okB and info and info.id or nil, softB = okB and info and info.soft or nil,
      hardB = okB and info and info.hard and info.vid or nil})
  elseif choice == "none" and not ps.none then
    ps.none = true
    -- (0.4.8 fix K log) carA: the car that refused (a), as the choice
    -- record; gapWhy: why the return into the current gap was refused
    -- (VEH.passGapNow's why)
    VEH.passLog(c, {phase = "lock", id = plan.id, choice = "none", v = VEH.n2(v), whyB = info and info.why,
      carB = info and info.id, carA = not okA and carA or nil, gapWhy = ps.gapWhy})
  end
  ps.choice = choice
  -- neither: the emergency stop only when the guard's sweep rates it better
  -- than (a) (VEH.guardStep holds its braking on "a")
  local way, wid = nil, nil
  if choice == "none" then
    -- (the branch above has judged it already, unless the hard return changed the choice)
    way, wid = noneWay, noneId
    if way == nil then way, wid = VEH.PS.noneWay(T, st.path, st.prof, ego, style, st.t, {stopA = stopCap()}) end
    -- (q164d) the guard's brake only waits for the car the way on ahead beats (see VEH.passAheadFits)
    local trW = wid ~= nil and T.tracks[wid] or nil
    if way == "guard" and trW and trW.class == "oncoming" then
      -- (q156n, diag cases 2 and 3 of 13.12.: alongside the lead / just behind it at a speed surplus of ~12 m/s) neither
      -- way is left and the guard would brake out in the oncoming lane: ~4-5 s to fall behind the lead, the car stood /
      -- crawled there with the oncoming car 0.15-0.6 s away. Judged by the SLACK to the meeting, not the exit time
      -- alone (braking delays the meeting): slackA = ttc - tA for the way on ahead (VEH.passAheadT), slackB = the
      -- meeting time while the car brakes (VEH.passMeetBrakeT at stopCap) less the exit of its braking: the way back
      -- (VEH.passBackT) or on ahead at the braking (VEH.passAheadT with a), whichever is earlier; way "a" when it fits
      -- (slackA >= 0) or its slack is no smaller than the guard's.
      local fits = VEH.passSlackFits(plan, pr, v, d, style, ttc, trW, stopCap())
      if fits then way = "a" end
    end
  end
  ps.noneCar = wid
  if way ~= ps.noneWay then
    ps.noneWay = way
    if way then VEH.passLog(c, {phase = "none", id = plan.id, way = way, car = wid, v = VEH.n2(v)}) end
  end
  VEH.passNoneCap(pr, v, plan, choice, way)
  if choice ~= "b" then ps.matchObs = nil end
  if choice == "b" then
    local caps = okB and info and info.caps or st.passCaps
    local old = st.passCaps and st.passCaps[1]
    local cp = caps and caps[1]
    if cp and not (old and abs(old[1] - cp[1]) < 0.5 and abs(old[2] - cp[2]) < 0.5 and abs(old[3] - cp[3]) < 0.2) then
      st.passCaps, st.profDirty = caps, true
    end
    -- (q132c) the car brakes on until the line switch takes hold: the speed at the next observation (the achieved
    -- deceleration over the last observation interval, for the next interval and the observation delay) is judged against
    -- the lead's speed as well, so the return starts while the car is still above it (the match tolerance alone let one
    -- observation's braking, 25.5 -> 24.96 m/s at 50 m/s approach, end the way back under the lead's speed)
    -- (Codex q132c review) only the previous observation of an unbroken "b" (ps.matchObs is cleared when the choice
    -- leaves it) and an ordinary interval (a long gap or a time jump reads no deceleration)
    local mo = ps.matchObs
    local dtO = mo and st.t - mo.t or 0
    local okO = dtO > 0 and dtO <= VEH.MATCH_OBS_DT
    local aAch = okO and max(0, (mo.v - v) / dtO) or 0
    local tLook = (okO and dtO or 0) + (style.obsDelay or 0)
    ps.matchObs = {t = st.t, v = v}
    if behind and lead and (v <= max(0, lead.v) + VEH.PASS_MATCH_DV or v - aAch * tLook <= max(0, lead.v) or okB and info and info.now) then
      return VEH.passEnd(c, k, "back", "back", {gap = VEH.n2(leadRear - pr.s - d.front), v = VEH.n2(v),
        vL = VEH.n2(lead.v), trigger = trigger or ps.lock and ps.lock.trigger, carA = carA, exitIn = VEH.n2(view.sRet - pr.s),
        frontGap = VEH.n2(gap), drift = VEH.n2(drift), sReal = VEH.n2(sReal)},
        -- (q132b) the return now the model preferred is no emergency: with time to the meeting the lane entry blends
        urgentOncoming or info and not info.pref and (info.now or info.hard or info.soft))
    end
    return false
  end
  -- done: the body back in the start lane, passGap / 2 ahead of the passed cars
  if gap and gap >= (style.passGap or 5) / 2 and inLane then
    ps.done = true
    VEH.gapEaseOn(plan)
    if st.passCaps then st.passCaps, st.profDirty = nil, true end
    VEH.passLog(c, VEH.nearDone(ps, {phase = "done", id = plan.id, gap = VEH.n2(gap), t = VEH.n2(st.t - ps.t0), v = VEH.n2(v)}))
  end
  return false
end

-- (0.4.18 log 20261206_005702 ge_t 361-363, the "none" choice out in the
-- oncoming lane) The pass has neither way on nor back (VEH.passStep choice
-- "none") and its way is "stop" (no conflict even stopped) or "a" (the car
-- met there only waits): nothing brakes, and the driving profile went on
-- accelerating from 28 to 37 m/s over the plan's end speed (plan.vEnd, 30),
-- into a fishtail at the road's edge. The own speed may no longer grow: it is
-- capped at max(vEnd + NONE_CAP_DV, the speed when the cap began + NONE_CAP_HOLD)
-- over the path from here (st.passCaps). The car is never braked below its own
-- speed: an advance still finishing ahead (the 557.7-563.1 pass, 40-42 m/s
-- through lock flips none / stop / a, done with a gap of 14.6 m) is no worse
-- than at the moment the choice failed, and braking beside the passed car in
-- the oncoming lane is worse than the speed it has. The cap goes with the
-- choice (ps.noneV) or the way "guard" (the guard brakes by itself), and is
-- renewed as the car nears its end.
VEH.NONE_CAP_DV = 2 -- m/s over the plan's end speed
VEH.NONE_CAP_HOLD = 1 -- m/s over the speed at the cap's start
VEH.NONE_CAP_RENEW = 100 -- m
function VEH.passNoneCap(pr, v, plan, choice, way)
  local ps = st.pass
  local own = ps.noneCaps
  if choice == "none" and (way == "stop" or way == "a") and num(plan.vEnd) then
    ps.noneV = ps.noneV or v + VEH.NONE_CAP_HOLD
    local vC = max(plan.vEnd + VEH.NONE_CAP_DV, ps.noneV)
    local cp = own and st.passCaps == own and own[1]
    if cp and abs(cp[3] - vC) < 0.01 and pr.s < cp[2] - VEH.NONE_CAP_RENEW then return end
    ps.noneCaps = {{pr.s - 50, pr.s + 250, vC}}
    st.passCaps, st.profDirty = ps.noneCaps, true
  elseif own or ps.noneV then
    -- (the way "guard", or the choice is not "none" any more)
    ps.noneCaps, ps.noneV = nil, nil
    if own and st.passCaps == own then st.passCaps, st.profDirty = nil, true end
  end
end

-- A confirmed obstacle's approach (0.4.10 E, finding 39d: an obstacle
-- confirmed 66 m ahead at 10 m/s, its evade rejected no_gap; the profile's
-- forward pass labelled the car's sample "none", the car accelerated to
-- 24 m/s, the full brake tied to the label came at 36 m and a wheel-load dip
-- took the last metres). Whatever the profile says: the speed from which the
-- car still stops at the stop point with OBS_STOP_SHARE of the stopping
-- capability after a reaction allowance, v t + v^2 / (2 a) = room - margin.
VEH.OBS_REACT = EVR.REACT -- s: the reaction allowance -- learnable (L2b)
VEH.OBS_MARGIN = 0.5 -- m short of the stop point -- learnable (L2b)
VEH.OBS_STOPPED_V = 0.3 -- m/s: the sample's "stood" (as PARK_SPEED)
VEH.OBS_LOST_S = 1 -- s without the obstacle before the open sample ends "lost" (a scan's flicker keeps it)
VEH.OBS_BAND = 0.5 -- m/s below the approach limit where its slope binds the feed-forward -- learnable (L2b)
VEH.OBS_BAND_OUT = 2 -- m/s below it (the car's speed and the plan's) before it lets go -- learnable (L2b)
VEH.OBS_SAME_M = 3 -- m: a new nearest id at most this beyond the last one's distance: the same situation
VEH.OBS_THR_HYST = 0.5 -- m/s below the approach limit before the throttle returns -- learnable (L2b)
VEH.OBS_SEEN_REV = 1 -- scan revisits (tRev) since the last hit: the obstacle is seen this scan

-- The approach limit (m/s) at room (m to the stop point) with the stopping capability aCap (m/s^2).
function VEH.obsApproach(room, aCap)
  local a = C.OBS_STOP_SHARE * aCap
  if not (a > 0) then return 0 end
  local at = a * VEH.OBS_REACT
  return -at + sqrt(at * at + 2 * a * max(0, room - VEH.OBS_MARGIN))
end

-- The speed the car is held to while the limit vLim (VEH.obsApproach) binds, and its
-- slope (m/s^2, the feed-forward): the limit along its own descent; a car above it (a late
-- confirmation) its own speed along the constant deceleration that stops it at the stop
-- point - the rate the room needs, up to the capability aCap (the profile's late ramp,
-- rebuildProfile: no harder braking than that, the full brake below takes the rest).
function VEH.obsTarget(room, aCap, v, vLim)
  if v > vLim then
    local r = max(room - VEH.OBS_MARGIN, 0.1)
    local vT = min(v, sqrt(2 * max(aCap, 0.1) * r))
    return vT, -vT * vT / (2 * r)
  end
  local a = C.OBS_STOP_SHARE * aCap
  return vLim, -a * max(v, 0) / (a * VEH.OBS_REACT + max(vLim, 0.1))
end

-- The full obstacle brake: the full stop from v needs the room to the stop point (E3 fix 2: the
-- reaction allowance belongs to the approach limit; with it the brake came 7.8 m early at 31 m/s).
function VEH.obsFullDue(v, room, aCap)
  return v * v / (2 * max(aCap, 0.1)) >= room
end

-- One logged sample per confirmed obstacle situation (event obstacle_sample,
-- learning-plan 2.7): the features at the confirmation, the evader's
-- decision, the approach (top speed, where the limit and the full brake
-- first acted, the closest distance) and the outcome (evaded / stopped /
-- contact; lost: the obstacle went without either; stood: the car stood
-- before the outcome). One line, at the first outcome (the obstacle park:
-- stopped); a new one only after the obstacle has gone.
function VEH.obsSampleStep(c, v)
  local ob, s = st.obstacle, st.obsSmp
  -- (E3 fix 5: a farther obstacle is now the nearest - the old one gone,
  -- its line ends "lost" and one opens for the next. A new id at or before
  -- the last one's distance takes the open line over: the stop it set only
  -- tightens - a wide box's face re-confirmed as another cluster 8 m nearer
  -- would split one stop in two; ids counts them)
  if s and ob and ob.id ~= s.id then
    if s.dLast and ob.d <= s.dLast + VEH.OBS_SAME_M then
      s.id, s.ids = ob.id, (s.ids or 1) + 1
    else
      VEH.obsSampleEnd(c, "lost")
      st.obsSmp, s = nil, nil
    end
  end
  if s and ob then s.dLast = ob.d end
  if s and not ob then
    s.goneT = s.goneT or st.t
    if s.sent or st.t - s.goneT >= VEH.OBS_LOST_S then
      VEH.obsSampleEnd(c, "lost")
      st.obsSmp = nil
    end
    return
  end
  if s then s.goneT = nil end
  if not ob or st.obsStopS == nil then return end
  if not s then
    s = {id = ob.id, t0 = st.t, d0 = ob.d, v0 = v, h = ob.h, lat = ob.lat, vMax = v, dMin = ob.d}
    st.obsSmp = s
  end
  if s.sent then return end
  s.vMax, s.dMin = max(s.vMax, v), min(s.dMin, ob.d)
  if st.obsFull and not s.dFull then s.dFull, s.vFull = ob.d, v end
  if st.obsV and v > st.obsV and not s.dCap then s.dCap, s.vCap = ob.d, v end
  -- (a stop that an evasion from standstill may still follow: the outcome comes at the park or the commit)
  if v < VEH.OBS_STOPPED_V then s.stood = true end
end

-- An evader decision (its "start" or "reject" event f) into the open sample.
function VEH.obsSampleEvade(f)
  local s = st and st.obsSmp
  -- (an overtake's decisions are no obstacle's: f.src "pass")
  if not s or s.sent or f.src == "pass" or (f.phase ~= "start" and f.phase ~= "reject") then return end
  s.evade, s.why = f.phase, type(f.reason) == "string" and f.reason or nil
  if f.phase == "reject" then s.rejects = (s.rejects or 0) + 1 end
end

-- The open sample's line with its outcome (once).
function VEH.obsSampleEnd(c, outcome)
  local s = st and st.obsSmp
  if not s or s.sent then return end
  s.sent = true
  local ob = st.obstacle
  if ob and ob.id ~= s.id then ob = nil end -- (another obstacle's distance is not this one's end)
  local function r2(x) return num(x) and round2(x) or nil end
  c.send("obstacle_sample", st.runId, {outcome = outcome, d0 = r2(s.d0), v0 = r2(s.v0), h = r2(s.h),
    lat = r2(s.lat), ids = s.ids, evade = s.evade, why = s.why, rejects = s.rejects, v_max = r2(s.vMax),
    d_cap = r2(s.dCap), v_cap = r2(s.vCap), d_full = r2(s.dFull), v_full = r2(s.vFull), d_min = r2(s.dMin),
    d_end = ob and r2(ob.d) or nil, t = r2(st.t - s.t0), stop_a = st.lim and r2(st.lim.stop) or nil,
    stood = s.stood and 1 or nil, react = VEH.OBS_REACT, margin = VEH.OBS_MARGIN})
end

-- s on path `from` moved onto path `to` through its world point (beyond
-- from's end: as many metres beyond to's, as setDrive's goal).
function VEH.remapS(from, to, s)
  if s >= from.length then return s - from.length + to.length end
  local p = P.pointAt(from, max(s, 0))
  return P.project(to, p.x, p.y, nil, p.z).s
end

-- (q159) A confirmed obstacle that is lost within OBS_GHOST_D of the front keeps its stop as a
-- "ghost" for OBS_GHOST_S while its place is still ahead and within the car's width + OBS_GHOST_LAT of
-- the path. A line change (an aim jump of ~1.4 m) can move a cluster at the scan corridor's edge out of
-- the corridor: it expires after 1 s without a hit, the stop went, the car sped up toward it (log
-- 170757, ge_t 164-167, v 10 -> 20 into the obstacle). The ghost ends with the time, with the front
-- passing it, with a lateral clearance beyond the width, and never starts for a cluster the evader skips
-- (the obstacle being passed or already passed). Returns the ghost's stop point (rear axle s) or nil.
VEH.OBS_GHOST_S = 2.5 -- s the stop of a lost confirmed obstacle stays
VEH.OBS_GHOST_D = 60 -- m: the front's distance at the loss within which a ghost starts
VEH.OBS_GHOST_LAT = 0.5 -- m beyond the car's half width: the lateral reach of the ghost
VEH.OBS_GHOST_REBUILD = 0.5 -- s after a ghost ends without a park at the old profile end
-- (q159 review) A farther obstacle that becomes the nearest does not end the ghost of a nearer one lost from the
-- scan: obstacleStep keeps the nearer stop. The same obstacle (its id) or one at the ghost's place ends it.
function VEH.obsGhost(obs, pr, skip)
  local last = st.obsLast
  st.obsLast = nil
  if obs then
    local d = num(obs.d) and obs.d or math.huge
    st.obsLast = d <= VEH.OBS_GHOST_D and num(obs.x) and num(obs.y) and num(obs.s)
      and {id = obs.id, x = obs.x, y = obs.y, z = obs.z, off = obs.s - d - pr.s} or nil
  end
  if last and not st.obsGhost and not (skip and skip({id = last.id, x = last.x, y = last.y})) then
    last.t0 = st.t
    st.obsGhost = last
  end
  local g = st.obsGhost
  if not g or not st.path then return nil end
  local pq = P.project(st.path, g.x, g.y, nil, g.z)
  local beyond = not obs or (obs.id ~= g.id and num(obs.s) and pq and num(pq.s) and obs.s > pq.s + OBSTACLE_MOVE)
  if beyond and st.t - g.t0 <= VEH.OBS_GHOST_S and pq and num(pq.s) and num(pq.lat)
    and abs(pq.lat) <= halfWidth() + VEH.OBS_GHOST_LAT and pq.s - g.off - pr.s > 0 then
    return pq.s - g.off - OBSTACLE_GAP
  end
  st.obsGhost, st.obsGhostEnd = nil, st.t -- (the drive loop's park waits for the profile beyond it)
  return nil
end

-- The rear axle's stop point for the nearest confirmed obstacle (pr: the
-- rear axle on the path, obs.d: the car's front to the obstacle).
local function obstacleStep(r, c, pr)
  local ob = OB()
  local ev = st.ev
  local skip = ev and function(cl) return EVR.skips(ev, cl) end or nil
  local skipHit = ev and function(h) return EVR.skipsHit(ev, h) end or nil
  -- The reach is sized with the normal braking (gentle stops within the cap),
  -- at most the stopping capability: radarMax's speed guarantee (stopCap, the
  -- capped reach) holds only when the scan really reaches that far (0.4.5 PF
  -- fix 1: a car without ABS, stopCap 2.61 under limit(), confirmed a box at
  -- 237 m at 37 m/s, its stop needs 262 m), with radarMax's margin (fix 1b).
  local obs = ob and ob.tick(r.id, c, min(limit(), C.OBS_STOP_SHARE * stopCap()), skip, skipHit) or nil
  local lim = ob and ob.limits(r.id) or nil
  if st.scanOn then radarStep(c, lim) end
  -- A failed scan answers nil from then on: the last confirmed obstacle's
  -- stop stays (stale, so it only ever lowers the speed; the run stops).
  if lim and lim.failed then return end
  -- (fix round A 7) a pole in the line's widened band: an edge record, a narrower line
  if obs then VEH.poleStep(obs) end
  local stopS = VEH.obsGhost(obs, pr, skip) -- (q159: nil unless a nearer lost obstacle's ghost holds)
  if obs then
    local obsS = pr.s + obs.d - OBSTACLE_GAP
    stopS = stopS and min(stopS, obsS) or obsS
  end
  -- (E3 fix 2) the scan hit it within its last revisit (nil age, an older scan: seen)
  if obs then
    st.obsSeen = not (num(obs.age) and lim and num(lim.tRev) and obs.age > VEH.OBS_SEEN_REV * lim.tRev)
  else
    st.obsSeen = nil
  end
  local old = st.obsStopS
  if (stopS == nil) ~= (old == nil) or (stopS and abs(stopS - old) > OBSTACLE_MOVE) then
    st.obsStopS, st.profDirty = stopS, true
  end
  st.obstacle = obs
end

-- The heading check of lostControl (0.4.3 5c-A): the car's heading (fx, fy)
-- more than LOST_HEADING off every tangent of path over a stretch of
-- +-max(HEADING_REACH, HEADING_T s of travel at v) around its projection pr
-- (pr.s, pr.i), not just the one under the car: through a 90 deg corner
-- the tangent turns within metres, and a car on its line (case 2 of
-- v0.4.3-diag-junction.md: heading 57 deg vs the outgoing -14) was stopped.
-- True = off all of them (a heading loss); a path without samples: the
-- projection's tangent alone.
VEH.HEADING_REACH = 6 -- m
VEH.HEADING_T = 0.3 -- s
function VEH.headingLost(path, pr, fx, fy, v)
  local cosMax = math.cos(LOST_HEADING)
  if fx * pr.tx + fy * pr.ty >= cosMax then return false end
  local pts, n = path and path.pts, path and path.n
  if not (pts and n and pr.i and pts[pr.i]) then return true end
  local reach = max(VEH.HEADING_REACH, VEH.HEADING_T * (num(v) and v or 0))
  for dir = -1, 1, 2 do
    local i = dir < 0 and pr.i or pr.i + 1
    while i >= 1 and i <= n and abs(pts[i].s - pr.s) <= reach do
      local q = pts[i]
      if num(q.tx) and num(q.ty) and fx * q.tx + fy * q.ty >= cosMax then return false end
      i = i + dir
    end
  end
  return true
end

-- The off-road check stops a car immediately beyond OFFROAD_FAR.
-- Outside a pass or evasion, loose surfaces also have a shorter hold
-- and a closer immediate stop threshold. Otherwise the car must hold for
-- OFFROAD_HOLD and still hold on a newer GE window (st.seq) than the one it
-- began on: one window whose half-width at the car came out too narrow (a
-- lawn / asphalt boundary; hw ~1.5 m between windows of hw 4) stopped a car
-- on the asphalt. OFFROAD_HOLD_MAX on any window ends a car that stays
-- beyond while no window comes. The hold counts the time
-- beyond (h.acc; a gap between calls counts at most OFFROAD_DT_MAX) and
-- ends only when the car stays within OFFROAD_HOLD across a newer window
-- than the one it came back on, or OFFROAD_HOLD_MAX on any: windows
-- flickering narrow / wide every 0.5 s no longer restart it on each wide one.
VEH.OFFROAD_FAR = 4 -- m beyond hw + OFFROAD_MARGIN
VEH.OFFROAD_HOLD = 0.5 -- s
VEH.OFFROAD_HOLD_MAX = 1.5 -- s
VEH.OFFROAD_DT_MAX = 0.25 -- s
VEH.OFFROAD_LOOSE_NOW = 0.75 -- m beyond the off-road limit
VEH.OFFROAD_LOOSE_HOLD = 0.25 -- s
VEH.OFFROAD_PROJECTION_SLACK = 25 -- m beyond the ordinary far-off-road threshold
VEH.WINDOW_FRAME_SLACK = 100 -- m: allow for travel past a window end

function VEH.roadProjectionOk(pr, dev)
  if not (num(pr.hw) and num(pr.lat) and num(dev)) then return false end
  local lim = pr.hw + OFFROAD_MARGIN + VEH.OFFROAD_FAR + VEH.OFFROAD_PROJECTION_SLACK
  return abs(pr.lat) <= lim and abs(pr.lat + dev) <= lim
end

function VEH.projectionOk(pr)
  return VEH.roadProjectionOk(pr, 0) and num(pr.dist)
    and pr.dist <= max(pr.hw, abs(pr.lat)) + VEH.WINDOW_FRAME_SLACK
end

function VEH.tickProjection(k)
  local hint = st.hint
  local pr = project(k)
  if not st.man and hint and not VEH.projectionOk(pr) then
    st.hint = nil
    pr = project(k) -- the nearest segment may be outside the hinted search
  end
  return pr
end

-- Earth can move the world origin between the car's pose and its GE
-- window (_095313: a 15 km jump in position with steady speed and heading).
-- Until a projection is usable again, brake without steering at the old
-- geometry. Keep the off-road hold's evidence, but do not count this gap.
function VEH.projectionHold(c, k, stopping)
  st.hint, st.winHint = nil, nil
  st.aimBlend = nil
  if st.offHold then st.offHold.lastT, st.offHold.inT = nil, nil end
  if stopping and k.speed < PARK_SPEED then return "park", "stopped" end
  if not stopping and st.scanOn and st.scanLim and st.scanLim.failed then return "stop", "scan_failed" end
  if not stopping and k.speed >= CHECK_SPEED and VEH.slipLost(k, st.geo) then return "stop", "lost_control" end
  local brk = slipLimit(1, k.speed, num(c.simDt) and c.simDt or 0)
  local thr, brake, pb = C.gate(0, brk, electric("smoothShiftLogicAV") or 0, k.speed)
  if st.bo then
    VEH.boStop(c, nil, "window_frame")
    local mode = VEH.boGmode()
    thr, brake = VEH.boPedals(mode ~= "own" and mode ~= "auto", electric("gearIndex"), 0, brake)
  end
  write({steering = 0, throttle = thr, brake = brake, parkingbrake = pb})
  VEH.maneuverSample(c, k)
  return nil
end
-- The class of the wheels' contact for it: "loose" when any surface in
-- contact is loose (with that surface), else the main surface's class.
function VEH.offRoadSurf()
  local lrn, surfs, main = LRN(), nil, nil
  if lrn and lrn.contactSurfaces then surfs, main = lrn.contactSurfaces(st.runId) end
  if type(surfs) == "table" then
    for i = 1, #surfs do
      if L.surfaceClass(surfs[i]) == "loose" then return "loose", surfs[i] end
    end
  end
  return L.surfaceClass(main), main
end
-- Both corridors use the same hold across windows and brief returns inside.
function VEH.offRoadHold(over, pr, dev, man)
  local h = st.offHold
  if not (over > 0) then
    if h then
      h.lastT = nil
      if not h.inT then
        h.inT, h.inSeq = st.t, st.seq
      elseif st.t - h.inT >= VEH.OFFROAD_HOLD_MAX or st.t - h.inT >= VEH.OFFROAD_HOLD and st.seq ~= h.inSeq then
        st.offHold = nil
      end
    end
    return false
  end
  if not h then
    h = {t = st.t, seq = st.seq, acc = 0}
    st.offHold = h
  elseif h.lastT then
    h.acc = h.acc + math.min(math.max(st.t - h.lastT, 0), VEH.OFFROAD_DT_MAX)
  end
  h.lastT, h.inT, h.inSeq = st.t, nil, nil
  local cls, surf = VEH.offRoadSurf()
  local held = h.acc
  local by
  if over > VEH.OFFROAD_FAR then
    by = "far"
  -- (a pass or evasion skims the loose shoulder for the ordinary hold; far onto it stops at once)
  elseif cls == "loose" and (over > VEH.OFFROAD_LOOSE_NOW or (not man and held >= VEH.OFFROAD_LOOSE_HOLD)) then
    by = "now"
  elseif held >= VEH.OFFROAD_HOLD and (st.seq ~= h.seq or held >= VEH.OFFROAD_HOLD_MAX) then
    by = "held"
  else
    return false
  end
  st.stopInfo = {lat = round2(pr.lat), dev = round2(dev), hw = round2(pr.hw), win = st.seq, win0 = h.seq,
    surf = type(surf) == "string" and surf or nil, surf_class = cls, off_by = by, held = round2(held), man = man}
  return true
end

function VEH.offRoadPlain(pr)
  local dev = devAt(st.path, pr)
  if not VEH.roadProjectionOk(pr, dev) then
    if st.offHold then st.offHold.lastT, st.offHold.inT = nil, nil end
    return false
  end
  local o = pr.lat + dev
  -- (q115) a lane line on the paved outer shoulder: the shoulder's edge
  local q = st.path.pts[pr.i]
  local sh = q and q.lsh and (o > 0) == (st.rhd ~= true) and q.lsh or 0
  local over = abs(o) - (max(pr.hw, VEH.turnOn(pr) or 0, sh) + OFFROAD_MARGIN)
  -- (a wide turn's probed band, 0.4.5 PG: its own room, the body inside it)
  local b = over > 0 and VEH.turnBandAt(st.path, pr)
  if b then
    local hw = halfWidth()
    if o >= b.tbL + hw - OFFROAD_MARGIN and o <= b.tbR - hw + OFFROAD_MARGIN then over = 0 end
  end
  return VEH.offRoadHold(over, pr, dev)
end

-- The sideslip check (PE fix 4, log _230625): the slip angle at the rear
-- axle (as slideWeight's betaR: C.lateralAt at geo.rear), not at the
-- reference node. The ref node sits ~2.2 m ahead of the rear axle, so in a
-- tight turn (k = r / u above tan(25 deg) / 2.2 ~ 0.21 1/m) its lateral speed
-- alone made 25 deg while the rear axle slipped 0.5-2 deg: two sharp gravel
-- junctions at 3.1-3.6 m/s and full lock stopped lost_control. True = beyond
-- LOST_BETA.
function VEH.slipLost(k, geo)
  local w = C.lateralAt(k.w, k.r, geo and geo.rear or 0)
  return abs(atan2(w, abs(k.u))) > LOST_BETA
end

function VEH.headingFault(k, pr)
  if not VEH.headingLost(st.path, pr, k.fx, k.fy, k.speed) then return false end
  local before = st.headingBefore
  if not before or st.t - before.t > 1 or abs(k.r) > 0.5 or k.u < 0 then return true end
  local rearSlip = C.lateralAt(k.w, k.r, st.geo.rear)
  if abs(atan2(rearSlip, abs(k.u))) > math.rad(5) then return true end
  local old = P.project(before.path, k.rx, k.ry, nil, k.z)
  return not VEH.projectionOk(old) or old.dist > old.hw or VEH.headingLost(before.path, old, k.fx, k.fy, k.speed)
end

-- Loss of control (sideslip or heading far from the route) or off the road.
local function lostControl(k, pr)
  st.stopInfo = nil
  if k.speed < CHECK_SPEED then return nil end
  if VEH.slipLost(k, st.geo) then return "lost_control" end
  -- a profiling move leaves its path on purpose (M1); fearless_vprofile checks its area
  if st.man then return nil end
  if VEH.headingFault(k, pr) then return "lost_control" end
  local rec = active()
  if rec then
    -- In road coordinates: the corridor widens by the shoulder the
    -- validated driving path takes where the car is (its offset from the
    -- raw route: on an accepted strip, beyond hw).
    local pw = P.project(st.win, k.rx, k.ry, nil, k.z)
    local dw = devAt(st.win, pw)
    local dev = devAt(st.path, pr)
    if VEH.roadProjectionOk(pw, dw) and VEH.roadProjectionOk(pr, dev) then
      local over = EVR.offRoadOver(pw.lat + dw, pw.hw, dev, OFFROAD_MARGIN)
      if VEH.offRoadHold(over, pw, dw, true) then return "off_road" end
    elseif st.offHold then
      st.offHold.lastT, st.offHold.inT = nil, nil
    end
  elseif VEH.offRoadPlain(pr) then
    return "off_road"
  end
  return nil
end

-- The car's body centre and half-length for fearless_vtraffic.
local function trafficEgo(k)
  local d = st.dims
  local mode = st.laneMode or "full"
  if not d then return {x = k.x, y = k.y, z = k.z, mode = mode} end
  local off = (d.front - d.rear) / 2
  return {x = k.rx + k.fx * off, y = k.ry + k.fy * off, z = k.z, halfLen = (d.front + d.rear) / 2, mode = mode}
end

VEH.RECOVER_HOLD = 0.6
VEH.RECOVER_WINDOW = 60
VEH.RECOVER_MAX = 2

function VEH.recover(c, k)
  if st.stopReason ~= "lost_control" or not st.recovery or c.watchdog() then return "park", "stopped" end
  local recovery = st.recovery
  local damage = VEH.damageNow()
  if damage and recovery.damage and damage > recovery.damage then return "park", "stopped" end
  if not recovery.still then recovery.still = st.t end
  if st.t - recovery.still < VEH.RECOVER_HOLD then return nil end
  local tries = st.recoveries or {}
  while tries[1] and st.t - tries[1] >= VEH.RECOVER_WINDOW do table.remove(tries, 1) end
  if #tries >= VEH.RECOVER_MAX then return "park", "stopped" end
  local win = st.win
  local pr = P.project(win, k.rx, k.ry, nil, k.z)
  if abs(k.r) > 0.5 or not VEH.projectionOk(pr) or abs(pr.lat + devAt(win, pr)) > pr.hw
    or VEH.headingLost(win, pr, k.fx, k.fy, k.speed) then return "park", "stopped" end
  local path = buildWindow(win.srcPts, c, true)
  if not path then return "park", "stopped" end
  local start = P.project(path, k.rx, k.ry, nil, k.z)
  if start.dist > 1 or VEH.headingLost(path, start, k.fx, k.fy, k.speed) then return "park", "stopped" end
  if st.ev then
    EVR.abort(st.ev, {seq = st.seq}, evadeIo(c), "recover")
    st.ev = EVR.new()
  end
  st.prof, st.profV0, st.offHold, st.headingBefore = nil, nil, nil, nil
  st.esc = nil -- (q140 review) a recovered run waits anew
  st.long, st.win, st.winHint = C.newLong(), path, nil
  setDrive(path, c, "recover")
  st.mode, st.stopReason, st.recovery = "drive", nil, nil
  if st.traffic then
    VEH.leadStep(c, k, start)
    VEH.crossStep(c, k, start)
  end
  tries[#tries + 1], st.recoveries = st.t, tries
  return "recover", #tries
end

function VEH.tick(r, c)
  if c.mode ~= "disabled" then return "foreign" end
  if not st or st.runId ~= r.id then return "handover", "driver_lost" end
  local stopping = r.state == "stopping"
  local a, why
  if not stopping then
    if c.watchdog() then return "stop", "watchdog" end
    a, why = c.crash(r)
    if a then
      -- (q131 review F5) a run-stopping crash is the open encounter's crash (its summary is sent at the run end)
      if st.enc then st.enc.crash = true end
      VEH.obsSampleEnd(c, "contact")
      VEH.knobCrash(c)
      return a, why
    end
  end
  a, why = c.reverse(r)
  if a then return a, why end
  local k = kinematics()
  if not k then return "handover", "no_kinematics" end
  st.t = st.t + (num(c.simDt) and c.simDt or 0)
  VEH.escMotion(k) -- (q140) the escalation's own standstill clock, whatever owns the standing car (before any early return)
  local fresh = false
  if VT() then st.traffic, fresh = VEH.measure(c.cost, "traffic", VT().tick, r.id, c, trafficEgo(k)) end
  VEH.paceStep() -- (q103 phase 3) the calm side's road pace, 1 Hz
  VEH.picStep(c, k, fresh) -- (a bad picture's cap and guard rounds, 0.4.4 P6)
  local pr = st.path and st.mode ~= "stop_straight" and VEH.tickProjection(k) or nil
  local crawl = VEH.crawlOn() -- (q107: no new pass, evasion or window takes its line)
  if not stopping and st.lockRebuild then
    -- (q107) Use the measured limit before planning the pull-away.
    st.lockRebuild = nil
    if st.edgeRun and st.path == st.win and rebuildWindow(c, pr) then pr = project(k) end
  end
  if pr and not st.man and not VEH.projectionOk(pr) then return VEH.projectionHold(c, k, stopping) end
  if pr then VEH.measure(c.cost, "obstacle", obstacleStep, r, c, pr) end
  if pr and fresh and st.traffic then
    VEH.measure(c.cost, "lane_pass", VEH.leadStep, c, k, pr)
    VEH.measure(c.cost, "lane_pass", VEH.crossStep, c, k, pr)
    if not stopping and st.mode == "drive" and st.win and st.dims then VEH.measure(c.cost, "lane_pass", VEH.standStep, c, k) end
    -- (a stop keeps the path it started on)
    if not stopping and st.mode == "drive" and VEH.measure(c.cost, "lane_pass", VEH.laneStep, c, k, pr) then pr = project(k) end
    if not stopping and st.mode == "drive" and not crawl and VEH.measure(c.cost, "lane_pass", VEH.parkRound, c, k, pr) then pr = project(k) end
    -- (a back-off holds the pass planner: no forward plan from its near-zero speed)
    if not stopping and st.mode == "drive" and not crawl and not VEH.boHold()
      and VEH.measure(c.cost, "lane_pass", VEH.passRound, c, k, pr) then pr = project(k) end
  elseif pr and not stopping and st.mode == "drive" then
    VEH.measure(c.cost, "lane_pass", VEH.passPicture, c, k, pr)
    if VEH.measure(c.cost, "lane_pass", VEH.passGround, c, k, pr) then pr = project(k) end
    if st.ev and VEH.measure(c.cost, "lane_pass", VEH.resPicture, c, k, pr) then pr = project(k) end
  end
  if pr and not stopping and st.mode == "drive" then
    if st.ev then VEH.measure(c.cost, "lane_pass", VEH.parkFrame, k, c) else VEH.winWant(c, nil, max(k.u, 0)) end
  end
  -- The speed relies on the scan: without it the run stops.
  if not stopping and st.scanOn and st.scanLim and st.scanLim.failed then return "stop", "scan_failed" end
  if pr and st.ev and not stopping and st.mode == "drive" and not crawl and not VEH.boHold() and VEH.measure(c.cost, "evasion", evasionStep, c, k, pr) then
    pr = project(k) -- the driving path changed
  end
  VEH.standMeasure(c, k)
  VEH.sqOffStep()
  st.frozen = r.profileFrozen == true
  if pr and not stopping and st.mode == "drive" and not crawl and VEH.measure(c.cost, "edge", edgeStep, c, k, pr) then
    pr = project(k) -- the window was rebuilt
  end
  if pr and not stopping and st.mode == "drive" and VEH.measure(c.cost, "turn", VEH.turnStep, c, k, pr, rebuildWindow) then pr = project(k) end
  if pr and not stopping and st.mode == "drive" and VEH.measure(c.cost, "turn", VEH.cornerWaitStep, c, k, pr)
    and VEH.measure(c.cost, "turn", VEH.laneRebuild, c, pr) then
    pr = project(k)
  end
  if pr and not st.man and not VEH.projectionOk(pr) then return VEH.projectionHold(c, k, stopping) end
  if stopping then
    if k.speed < PARK_SPEED then
      if r.recoverCancelled then return "park", "stopped" end
      local action, detail = VEH.recover(c, k)
      if action then return action, detail end
    elseif st.recovery then
      st.recovery.still = nil
    end
  elseif st.mode ~= "calib" then
    local lost = lostControl(k, pr)
    if lost then -- beginStop writes the first stop frame at once
      r.stopInfo = st.stopInfo -- (fearless_vdrive adds it to the stopping event)
      return "stop", lost
    end
    if st.turnEnd then return "park", "turn_room" end
    if st.traffic and pr and VEH.waitStep(c, k, pr) then
      -- TRAFFIC_WAIT: held by a car, the run neither parks nor ends
    elseif k.speed < PARK_SPEED and st.prof and pr.s >= st.prof.endS - END_REACH then
      if st.turnHold then
        -- a turn's probe (or its accepted arc's rebuild) holds the car
        -- still before it (VEH.turnStep, 0.4.5 PG): no park meanwhile
      elseif st.obsStopS and st.obsStopS <= st.prof.endS + OBSTACLE_MOVE then
        -- an open evasion decision holds the car still for a while (it may
        -- pass from standstill: fearless/evader DECIDE_HOLD)
        -- (q159 review) a lost obstacle's ghost holds the car until it ends, it never parks the run
        if not st.obsGhost and not EVR.holds(st.ev) then VEH.obsSampleEnd(c, "stopped") return "park", "obstacle" end
      elseif st.obsGhostEnd and st.t - st.obsGhostEnd < VEH.OBS_GHOST_REBUILD then
        -- (q159 review) a ghost that just ended left the profile's end at its stop: the rebuild beyond it comes first
      elseif not st.man then -- a profiling move ends itself (fearless_vprofile)
        return "park", st.goalS and "arrived" or "path_end"
      end
    end
  end
  VEH.oppStep(c, k) -- (L1: the opposing-lane log, measurement only)
  VEH.passDecisionFlush(c)
  VEH.measure(c.cost, "drive", driveStep, c, k, c.simDt, r)
  return nil
end

function M.tick(r, c)
  if st and st.levelPend and not st.pass then VEH.levelApply(c, st.levelPend) end
  if c.cost then c.cost.situation = VEH.situation end
  return VEH.measure(c.cost, "own_tick", VEH.tick, r, c)
end

function M.beginStop(r, reason, c)
  if not st or st.runId ~= r.id then -- after a reload: no path
    if st then
      VEH.maneuverClose(c)
      VEH.passDecisionRunEnd(c)
    end
    st = newState(r, nil, nil)
    st.passageOf, st.geo.centreLat = VEH.passage, M.centreLat()
    st.turnCapsOf = VEH.turnCaps
  end
  local k = kinematics()
  local pr = st.path and k and not STRAIGHT_STOPS[reason] and VEH.tickProjection(k) or nil
  if not pr or (not st.man and not VEH.projectionOk(pr)) then
    st.mode = "stop_straight"
  else
    st.mode = "stop_follow"
    local v = max(k.u, 0)
    local a = STOP_SHARE * limit()
    st.stopA = nil
    if reason == "scan_failed" then
      -- Nothing beyond the last scanned reach was checked: stop within it
      -- (radarMax's speed fits it with at most the emergency braking).
      local room = max(1, (st.scanReach or 0) - OBSTACLE_GAP - 1)
      a = min(stopCap(), max(limit(), v * v / (2 * room)))
      st.stopA = a
    end
    st.stopS = pr.s + v * v / (2 * a) + 1
    st.profDirty = true
  end
  st.stopReason = reason
  if reason == "lost_control" and st.win and st.win.srcPts and not (st.man or active() or st.pass or st.bo) then
    st.recovery = {damage = VEH.damageNow()}
  else
    st.recovery = nil
  end
  st.aimBlend = nil
  VEH.standClose(c, reason == "crash" and "contact" or "aborted", reason)
  if st.bend then pcall(VEH.bendClose, c, "mode") end
  if st.bendOver then pcall(VEH.bendOverEnd, c, "mode") end
  if k then VEH.measure(c.cost, "drive", driveStep, c, k, 0) end
end

function M.stopped(r, c)
  -- the run's line summary (docs/v0.3.6-line-plan.md 4)
  if st and st.runId == r.id and st.edgeRun and c and c.send then
    local run = st.edgeRun
    c.send("line_summary", r.id, {edge_bad = st.edgeMap.bad, dev_max = round2(st.devMax or 0),
      edge_m_l = round2(run.extra.left), edge_m_r = round2(run.extra.right), rebuilds = run.rebuilds,
      edge_anchor = run.inAnchor or 0, line = st.lineNow})
  end
  -- (L1, Codex review E) the envelope's last samples (powerStep saves at most every POWER_SAVE_T s)
  -- into the profile right before the run's final profile goes out (fearless_vlearn's finish)
  if type(r) == "table" and type(r.profile) == "table" then pcall(VEH.powerSave, r.profile) end
  -- The learning finish clears the run's last contact before the bend is sent.
  if st and st.runId == r.id and st.bend and (VEH.powerEnv or st.power) then
    local ok, surf = pcall(VEH.powerSurf)
    if ok then st.bend.powerSurf = surf end
  end
  if LRN() then
    LRN().finish(r.id, c, {profile = r.profile, frozen = r.profileFrozen,
      why = st and st.runId == r.id and st.stopReason or nil})
  end
  -- a back-off cut off by the run's end (fearless_vdrive takes the car out of R)
  if st and st.runId == r.id and st.bo and c and c.send then
    pcall(VEH.boStop, c, nil, "run_end")
  end
  if st and st.runId == r.id then
    VEH.standClose(c, st.stopReason == "crash" and "contact" or "aborted", st.stopReason or "run_end")
    pcall(VEH.obsSampleEnd, c, "run_end") -- (E3 fix 5: an open obstacle sample)
    VEH.maneuverClose(c)
    pcall(VEH.meetSampleFlush, c)
    pcall(VEH.oppEnd, c)
    pcall(VEH.passDecisionRunEnd, c)
    pcall(VEH.bendEnd, c)
    if st.bendOver then pcall(VEH.bendOverEnd, c, "run_end") end
    -- (D fix 9) the open turn samples (a crash mid-turn ends the run)
    if c and c.send then pcall(VEH.turnFlush, c) end
  end
  if VG() then VG().finish(r.id, c, {profile = r.profile}) end
  if st and st.runId == r.id then st = nil end
  if OB() then OB().finish(r.id, c) end
  if VT() then VT().finish(r.id, c) end
end

function M.reload(_, c)
  if c.aiMode() ~= "disabled" then return "foreign" end
  return "stop", "reload"
end

-- A window in the car's new Earth frame (_095313) must start a fresh line:
-- joining, anchoring or retaining the old geometry can keep it kilometres
-- away or carry a pass/ground probe into a different place.
function VEH.reframeWindow(r, c, seq, pts, goalDist, rhd, k)
  local raw = P.build(pts, {hw = PATH_HW, smoothIter = 0, smoothZIter = 0})
  if not raw or not VEH.projectionOk(P.project(raw, k.rx, k.ry, nil, k.z)) then return end
  st.hwMem = nil
  VEH.hwPrep(pts)

  if st.ev then
    EVR.abort(st.ev, {seq = st.seq}, evadeIo(c), "window_frame")
    st.ev = EVR.new()
  end
  local ob = OB()
  if ob then ob.reframe(r.id) end
  if st.bo then VEH.boStop(c, nil, "window_frame") end
  if st.reserve then VEH.resLog(c, "release", st.reserve, {why = "window_frame"}) end
  if st.pass then VEH.passLog(c, {phase = "abort", id = st.pass.plan.id, why = "window_frame"}) end
  VEH.standClose(c, "aborted", "window_frame")
  -- The new window has its own arc lengths, and the old sight and edge
  -- probes cannot certify geometry in the new frame.
  st.pending, st.reserve, st.resPend, st.passPend = nil, nil, nil, nil
  st.pass, st.passObs, st.passPlan, st.passCaps, st.passBack = nil, nil, nil, nil, nil
  st.passPrep, st.passSince, st.passWant, st.passKey = nil, nil, nil, nil
  st.standBack, st.standHoldS, st.sightS, st.sightDist, st.sightNow = nil, nil, nil, nil, nil
  st.pkObs, st.meetLane, st.laneL, st.laneMeet, st.laneCaps = nil, nil, nil, nil, nil
  st.lineGate, st.lateMeet, st.headingBefore = nil, nil, nil
  st.meetCap, st.meetGapHold, st.laneLead, st.laneSlow, st.zoneB = nil, nil, nil, nil, nil
  st.narrowStop, st.narrowCap, st.narrowSqueeze, st.narrowStripMark, st.narrowPassId = nil, nil, nil, nil, nil
  st.narrowSlow, st.narrowNoSlow = nil, nil
  st.turns, st.turnStopS, st.turnHold, st.turnEnd = nil, nil, nil, nil
  st.turnRetry, st.crawl = nil, nil
  st.cornerWait, st.cornerWaitS, st.cornerReb = nil, nil, nil
  st.crossStop, st.crossPrev = nil, nil
  st.lead, st.leadStopS, st.comfortV, st.gapLead = nil, nil, nil, nil
  st.vehBrake, st.guardStand, st.boShC = nil, nil, nil
  st.obsStopS, st.obstacle, st.boTrace = nil, nil, nil
  st.obsGhost, st.obsLast, st.obsGhostEnd = nil, nil, nil -- (q159)
  st.obsSmp, st.prof, st.profV0 = nil, nil, nil
  st.offHold, st.winEnd, st.traffic = nil, nil, nil
  st.lanePick, st.laneRoad, st.laneCars = nil, nil, nil -- (the pick's d and the cars' ds are of the old frame)
  if st.edgeMap then
    st.edgeMap, st.edgePts = EDGE.newMap({outer = true}), nil
    st.edgeRun.reported, st.edgeRun.buildTo = {}, st.odo or 0
  end
  if rhd ~= nil then st.rhd = rhd == true end

  st.buildSeq = seq
  local path = buildWindow(pts, c, nil, false, true)
  st.buildSeq = nil
  if not path or not VEH.projectionOk(P.project(path, k.rx, k.ry, nil, k.z)) then return end
  if VT() then VT().reframe(r.id, pts, st.rhd) end
  st.seq, st.win, st.winHint, st.goalW = seq, path, nil, validGoal(goalDist)
  -- The old and new points use different world frames after a rebase.
  VEH.maneuverClose(c)
  VEH.bendClose(c, "window_frame")
  setDrive(path)
end


-- GE's route window (docs/v0.3-plan.md 5.1): only a newer seq counts. A stop
-- keeps the path it started on.
function M.setPath(r, c, seq, pts, goalDist, lanes, rhd, junctions, mats, smats)
  if not st or st.runId ~= r.id or (r.state ~= "starting" and r.state ~= "driving") then return nil end
  if not num(seq) or seq <= st.seq then return nil end
  pts = WIN.unpack(pts) -- the car command's flat array (fearless/window)
  WIN.unpackLanes(pts, lanes) -- lane counts lf, lb (0.4.0 10.8; nil from an older GE)
  WIN.unpackJunctions(pts, junctions) -- junction points (0.4.0 10.5; nil: none known)
  MX.unpack(pts, mats) -- material extents mxL, mxR (L3a-2; nil from an older GE: no widening)
  MX.unpackShoulder(pts, smats) -- shoulder extents sxL, sxR (q136; nil: none, the pass room as without)
  MX.dropMedian(pts, rhd ~= nil and rhd == true or st.rhd == true) -- (q115: a pass never gets the median side's room)
  local k = not st.man and st.win and kinematics()
  if k then
    local old = P.project(st.win, k.rx, k.ry, nil, k.z)
    if not num(old.dist) or old.dist > old.hw + VEH.WINDOW_FRAME_SLACK then
      return VEH.reframeWindow(r, c, seq, pts, goalDist, rhd, k)
    end
  end
  if VEH.crawlOn() then -- (q107) the crawl keeps its line: taken at its end (VEH.crawlStep)
    st.crawl.next = {r = r, seq = seq, pts = pts, goalDist = goalDist, lanes = lanes, rhd = rhd, junctions = junctions,
      mats = mats, smats = smats}
    return nil
  end
  VEH.hwPrep(pts) -- the widths it lacks, from its neighbours and the run's memory (0.4.2 9a)
  local rec = active()
  -- the back part along the route the car came by (VEH.backJoin) and a
  -- sideways route jump faded into the driven route (VEH.routeFade; not
  -- while evading: consWindow takes GE's pts); the rebuilds take the faded
  -- pts from path.srcPts. Traffic is projected onto the same pts the window
  -- is built from: one frame for tr.d and the lane bounds (meet, guard,
  -- pass, cross; 0.4.2 review 2).
  if not rec then pts = VEH.routeFade(VEH.backJoin(pts)) end
  if VT() and type(pts) == "table" and #pts >= 2 then VT().setCentre(r.id, pts, rhd) end
  if rhd ~= nil then st.rhd = rhd == true end
  if rec then
    if type(pts) ~= "table" or #pts < 2 then
      c.sendError("own_path", "window has fewer than 2 points", r.id)
      return nil
    end
    st.seq = seq
    -- While evading: the window within the constraints, validated; else the
    -- driving path and its window are kept (never an unbounded line) and
    -- the newest window drives once the evasion ended (passed, back within the line mode's bounds).
    local w, why = consWindow(pts, c)
    if not w then
      keepLog(c, rec, why, seq)
      st.pending = {pts = pts, goalDist = goalDist}
      return nil
    end
    st.win, st.winHint, st.goalW, st.pending = w, nil, validGoal(goalDist), nil
    rec.rebuild = nil
    setDrive(w, c, "window")
    return nil
  end
  -- (the new window's id for the build's corner log: Codex review m3 of 0.4.7)
  st.buildSeq = seq
  local path, kept = buildWindow(pts, c, nil, true)
  st.buildSeq = nil
  if not path then
    c.sendError("own_path", "window has fewer than 2 points", r.id)
    return nil
  end
  st.seq = seq
  if kept then return nil end -- a failed line choice: the driving path stays (buildWindow)
  st.win, st.winHint, st.goalW = path, nil, validGoal(goalDist)
  setDrive(path, c, "window")
  return nil
end

-- (q103) The level changed mid-run: applied at once, or once the accepted pass (st.pass) ends: the pass keeps its
-- experiment and its level to its end (its dec rows and outcome log the level it started with). Applying it: the
-- experiments are on (above 100 %) with the new level's share and sight scales, or off; the candidates not yet
-- accepted are dropped (the pass wanted, its observation and plan, its near-pass window timer, the open decision before
-- its start, the open encounter, the model's per-car arm) and the lead
-- and flex draws and the meetings' records are drawn again.
function VEH.levelApply(c, L)
  local from = st.level
  -- the open decision before its start closes first: its dec_out carries the old level; the open encounter ends
  -- with it (its decisions were drawn under the old level)
  local dec = st.passDecision
  if dec and not dec.started and c then VEH.passDecisionClose(c, dec.did, "gone") end
  if st.enc and c then VEH.encEnd(c, st.enc, "level") end
  st.level, st.levelPend = L, nil
  st.profDirty = true -- (q103 phase 3) the calm side's limits change with the level
  -- (q103) a bend overshoot runs on only into a level that asks at least as much of it (a raise keeps its f)
  local nb = VEH.LV.of(L).bendOver
  if st.bendOver and not (nb and nb >= st.bendOver.f) then VEH.bendOverEnd(c, "level") end
  local spec = VEH.LV.of(L).explore
  if spec then
    local e = st.explore
    if not e then
      e = {p = 0, rng = st.rng or math.random}
      st.explore = e
    end
    e.p, e.optK, e.kMin, e.kMax = spec.p, spec.optK, spec.kMin, spec.kMax
    e.pass, e.passFlex, e.meetings = nil, {}, {}
  else
    st.explore = nil
  end
  st.passObs, st.passPlan, st.passSince, st.passWant, st.passPrep, st.passKey = nil, nil, nil, nil, nil, nil
  st.passPend, st.nearWin = nil, nil
  -- the model's per-car choice (its arm, "draw" included) and hold time: the next decision draws under the new level
  st.pmLeads, st.pmHold = nil, nil
  if c and c.send then c.send("level_apply", st.runId, {level = L, from = from}) end
end

function M.setLevel(r, c, value)
  local L = VEH.LV.valid(value)
  if not (st and st.runId == r.id and L) then return nil end
  if L == st.level then
    st.levelPend = nil
    return nil
  end
  if st.pass then
    st.levelPend = L
  else
    VEH.levelApply(c, L)
  end
  return nil
end

-- The menu's limit cap changed mid-run (the profile follows the new limit).
function M.setCap(r, _, value)
  local v = validCap(value)
  if st and st.runId == r.id and v then st.cap, st.profDirty = v, true end
  return nil
end

-- The profiling session's priors (fearless/maneuver p; docs/briefs/task-9.3-design.md
-- 2), read without a run: the steering gain (the profile's G0, else the
-- default from the steering lock), full lock at steer 1, the surface's mu,
-- the stopping capability and the accel limit at 10 m/s, the body's size.
function M.priors(profile)
  local geo = geometry()
  local _, g0 = PR.steerStart(profile, nil)
  if not num(g0) then g0 = defaultG0(geo.wheelbase) end
  local mu = surfaceMu()
  local aBrake = emergency()
  local aAccel = dirLimit({profile = type(profile) == "table" and profile or nil, mu = mu, cap = CAP_MAX,
    stop = aBrake}, "accel", 10)
  local w, len = DEFAULT_WIDTH, DEFAULT_LENGTH
  local okW, a = pcall(function() return G("obj"):getInitialWidth() end)
  if okW and num(a) and a > 0 then w = a end
  local okL, b = pcall(function() return G("obj"):getInitialLength() end)
  if okL and num(b) and b > 0 then len = b end
  return {g0 = g0, kappaMax = g0, aAccel = aAccel, aBrake = aBrake, carLen = len, carWidth = w, mu = mu,
    wheelbase = geo.wheelbase}
end

-- The body's lateral centre from the ref node (m, left +), measured once per
-- run: obj:getPosition() is the ref node, which sits off the car's lateral
-- centre on many cars. As scriptai.lua's getCenterPositionRelative: the box
-- centre's offset in the body frame [left, back, up], left = up x dir. A
-- constant body-frame offset, not a per-frame centre: roll and the body's
-- flex move the box centre sideways every frame (and a lost part moves it
-- for good), which would feed the line's tracking as noise. 0 (the ref node,
-- the old behaviour) without obj:getCenterPosition; at most M.CENTRE_MAX.
M.CENTRE_MAX = 1
function M.centreLat()
  local cx, cy, cz = vec("getCenterPosition")
  local px, py, pz = vec("getPosition")
  local fx, fy, fz = vec("getDirectionVector")
  if not (cx and px and fx) then return 0 end
  local ux, uy, uz = vec("getDirectionVectorUp")
  if not ux then ux, uy, uz = 0, 0, 1 end
  local lx, ly, lz = uy * fz - uz * fy, uz * fx - ux * fz, ux * fy - uy * fx
  local l = sqrt(lx * lx + ly * ly + lz * lz)
  if l < 1e-6 then return 0 end
  return clamp(((cx - px) * lx + (cy - py) * ly + (cz - pz) * lz) / l, -M.CENTRE_MAX, M.CENTRE_MAX)
end

-- The car's body and kinematics now without a run (fearless_vwatch, the
-- shadow log of manual driving): {k = kinematics (the body's lateral centre,
-- the rear axle rx, ry), dims = the body from the rear axle, geo}, or nil.
function M.body()
  local geo = geometry()
  geo.centreLat = M.centreLat()
  local k = kinematics(geo)
  if not k then return nil end
  return {k = k, dims = bodyDims(geo), geo = geo}
end

-- The stopping capability (m/s^2) the bold sight's hard minimum brakes with
-- (fearless_vwatch, the shadow verdict; 0.4.5 PC fix 4): a run's stopCap (its
-- learned deficit and the brakes' heat), else the same from now - the surface's
-- emergency braking less the brakes' heat (brakeThermalEfficiency) - as live.
function M.stopCap()
  if st then return stopCap() end
  local base = emergency()
  return min(base, max(STOP_CAP_MIN, base * brakeEfficiency()))
end

-- (0.4.7 pass-047 4) The shadowed manual driving's frame into the car's
-- full-throttle envelope (fearless_vwatch, VEH.powerManual; never during a
-- run): the "power" fields when a bin newly counts or moved, else nil.
function M.powerWatch(dt) return VEH.powerManual(dt) end
-- (L1, Codex review D) GE's "Forget this car's learning" (fearless_main forgetProfile, never while a run
-- drives): the car's envelope and its profile key go too, so the next run's powerLoad starts from the
-- fresh profile instead of skipping the load (same key) and saving the old envelope back into it.
-- (L1, Codex re-review) The envelope's pending samples into profile now
-- (fearless_vdrive's onSerialize: a Ctrl+R mid-run carries the profile as it
-- stands, and powerStep saves at most every POWER_SAVE_T s).
function M.powerFlush(profile)
  if type(profile) == "table" then pcall(VEH.powerSave, profile) end
end

function M.powerForget()
  VEH.powerEnv, VEH.powerKey = nil, nil
  VEH.powerSaved, VEH.powerSavedVer, VEH.powerSavedEnv = nil, nil, nil
  if st then st.power, st.powerLogged = nil, nil end
end
-- The pass's acceleration at v (VEH.passAccel on the car's envelope) for
-- fearless_vwatch's wish (aGrip: the grip estimate's, today's value).
function M.passAccel(v, aGrip) return VEH.passAccel(v, aGrip) end

-- For the log (plan fields) and the tests.
function M.plan() return st and st.plan end
function M.debugState() return st end
-- The traffic helpers' table (tests: its functions on a run's state).
function M.debugVeh() return VEH end
-- What fearless_vprofile reads each frame of a profiling move (nil without a run).
function M.maneuverState()
  if not st then return nil end
  return {mode = st.mode, G0 = st.G0, K = st.K, kStep = st.kStep, locking = st.locking == true,
    tcs = st.tcs.v < TCS_HOLD, recover = st.recover ~= nil, betaR = st.betaR,
    latErr = st.plan and st.plan.lat_err, stop = st.lim and st.lim.stop}
end
-- The limits the car would plan with now at speed v (tests: aBrake <= stopCap).
function M.debugLimits(v)
  if not st then return nil end
  return limitsAt(gripCtx(st.profile), v)
end
-- Whether a profile built with the context gBuilt rebuilds against the live context gLive at speed v
-- (limitsMoved; tests: the racing share's mode, 0.4.8 N3 fix).
function M.debugLimitsMoved(gLive, gBuilt, v)
  if not st then return nil end
  local pg = st.profG
  st.profG = gBuilt
  local moved, why = limitsMoved(gLive, limitsAt(gLive, v), v)
  st.profG = pg
  return moved, why
end

return M
