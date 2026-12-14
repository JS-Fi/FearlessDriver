-- (q158 case A) A slow car (about 1 m/s) in the left lane of a one-way two-lane road that drifts sideways into the
-- own (right) lane while another slow car holds the left lane ahead of it: the lane pick judged the drifting car
-- by its present offset (beside no lane of the way through: "skip"), the guard's skip hid it until 1.2 s away,
-- and past 35 degrees of velocity heading it became a "crossing" car and no lead. The own car at 35 m/s then
-- kept its speed (even sped up) towards it. It must stay a lead and be braked for in time.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local vown, newGame, step, startOwn, geState = H.vown, H.newGame, H.step, H.startOwn, H.geState

local min, max, cos, sin, huge, abs = math.min, math.max, math.cos, math.sin, math.huge, math.abs

local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

local function routeLine(game)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local DBG = os.getenv("XDBG") ~= nil

-- The own car at 35 m/s on a straight one-way road of two lanes (3.5 m each); car 801 230 m ahead in the left lane
-- at 1 m/s, its body turned from yaw0 to yaw1 (rad) over the drift, drifting into the own (right) lane from
-- DRIFT_T s on (DRIFT_S s to the lane's centre, 0.875 m/s); car 802 30 m beyond it in the left lane (no way
-- round). Returns the record: contact with 801 before it is NEAR m ahead, the frames within 150 .. NEAR m with
-- no lead at all, the speed at 150 m and just over 100 m.
local DRIFT_T, DRIFT_S, NEAR = 1, 4, 25
local function run(o)
  local game = newGame({segments = {{len = 1500}}, car = {speed = 35}, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = 3.5 end
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local edge = {drivability = 1, oneWay = true, lanes = "++", inNode = a, outNode = b}
      g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
    end
  end})
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line = routeLine(game)
  local tBase = game.t
  local car = {id = 801, path = line, s0 = game.car.y - line[1][2] + 230, speed = 1, offset = -1.75, len = 4.5,
    wid = 1.9, yaw = o.yaw0 or 0}
  local other = {id = 802, path = line, s0 = car.s0 + 30, speed = 1, offset = -1.75, len = 4.5, wid = 1.9}
  local F = FT.install(game, {car, other}, {clock = function() return game.t - tBase end})
  startOwn(game)
  local r = {game = game, noLead = 0}
  local t0 = game.t
  while game.t < t0 + 14 do
    step(game)
    local t = game.t - t0
    local k = min(max((t - DRIFT_T) / DRIFT_S, 0), 1) -- (0 .. 1: the drift's progress)
    car.offset = -1.75 + 3.5 * k
    car.vlat = k > 0 and k < 1 and 3.5 / DRIFT_S or 0
    car.yaw = (o.yaw0 or 0) + ((o.yaw1 or o.yaw0 or 0) - (o.yaw0 or 0)) * k
    local gap = car.last and (car.last.y - game.car.y) or huge
    local v = FC.speed(game.car)
    local st = vown(game).debugState()
    for _, id in ipairs(FT.touching(F, ownBox(game))) do
      r.hitAny = r.hitAny or string.format("contact with %d at t %.2f", id, t)
      if id == 801 and gap > 0 and not r.hit then r.hit = string.format("contact at t %.2f, v %.1f, gap %.1f", t, v, gap) end
    end
    -- (q166: the closest the own body gets sideways to 801 while its centre is still ahead and within 12 m)
    if gap > 0 and gap < 12 and car.last then
      local lat = abs(car.last.x - game.car.x)
      if not r.minLat or lat < r.minLat then r.minLat, r.minLatT = lat, t end
    end
    if gap < 150 and gap > NEAR and st then
      if not (st.lead and st.lead.id) then r.noLead = r.noLead + 1 end
      r.v150 = r.v150 or v
      if gap > 100 then r.v100 = v end
    end
    if DBG and st and t >= (r.dbgT or 0) then
      r.dbgT = t + 0.5
      local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[801]
      io.write(string.format("t %.1f gap %.0f v %.1f off %.2f cls %s lead %s stopS %s brk %s egox %.2f lane %s\n", t, gap, v,
        car.offset, tostring(tr and tr.class), tostring(st.lead and st.lead.id), tostring(st.leadStopS),
        tostring(st.vehBrake and st.vehBrake.action), game.car.x - line[1][1], tostring(st.lanePick and st.lanePick.i)))
    end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" or (not o.past and gap < NEAR) then break end
  end
  return r
end

local function check(r, label)
  T.eq(r.hit, nil, label .. ": no contact")
  T.eq(r.noLead, 0, label .. ": a lead the whole way in (frames without one)")
  T.ok(r.v150 and r.v100 and r.v100 < r.v150 - 3, string.format("%s: braked from 150 to 100 m: %.2f -> %.2f m/s", label,
    r.v150 or -1, r.v100 or -1))
  T.ok(r.game.car.y > 0 and FC.speed(r.game.car) < 25, label .. ": braked for it: " .. FC.speed(r.game.car))
end

T.test("vown drift lead: a slow car drifting into the own lane stays a lead, braked for (q158)", function()
  check(run({yaw0 = 0.3, yaw1 = 0.4}), "yaw 17-23 deg")
end)

T.test("vown drift lead: the car's velocity heading passing 35 degrees does not drop the lead (q158)", function()
  check(run({yaw0 = 0.3, yaw1 = 0.9}), "yaw 17-52 deg")
end)

-- (q166) Past NEAR: going round the creeping car 801 (802 holds the left lane beyond it), the own car at 12 m/s
-- must not start back into 801's lane while 801's centre is still ahead: the lane pick began the change with
-- 801 7 m ahead, the guard braked hard for it on the real line, and the car crept in beside it. The lanes are
-- 3.5 m apart (3.75 m between the bodies' centres here): a closest approach under 3.6 m is a start of that change.
T.test("vown drift lead: no change back into the creeping car's lane while it is just ahead (q166)", function()
  local r = run({yaw0 = 0.3, yaw1 = 0.4, past = true})
  T.eq(r.hitAny, nil, "no contact with 801 or 802")
  T.ok(r.minLat and r.minLat > 3.6, string.format("sideways to 801 while it is ahead: %.2f m at t %.2f", r.minLat or -1, r.minLatT or -1))
end)
