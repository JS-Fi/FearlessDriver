-- fearless/shoulder (q124): does a pass on the near side over the shoulder fit, for the whole pass and the way back.
-- The base case is the owner's: a Covet at 45 m/s past a car at 15 m/s in the right lane (lat 1.8) of a road of hw 3.3
-- with paved ground out to 6.3 m from the centre (hw + the 3 m the survey reaches).
local T = require("testlib")
local E = require("env")
local SH = E.newEnv({}).require("fearless/shoulder")

local function ego(v, lat) return {s = 0, lat = lat or 1.8, v = v or 45, hl = 2.2, hw = 0.95} end
local function car(s, v, lat, extra)
  local c = {s = s, lat = lat or 1.8, v = v or 15, hl = 2.4, hw = 0.95}
  for k, x in pairs(extra or {}) do c[k] = x end
  return c
end
-- ground to the near side: e from the centre line (eP: the paved part) every 5 m over [s0, s1]
local function room(e, s0, s1, eP)
  local out = {}
  for s = s0 or -50, s1 or 600, 5 do out[#out + 1] = {s = s, e = e, eP = eP} end
  return out
end

T.test("shoulder: the owner's pass fits: out about 110 m before the car, back after its tail", function()
  local r = SH.plan(ego(), {car(130)}, room(6.3), {})
  T.ok(r.ok, "fits: " .. tostring(r.why))
  T.eq(r.k, 1, "one car")
  T.near(r.uOut, 1.8 + 0.95 + 0.5 + 0.95, 1e-6, "just clear of the car plus the side margin")
  T.ok(r.sStart > 80 and r.sStart < 140, "the start is the latest one: " .. r.sStart)
  T.ok(r.sStart < r.sHoldA and r.sHoldA < r.sHoldB and r.sHoldB < r.sEnd, "the track runs in order")
  T.ok(r.gapStart > 30 and r.gapStart < 70, "the gap at the start: " .. r.gapStart)
  T.ok(r.vNeed >= 25 and r.vNeed < 45, "the speed it needs: " .. r.vNeed)
  T.near(SH.uAt(r, r.sStart - 10), 1.8, 1e-9, "before the start in the lane")
  T.near(SH.uAt(r, (r.sHoldA + r.sHoldB) / 2), r.uOut, 1e-9, "held beside the car")
  T.near(SH.uAt(r, r.sEnd + 10), 1.8, 1e-9, "back in the lane")
  T.eq(r.kind, "paved", "paved ground")
end)

T.test("shoulder: too little width is refused, with the side margin and strip parameters at their floors", function()
  local r = SH.plan(ego(), {car(130)}, room(5.4), {})
  T.eq(r.ok, false, "5.4 m: not enough") T.eq(r.why, "narrow", "why")
  -- smaller margins than the code's floors are lifted to them
  r = SH.plan(ego(), {car(130)}, room(6.3), {side = 0, edge = 0, strip = 0, obst = 0, surplus = 0})
  T.ok(r.ok, "fits")
  T.near(r.uOut, 1.8 + 0.95 + SH.ABS.side + 0.95, 1e-6, "the side margin floor")
  r = SH.plan(ego(), {car(130)}, room(5.3), {side = 0, strip = 0})
  T.ok(r.ok, "the floors fit 5.3 m: " .. tostring(r.why))
  r = SH.plan(ego(), {car(130)}, room(5.3), {})
  T.eq(r.why, "narrow", "the defaults do not")
  r = SH.plan(ego(), {car(130)}, room(5.5), {side = 1.0})
  T.eq(r.why, "narrow", "a larger side margin asks for more")
end)

T.test("shoulder: the ground ending before the way back is done refuses, an earlier return fits", function()
  -- the ground ends at 240: the tail clears the car at about 211 m, the way back would run to 281
  local g = room(6.3, -50, 240)
  for s = 245, 600, 5 do g[#g + 1] = {s = s, e = 3.5} end
  local r = SH.plan(ego(), {car(130)}, g, {})
  T.eq(r.ok, false, "refused") T.eq(r.why, "shoulder_end", "the shoulder ends")
  -- two cars far apart, the ground lasts for the first only: pass that one and return before the ground ends
  local g2 = room(6.3, -50, 330)
  for s = 335, 700, 5 do g2[#g2 + 1] = {s = s, e = 3.5} end
  r = SH.plan(ego(), {car(130), car(420)}, g2, {})
  T.ok(r.ok, "the first fits: " .. tostring(r.why)) T.eq(r.k, 1, "one car")
  r = SH.plan(ego(), {car(130), car(420)}, room(6.3, -50, 900), {})
  T.ok(r.ok, "both fit on a long shoulder") T.eq(r.k, 2, "two cars")
end)

T.test("shoulder: ground not surveyed far enough is unknown, not refused as narrow", function()
  local r = SH.plan(ego(), {car(130)}, room(6.3, -50, 150), {})
  T.eq(r.ok, false, "refused") T.eq(r.why, "unknown", "unknown")
  r = SH.plan(ego(), {car(130)}, {}, {})
  T.eq(r.why, "unknown", "no ground at all")
end)

T.test("shoulder: a post, a fence end, a parked car or a side road in the way refuses, one beside the track does not", function()
  local R = room(6.3)
  local function with(o) return SH.plan(ego(), {car(130)}, R, {obstacles = {o}}) end
  T.eq(with({s = 200, lat = 4.6, kind = "post"}).why, "post", "a post in the hold")
  T.eq(with({s = 250, lat = 3.5, kind = "post"}).why, "post", "a post on the way back")
  T.eq(with({s = 190, s2 = 215, lat = 5.2, w = 0.2, kind = "fence_end"}).why, "fence_end", "a fence end")
  T.eq(with({s = 190, s2 = 196, lat = 5.0, w = 1.0, kind = "parked"}).why, "parked", "a parked car")
  T.eq(with({s = 200, s2 = 215, kind = "side_road"}).why, "side_road", "a side road")
  T.ok(with({s = 200, lat = 7.5, kind = "post"}).ok, "a post further out")
  T.ok(with({s = 100, lat = 4.6, kind = "post"}).ok, "a post before the start: the car is still in the lane there")
  T.ok(with({s = 400, lat = 4.6, kind = "post"}).ok, "a post after the way back")
  T.ok(with({s = 400, s2 = 420, kind = "side_road"}).ok, "a side road after it")
end)

T.test("shoulder: the median side, a car drifting to the edge, a car that is too slow to pass", function()
  T.eq(SH.plan(ego(), {car(130)}, room(6.3), {median = true}).why, "median", "median")
  T.eq(SH.plan(ego(), {car(130, 15, 1.8, {vlat = 0.8})}, room(6.3), {}).why, "drift", "drift right")
  T.ok(SH.plan(ego(), {car(130, 15, 1.8, {vlat = -0.8})}, room(6.3), {}).ok, "a car moving away from the edge")
  T.eq(SH.plan(ego(), {}, room(6.3), {}).why, "no_cars", "no car")
  local r = SH.plan(ego(20), {car(130)}, room(6.3), {})
  T.eq(r.why, "speed", "a surplus of 5 m/s is not enough") T.near(r.vNeed, 25, 1e-6, "the speed it asks for")
  r = SH.plan(ego(45), {car(130, 50)}, room(6.3), {})
  T.eq(r.why, "speed", "not faster than the car")
end)

T.test("shoulder: the needed speed grows as the ground shortens and is answered only up to the car's reach", function()
  local g = room(6.3, -50, 300)
  for s = 305, 700, 5 do g[#g + 1] = {s = s, e = 3.5} end
  local r = SH.plan(ego(30), {car(130)}, g, {vMax = 45})
  T.eq(r.why, "speed", "30 m/s is too slow for it") T.ok(r.vNeed > 30 and r.vNeed < 36, "needs " .. tostring(r.vNeed))
  local need = r.vNeed
  r = SH.plan(ego(need + 0.1), {car(130)}, g, {vMax = 45})
  T.ok(r.ok, "fits at the needed speed: " .. tostring(r.why))
  r = SH.plan(ego(30), {car(130)}, g, {})
  T.eq(r.why, "shoulder_end", "without a reach the ground's end is the reason")
  local short = room(6.3, -50, 250)
  for s = 255, 700, 5 do short[#short + 1] = {s = s, e = 3.5} end
  r = SH.plan(ego(45), {car(130)}, short, {})
  T.eq(r.why, "shoulder_end", "no speed makes it fit")
end)

T.test("shoulder: out of room to get out before the car is 'late'", function()
  local r = SH.plan(ego(), {car(40)}, room(6.3), {})
  T.eq(r.ok, false, "refused") T.eq(r.why, "late", "the move out needs more than is left")
  r = SH.plan(ego(45, 4.2), {car(40)}, room(6.3), {})
  T.ok(r.ok, "already out beside the lane: fits (" .. tostring(r.why) .. ")")
end)

T.test("shoulder: level ground beyond the paved part slows the sideways move, so the start is earlier", function()
  local a = SH.plan(ego(), {car(130)}, room(6.3), {})
  local b = SH.plan(ego(), {car(130)}, room(6.3, nil, nil, 3.5), {})
  T.ok(b.ok, "fits") T.eq(b.kind, "level", "level") T.ok(b.aLat < a.aLat, "less sideways acceleration")
  T.ok(b.sStart < a.sStart, "an earlier start: " .. b.sStart .. " against " .. a.sStart)
end)

T.test("shoulder: a car in the lane back, or one between, stops the pass", function()
  -- a slower car just ahead of the passed one in the lane back is not passed: the way back would run into it
  local r = SH.plan(ego(), {car(130)}, room(6.3), {others = {car(200, 12)}})
  T.eq(r.ok, false, "refused") T.eq(r.why, "traffic", "traffic")
  T.ok(SH.plan(ego(), {car(130)}, room(6.3), {others = {car(400, 12)}}).ok, "a far one does not")
  -- the same car listed as a car to pass makes it two
  r = SH.plan(ego(), {car(130), car(200, 12)}, room(6.3), {})
  T.ok(r.ok and r.k == 2, "both passed")
  -- a car at the edge of the road, beside the track
  r = SH.plan(ego(), {car(130)}, room(6.3), {others = {car(150, 15, 4.4)}})
  T.eq(r.why, "traffic", "a car on the shoulder in the way")
end)

T.test("shoulder: left-hand traffic is the mirror image", function()
  local R = room(6.3)
  local a = SH.plan(ego(), {car(130)}, R, {})
  local e = ego(45, -1.8)
  local b = SH.plan(e, {car(130, 15, -1.8)}, R, {rhd = false})
  T.ok(b.ok, "fits") T.near(b.uOut, a.uOut, 1e-9, "the same track") T.eq(b.dir, -1, "mirrored")
  T.near(b.track[2].lat, -a.track[2].lat, 1e-9, "the lat is on the left")
  T.near(SH.latAt(b, b.sHoldA + 1), -a.uOut, 1e-9, "latAt")
  b = SH.plan(e, {car(130, 15, -1.8, {vlat = -0.8})}, R, {rhd = false})
  T.eq(b.why, "drift", "drifting to the left edge")
  b = SH.plan(e, {car(130, 15, -1.8)}, R, {rhd = false, obstacles = {{s = 200, lat = -4.6, kind = "post"}}})
  T.eq(b.why, "post", "a post on the left")
  b = SH.plan(e, {car(130, 15, -1.8)}, R, {rhd = false, obstacles = {{s = 200, lat = 4.6, kind = "post"}}})
  T.ok(b.ok, "a post on the right (the median side) does not matter")
end)

T.test("shoulder: several cars in one go, the plan holds beside all of them", function()
  local r = SH.plan(ego(), {car(130, 15, 1.8), car(170, 10, 2.2), car(215, 20, 1.6)}, room(6.3), {})
  T.ok(r.ok, "fits: " .. tostring(r.why)) T.eq(r.k, 3, "three cars")
  T.near(r.uOut, 2.2 + 0.95 + 0.5 + 0.95, 1e-6, "clear of the widest")
  T.ok(r.sHoldB > r.sHoldA + 100, "a long hold")
  local b = SH.plan(ego(), {car(130, 15, 1.8), car(170, 10, 5.0)}, room(6.3), {})
  T.eq(b.ok, false, "a car already at the edge leaves no room") T.eq(b.why, "narrow", "narrow")
end)

-- the own acceleration (q124c): aAcc up to vMax, the surplus the speed beside the first car
T.test("shoulder: a car following the lead's speed passes by accelerating (aAcc, vMax)", function()
  -- 15 m/s behind a 15 m/s car, 60 m back: constant speed never closes; 3 m/s^2 up to 40 m/s does
  local e = ego(15)
  local c = {car(70, 15)}
  local r = SH.plan(e, c, room(6.3), {})
  T.eq(r.ok, false, "constant speed: refused") T.eq(r.why, "speed", "no closing speed")
  r = SH.plan(e, c, room(6.3), {aAcc = 3, vMax = 40})
  T.ok(r.ok, "accelerating: fits: " .. tostring(r.why))
  T.ok(r.vBeside > 15 + 10 - 1e-9, "the speed beside the car: " .. tostring(r.vBeside))
  T.near(r.surplus, r.vBeside - 15, 1e-9, "surplus = the speed beside the car less the car's")
  T.ok(r.sStart >= 0 and r.sStart < r.sHoldA and r.sHoldA < r.sHoldB, "the track runs in order")
  -- the start is out before the front reaches the car even though the car speeds up on the way
  T.ok(r.gapStart > 0, "the gap at the start: " .. r.gapStart)
end)

T.test("shoulder: with aAcc the speed beside the car must still be the surplus over it", function()
  -- 14 m/s, vMax 20: the closing is at most 5 m/s over a 15 m/s car: below the 10 m/s surplus
  local r = SH.plan(ego(14), {car(60, 15)}, room(6.3), {aAcc = 3, vMax = 20})
  T.eq(r.ok, false, "refused") T.eq(r.why, "speed", "the speed beside the car is short")
  T.near(r.vNeed, 25, 1e-9, "it asks for the car's speed plus the surplus")
  -- no acceleration given: today's constant-speed plan, unchanged
  local a = SH.plan(ego(), {car(130)}, room(6.3), {})
  local b = SH.plan(ego(), {car(130)}, room(6.3), {aAcc = 0, vMax = 45})
  T.near(a.sStart, b.sStart, 1e-9, "aAcc 0 is the constant-speed plan") T.near(a.sEnd, b.sEnd, 1e-9, "same end")
end)

T.test("shoulder: acceleration shortens the pass: the tail is clear earlier than at the start speed", function()
  local const = SH.plan(ego(30), {car(100, 15)}, room(6.3), {})
  local acc = SH.plan(ego(30), {car(100, 15)}, room(6.3), {aAcc = 3, vMax = 45})
  T.ok(const.ok and acc.ok, "both fit")
  T.ok(acc.tOut < const.tOut, string.format("tOut %.2f < %.2f", acc.tOut, const.tOut))
  T.ok(acc.surplus >= const.surplus, "the surplus beside the car is at least the start's")
  -- the ground ends short of the longer way: the shorter pass of the accelerating car fits where the slow one does not
  local short = SH.plan(ego(25), {car(100, 15)}, room(6.3, -50, 330), {})
  local shortA = SH.plan(ego(25), {car(100, 15)}, room(6.3, -50, 330), {aAcc = 3, vMax = 45})
  T.ok(shortA.ok, "accelerating fits the ground: " .. tostring(shortA.why))
  T.ok(shortA.sEnd < short.sEnd or not short.ok, "and ends earlier")
end)

T.test("shoulder: a refusal's need counts the strip beside the passed car where it is held (q136 log numbers)", function()
  -- a room the body fits but the strip beside the car does not: the need is the strip's (uCar + strip), above the room
  local seen, body = 0, 0
  for e = 4.0, 6.0, 0.02 do
    local r = SH.plan(ego(), {car(130)}, room(e), {})
    if r.why == "narrow" or r.why == "shoulder_end" then
      T.ok(r.need > r.e + 1e-9, string.format("room %.2f: the need %.3f is above it", e, r.need or -1))
      if math.abs(r.need - (r.uCar + 2.8)) < 1e-6 then seen = seen + 1 else body = body + 1 end
    end
  end
  T.ok(seen > 0, "some refusals are the strip's: " .. seen)
  T.ok(body > 0, "some are the body's: " .. body)
end)
