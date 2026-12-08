-- fearless/roadline (q110): a replaced stretch of Earth's line centred on the
-- paved run the terrain material shows, with its half width; a parallel
-- road beyond reach ignored; a gap interpolated; a dirt road left as it is.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local RL = env.require("fearless/roadline")

local sqrt, abs, cos, sin = math.sqrt, math.abs, math.cos, math.sin

-- Points every `step` m along an arc of radius R about (0, 0) from angle a0.
local function arc(R, a0, step, n)
  local pts = {}
  for i = 0, n - 1 do
    local a = a0 + i * step / R
    pts[#pts + 1] = {x = R * cos(a), y = R * sin(a), z = 0}
  end
  return pts
end

-- A road band about the circle of radius Rc, half width hw, material mat;
-- bands = more {Rc, hw, mat}.
local function ringSurface(bands)
  local calls = 0
  local f = function(x, y)
    calls = calls + 1
    local r = sqrt(x * x + y * y)
    for _, b in ipairs(bands) do
      if abs(r - b[1]) <= b[2] then return b[3] end
    end
    return "GRASS"
  end
  return f, function() return calls end
end

T.test("roadline: a curved road 3 m off the polyline is centred, with its half width; the line's own fields stay", function()
  local pts = arc(300, 0.3, 8, 40)
  local surf, calls = ringSurface({{303, 3, "ASPHALT_dark"}})
  local out, info = RL.centre(pts, surf)
  T.eq(info.n, 40, "all measured: " .. info.n .. " (rejected " .. info.rejected .. ")")
  T.eq(info.interp, 0, "none interpolated")
  T.ok(out ~= pts and #out == 40, "a new list")
  local worst, hwWorst = 0, 0
  for i, p in ipairs(out) do
    worst = math.max(worst, abs(sqrt(p.x ^ 2 + p.y ^ 2) - 303))
    hwWorst = math.max(hwWorst, abs(p.hw - 3.25))
    T.eq(p.fit, "road", "fit")
    T.eq(p.z, 0, "z kept")
  end
  T.ok(worst < 0.3, "centred: " .. worst)
  T.ok(hwWorst < 0.3, "half width ~3: " .. hwWorst)
  T.eq(calls(), info.lookups, "lookups counted")
  T.ok(info.lookups <= 40 * 50, "50 lookups a point at most")
  T.eq(pts[1].hw, nil, "the input is not touched")
end)

T.test("roadline: a parallel road 15 m away is ignored; with only that one nothing is accepted", function()
  local pts = arc(300, 0.3, 8, 30)
  local surf = ringSurface({{303, 3, "asphalt"}, {315, 3, "asphalt"}})
  local out, info = RL.centre(pts, surf)
  T.eq(info.n, 30, "the near road")
  for _, p in ipairs(out) do T.ok(abs(sqrt(p.x ^ 2 + p.y ^ 2) - 303) < 0.3, "not the far one") end
  local surf2 = ringSurface({{315, 3, "asphalt"}})
  local out2, info2 = RL.centre(pts, surf2)
  T.ok(out2 == pts, "the line as it is")
  T.eq(info2.n, 0, "none accepted")
  T.eq(out2[1].hw, nil, "no width")
end)

T.test("roadline: a dirt or gravel road: nothing matches, the polyline itself", function()
  local pts = arc(300, 0.3, 8, 20)
  local out, info = RL.centre(pts, ringSurface({{300, 3, "DIRT_ROCKY"}, {300, 5, "gravel"}}))
  T.ok(out == pts and info.n == 0, "unchanged")
  T.eq(info.looked, 20, "looked at all")
  -- case-insensitive names, concrete counts
  local out2, info2 = RL.centre(pts, ringSurface({{300, 3, "Concrete_Slab"}}))
  T.eq(info2.n, 20, "concrete")
  T.near(out2[5].hw, 3.25, 0.01, "hw")
end)

T.test("roadline: a gap of 2 sections (a bridge, a lookup hole) is interpolated between its neighbours", function()
  local pts = arc(300, 0.3, 10, 12)
  local ang0 = pts[6]
  local gx0, gy0 = pts[6].x, pts[6].y
  local surf = function(x, y)
    local r = sqrt(x * x + y * y)
    if abs(r - 302) <= 3 then
      -- no material under two sections (points 6 and 7)
      for k = 6, 7 do
        if sqrt((x - pts[k].x) ^ 2 + (y - pts[k].y) ^ 2) < 12.5 then return nil end
      end
      return "asphalt"
    end
    return "grass"
  end
  local out, info = RL.centre(pts, surf)
  T.ok(info.n >= 8, "accepted: " .. info.n)
  T.ok(info.interp >= 2, "interpolated: " .. info.interp)
  T.eq(out[6].fit, "interp", "point 6 is interpolated")
  T.eq(out[7].fit, "interp", "point 7 is interpolated")
  for _, i in ipairs({6, 7}) do
    T.near(sqrt(out[i].x ^ 2 + out[i].y ^ 2), 302, 0.6, "on the road's centre")
    T.near(out[i].hw, 3.25, 0.4, "hw between the neighbours")
  end
  T.eq(out[1].fit, "road", "measured at the ends")
end)

T.test("roadline: a lone 6 m jog of the road under one point is smoothed away; the sideways step stays small", function()
  local pts = {}
  for i = 0, 14 do pts[#pts + 1] = {x = i * 10, y = 0, z = 0} end
  local surf = function(x, y)
    local c = (x > 65 and x < 75) and 6 or 0
    if abs(y - c) <= 3 then return "asphalt" end
    return "grass"
  end
  local out, info = RL.centre(pts, surf)
  T.eq(info.n, 15, "all accepted")
  for i, p in ipairs(out) do T.ok(abs(p.y) < 0.6, "point " .. i .. " y " .. p.y) end
  -- a point whose road centre is 9 m off is rejected and interpolated
  local surf2 = function(x, y)
    local c = (x > 65 and x < 75) and 9.5 or 0
    return abs(y - c) <= 3 and "asphalt" or "grass"
  end
  local out2, info2 = RL.centre(pts, surf2)
  T.eq(info2.n, 14, "one rejected: " .. info2.n)
  T.eq(out2[8].fit, "interp", "interpolated")
  T.ok(abs(out2[8].y) < 0.1, "between neighbours")
end)

T.test("roadline: continuity picks the same road at a fork; budget leaves the tail untouched; bad input", function()
  -- two roads cross-section: the previous road (centre +1) vs a wider apron nearer to the point
  local pts = {}
  for i = 0, 5 do pts[#pts + 1] = {x = i * 10, y = 0, z = 0} end
  local surf = function(x, y)
    if x < 25 then return abs(y - 1) <= 2 and "asphalt" or "grass" end
    -- from point 4 on: a parking apron right at the point (centre 0, hw 2) and the road at +4
    if abs(y) <= 2 or abs(y - 4.5) <= 1.5 then return "asphalt" end
    return "grass"
  end
  local out = RL.centre(pts, surf)
  T.ok(out[1].hw ~= nil, "measured")
  local budget = 49 * 2 + 5
  local out2, info2 = RL.centre(pts, function() return "asphalt" end, {budget = budget})
  T.eq(info2.looked, 2, "two points looked up within the budget")
  T.ok(out2[6].fit == nil and out2[6].hw == nil and out2[6].x == 50, "the tail stays uncentred")
  local same, info3 = RL.centre({}, surf)
  T.ok(info3.n == 0 and same ~= nil, "empty")
  local same2, info4 = RL.centre(pts, nil)
  T.ok(same2 == pts and info4.n == 0, "no lookup")
  local out5, info5 = RL.centre({{x = 1, y = 1}}, function() return "asphalt" end)
  T.ok(out5 ~= nil and info5.looked <= 1, "one point: no direction, no crash")
end)

-- M.run on a straight polyline along y: out = opts.before, the run s0 .. s1 on the grid, opts.after
local function runOn(s0, s1, surf, opts, before, after)
  local out, s = {}, {}
  if before then out[1] = before end
  local first = #out + 1
  local function put(v) out[#out + 1] = {x = 0, y = v, z = 0}; s[#out] = v end
  if not before then put(s0) end
  for k = math.ceil(s0 / 10), math.floor(s1 / 10) do if k * 10 > s0 + 1 then put(k * 10) end end
  local last = #out
  if after then out[#out + 1] = after end
  local n, shift, info = RL.run(out, {first = first, last = last, s = s}, function(v)
    if v < 0 or v > 2000 then return nil end
    return 0, v
  end, surf, opts)
  return out, n, shift, info, last
end

T.test("roadline run: the same line from every car place, lookups within the budget, then from the cache", function()
  local surf = function(x, y) return abs(x - 3 - 0.8 * sin(y / 40)) <= 3 and "asphalt" or "grass" end
  local cache, lines = {}, {}
  for w = 0, 30 do
    local out, _, _, info = runOn(100 + 13 * w, 700 + 13 * w, surf, {budget = 500, cache = cache})
    T.ok(info.lookups <= 500, "budget: " .. info.lookups)
    if w > 8 then T.ok(info.lookups <= 100, "only the new sections: " .. info.lookups) end
    lines[w] = out
  end
  for w = 5, 29 do
    local at = {}
    for _, p in ipairs(lines[w + 1]) do at[p.y > 0 and math.floor(p.y / 10 + 0.5) or 0] = p end
    for i = 2, 15 do
      local p = lines[w][i]
      local q = at[math.floor(p.y / 10 + 0.5)]
      if q and abs(q.y - p.y) < 0.01 then T.ok(abs(q.x - p.x) < 0.02, "window " .. w .. " point " .. i) end
    end
    local p = lines[w][1]
    T.ok(abs(p.x - 3 - 0.8 * sin(p.y / 40)) < 0.4 and p.hw, "the car's place on the road's centre: " .. p.x)
  end
end)

T.test("roadline run: blends from and to the local route; an uncentred line starts on the car's own line", function()
  local out, _, shift, _, last = runOn(100, 400, nil, nil, {x = 2, y = 100, z = 0}, {x = -4, y = 408, z = 0})
  T.eq(shift, 0, "no shift")
  T.near(out[2].x, 2, 0.4, "leaves the local point smoothly")
  T.near(out[last].x, -4, 0.2, "comes to the next one")
  T.ok(abs(out[14].x) < 0.3, "Earth's line between")
  for i = 2, last do T.ok(abs(out[i].x - out[i - 1].x) < 1.2, "no step at " .. i) end
  local out2, n2, shift2 = runOn(103, 400, nil, {old = {x = 6, y = 103}, oldMin = 3.5})
  T.ok(n2 == 0 and abs(shift2 - 6) < 1e-6 and abs(out2[1].x - 6) < 1e-6 and abs(out2[#out2].x) < 1e-6, "shifted, faded out")
  local out3, _, shift3 = runOn(103, 400, nil, {old = {x = 3, y = 103}, oldMin = 3.5})
  T.ok(shift3 == 0 and out3[1].x == 0, "a small step is the car's own fade")
  local out4, n4, shift4 = runOn(103, 400, function(x) return abs(x) <= 4 and "asphalt" or "grass" end,
    {old = {x = 6, y = 103}, oldMin = 3.5})
  T.ok(n4 > 5 and shift4 == 0 and abs(out4[1].x) < 0.01, "a centred line is the road: not moved")
end)

T.test("roadline heights: the terrain's; a bridge and a missing height are interpolated, the tail left missing", function()
  local out = {}
  for i = 1, 20 do out[i] = {x = 0, y = i * 10, z = 0, fit = "road"} end
  for i = 8, 11 do out[i].fit = "interp" end
  RL.heights(out, 1, 20, function(_, y)
    if y >= 180 then return 0 end
    if y >= 80 and y <= 110 then return 60 end
    if y == 140 then return 70 end
    return 100 + 0.05 * y
  end, 100)
  for i = 1, 17 do T.near(out[i].z, 100 + 0.5 * i, 1e-6, "point " .. i) end
  T.ok(out[18].z == 0 and out[20].z == 0, "missing past the last known height")
end)

T.test("roadline: beside a gravel road an asphalt road with its edge 4 m off is not the road; one reached by continuity "
  .. "ends at OFF_MAX", function()
  local pts = {}
  for i = 0, 20 do pts[#pts + 1] = {x = 0, y = i * 10, z = 0} end
  local function road(x) return x >= 4 and x <= 10 and "asphalt" or abs(x) <= 3 and "gravel" or "grass" end
  local out, info = RL.centre(pts, road)
  T.ok(out == pts and info.n == 0, "the line itself: " .. info.n)
  T.ok(select(2, RL.centre(pts, function(x) return x >= 2.5 and x <= 8 and "asphalt" or "grass" end)).n == 21, "edge 2.5 m: the road")
  -- the road leaves the line, 1 m in 10 m
  local out2, info2 = RL.centre(pts, function(x, y) return abs(x - y / 10) <= 2.5 and "asphalt" or "grass" end)
  T.ok(info2.n >= 7 and info2.n <= 10, "followed up to OFF_MAX: " .. info2.n)
  for _, p in ipairs(out2) do T.ok(p.x <= RL.OFF_MAX + 0.5, "never farther: " .. p.x) end
end)

-- M.run along pl = {{x, y}, ...}, every 10 m and at the corners' arc lengths cor
local function runAlong(pl, cor, s1, surf)
  local function at(v)
    for i = 1, #pl - 1 do
      local a, b = pl[i], pl[i + 1]
      local l = sqrt((b[1] - a[1]) ^ 2 + (b[2] - a[2]) ^ 2)
      if v <= l + 1e-9 then return a[1] + (b[1] - a[1]) * v / l, a[2] + (b[2] - a[2]) * v / l end
      v = v - l
    end
  end
  local s = {}
  for v = 0, s1, 10 do
    local near = false
    for _, c in ipairs(cor) do near = near or abs(v - c) < 3 end
    if not near then s[#s + 1] = v end
  end
  for _, c in ipairs(cor) do s[#s + 1] = c end
  table.sort(s)
  local out = {}
  for i, v in ipairs(s) do
    local x, y = at(v)
    out[i] = {x = x, y = y, z = 0}
  end
  RL.run(out, {first = 1, last = #out, s = s}, at, surf, {corners = function() return cor end})
  return out, s
end

T.test("roadline run: a 90 deg corner stays a corner, on the grid or between, centred or not; a bend's simplified "
  .. "vertices do not make corners", function()
  for _, c in ipairs({100, 101, 105, 109}) do
    local pl = {{0, 0}, {0, c}, {300, c}}
    -- the street 1 m right of and below the line, 6 m wide
    local function surf(x, y)
      local leg1, leg2 = abs(x - 1) <= 3 and y <= c + 2, abs(y - c + 1) <= 3 and x >= -2
      return (leg1 or leg2) and "asphalt" or "grass"
    end
    for _, f in ipairs({false, surf}) do
      local out, s = runAlong(pl, {c}, 250, f or nil)
      local o = f and 1 or 0
      for i, p in ipairs(out) do
        if s[i] == c then
          T.ok(sqrt((p.x - o) ^ 2 + (p.y - c + o) ^ 2) < 0.8, string.format("corner %d: %.2f %.2f", c, p.x, p.y - c))
        end
        T.ok(math.min(abs(p.x - o), abs(p.y - c + o)) < 0.8, string.format("corner %d, s %d: %.2f %.2f", c, s[i], p.x, p.y - c))
      end
    end
  end
  -- a bend of R 100 as chords of 30 deg
  local pl, cor = {}, {}
  for i = 0, 5 do pl[i + 1] = {100 * cos(i * math.pi / 6), 100 * sin(i * math.pi / 6)} end
  for i = 1, 4 do cor[i] = i * 200 * sin(math.pi / 12) end
  local out = runAlong(pl, cor, 250, (ringSurface({{100, 3, "asphalt"}})))
  for i = 4, #out - 3 do
    local a, b, c = out[i - 1], out[i], out[i + 1]
    T.ok(abs(sqrt(b.x ^ 2 + b.y ^ 2) - 100) < 0.5, "on the bend")
    local t = math.atan2(c.y - b.y, c.x - b.x) - math.atan2(b.y - a.y, b.x - a.x)
    t = math.atan2(sin(t), cos(t))
    T.ok(abs(t) < math.rad(12), "no corner: " .. math.deg(t))
  end
end)
