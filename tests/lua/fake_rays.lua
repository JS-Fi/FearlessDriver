local R = {}

-- Create an isolated static world with an optional height-field ground.
function R.newWorld(opts)
  return {ground = opts and opts.ground or function() return 0 end, boxes = {}, poles = {}, casts = 0}
end

-- Add an axis-aligned solid box.
function R.addBox(world, box)
  world.boxes[#world.boxes + 1] = box
end

-- Add a capped vertical solid cylinder.
function R.addPole(world, pole)
  world.poles[#world.poles + 1] = pole
end

local function boxHit(box, o, d, len)
  local inside, near, far = true, 0, len
  for _, axis in ipairs({"x", "y", "z"}) do
    local lo, hi = box.min[axis], box.max[axis]
    if o[axis] < lo or o[axis] > hi then inside = false end
    if d[axis] == 0 then
      if o[axis] < lo or o[axis] > hi then return len end
    else
      local a, b = (lo - o[axis]) / d[axis], (hi - o[axis]) / d[axis]
      if a > b then a, b = b, a end
      near, far = math.max(near, a), math.min(far, b)
      if near > far then return len end
    end
  end
  return not inside and near or len
end

local function poleHit(p, o, d, len)
  local x, y = o.x - p.x, o.y - p.y
  local radial = x * x + y * y
  if radial <= p.r * p.r and o.z >= p.z0 and o.z <= p.z1 then return len end
  local near, far = 0, len
  local a, b, c = d.x * d.x + d.y * d.y, x * d.x + y * d.y, radial - p.r * p.r
  if a == 0 then
    if c > 0 then return len end
  else
    local disc = b * b - a * c
    if disc < 0 then return len end
    local root = math.sqrt(disc)
    near, far = math.max(near, (-b - root) / a), math.min(far, (-b + root) / a)
  end
  if d.z == 0 then
    if o.z < p.z0 or o.z > p.z1 then return len end
  else
    local lo, hi = (p.z0 - o.z) / d.z, (p.z1 - o.z) / d.z
    if lo > hi then lo, hi = hi, lo end
    near, far = math.max(near, lo), math.min(far, hi)
  end
  return near <= far and near or len
end

-- Return the nearest static hit, ignoring solids containing the ray origin.
function R.caster(world)
  return function(o, d, len)
    world.casts = world.casts + 1
    if len <= 0 then return len end
    local nearest = len
    for _, box in ipairs(world.boxes) do nearest = math.min(nearest, boxHit(box, o, d, len)) end
    for _, pole in ipairs(world.poles) do nearest = math.min(nearest, poleHit(pole, o, d, len)) end
    local function below(t)
      return o.z + d.z * t < world.ground(o.x + d.x * t, o.y + d.y * t)
    end
    if not below(0) then
      local steps, previous = math.ceil(nearest / 0.05), 0
      for i = 1, steps do
        local t = nearest * i / steps
        if below(t) then
          local lo, hi = previous, t
          for _ = 1, 24 do
            local mid = (lo + hi) / 2
            if below(mid) then hi = mid else lo = mid end
          end
          nearest = hi
          break
        end
        previous = t
      end
    end
    return nearest
  end
end

return R
