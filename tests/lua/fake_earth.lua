-- A fake beamngEarth_api (docs/api-notes.md 11b) for fearless/farroute: a
-- linear lat/lon <-> world x/y mapping, a coordinate anchor that rebase()
-- shifts (game = world - anchor), routeVersion, call counters and error
-- injection (fail[name] = true makes that call throw).
local F = {}

F.LAT0, F.LON0 = 60.0, 24.0
F.M_LAT = 111320 -- m per degree of latitude (y)
F.M_LON = 55660  -- m per degree of longitude at 60 N (x)

function F.latLon(x, y) return F.LAT0 + y / F.M_LAT, F.LON0 + x / F.M_LON end

-- opts: major (1), caps ({routeGeometry = true, transform = true}), noHas.
function F.new(opts)
  opts = opts or {}
  local e = {major = opts.major or 1, minor = 8, caps = opts.caps or {routeGeometry = true, transform = true},
    routeVersion = 0, points = nil, ax = 0, ay = 0, fail = {},
    calls = {version = 0, has = 0, gps = 0, gpsRoute = 0, toGame = 0}}
  local api = {}
  local function enter(name)
    e.calls[name] = e.calls[name] + 1
    if e.fail[name] then error("fake " .. name .. " failed") end
  end
  function api.version()
    enter("version")
    return e.major, e.minor
  end
  if not opts.noHas then
    function api.has(name)
      enter("has")
      return e.caps[name] == true
    end
  end
  function api.gps()
    enter("gps")
    if e.noGps then return nil end
    return {lat = F.LAT0, lon = F.LON0, remaining = 0, routeVersion = e.routeVersion}
  end
  function api.gpsRoute()
    enter("gpsRoute")
    if not e.points then return nil end
    local pts = {}
    for i, p in ipairs(e.points) do pts[i] = type(p) == "table" and {p[1], p[2]} or p end
    return {version = e.routeVersion, points = pts, dist = 0, dur = 0}
  end
  function api.toGame(lat, lon, h)
    enter("toGame")
    return (lon - F.LON0) * F.M_LON - e.ax, (lat - F.LAT0) * F.M_LAT - e.ay, h or 0
  end
  e.api = api
  return e
end

-- A new route (world x/y points {x, y}) under a new routeVersion.
function F.setRoute(e, xy)
  local pts = {}
  for i, p in ipairs(xy) do
    local lat, lon = F.latLon(p[1] or p.x, p[2] or p.y)
    pts[i] = {lat, lon}
  end
  e.points, e.routeVersion = pts, e.routeVersion + 1
end

-- The anchor moves by (dx, dy): every game coordinate shifts by -(dx, dy).
function F.rebase(e, dx, dy) e.ax, e.ay = e.ax + dx, e.ay + dy end

-- World x/y in the current game frame.
function F.game(e, x, y) return x - e.ax, y - e.ay end

return F
