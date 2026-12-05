-- BeamNG.Earth weather logging (docs/api-notes.md 11c): the `wx` event.
-- Only reads: no api / no weather capability -> no row; first read, on/off,
-- code, rain, snow and temperature changes -> a row; the poll period; a
-- forced row at run start; a first row again after the log is reopened.
local T = require("testlib")
local E = require("env")
local H = require("ge_drive")

local FRAME_S = 1 / 60
local PERIOD_FRAMES = 5 * 60 + 2 -- a little over WX_PERIOD_S

-- A fake api whose weather and capability are set by the test.
local function fakeApi(opts)
  local a = {weather = opts.weather, has = opts.has ~= false, reads = 0}
  a.api = {}
  function a.api.has(name) return name == "weather" and a.has end
  if not opts.noWeatherFn then
    function a.api.weather()
      a.reads = a.reads + 1
      return a.weather
    end
  end
  return a
end

-- A game; api = the fake (or nil: no beamngEarth_api at all).
local function newGame(api)
  return H.newGame({setup = function(g)
    if api then rawset(g.genv, "beamngEarth_api", api.api) end
  end})
end

local function wx(game) return H.events(game, "wx") end

local function steps(game, n)
  for _ = 1, n do H.step(game) end
end

-- Lets one poll period pass.
local function period(game) steps(game, PERIOD_FRAMES) end

T.test("weather: no api -> no wx row", function()
  local game = newGame(nil)
  steps(game, PERIOD_FRAMES * 2)
  T.eq(#wx(game), 0, "no wx")
end)

T.test("weather: has('weather') false or no weather function -> no wx row", function()
  local a = fakeApi({has = false, weather = {rain = 0.5}})
  local game = newGame(a)
  steps(game, PERIOD_FRAMES * 2)
  T.eq(#wx(game), 0, "no wx without the capability")
  T.eq(a.reads, 0, "weather() not read")
  local b = fakeApi({noWeatherFn = true})
  local game2 = newGame(b)
  steps(game2, PERIOD_FRAMES * 2)
  T.eq(#wx(game2), 0, "no wx without weather()")
end)

T.test("weather: nil weather -> one on=0 row, no repeats", function()
  local a = fakeApi({weather = nil})
  local game = newGame(a)
  steps(game, PERIOD_FRAMES * 3)
  local rows = wx(game)
  T.eq(#rows, 1, "one row")
  T.eq(rows[1].rec.on, 0, "on = 0")
  T.eq(rows[1].rec.why, "first", "why")
  T.eq(rows[1].rec.rain, nil, "no fields")
end)

T.test("weather: first table logs rounded fields, small changes do not", function()
  local a = fakeApi({weather = {rain = 0.4567, snow = 0, code = 61, tempC = 7.46, windMs = 3.14, gustMs = 8.88,
    visibilityM = 8123.6, rainMmH = 2.26, snowCmH = 0.04}})
  local game = newGame(a)
  period(game)
  local rows = wx(game)
  T.eq(#rows, 1, "one row")
  local r = rows[1].rec
  T.eq(r.on, 1, "on")
  T.eq(r.why, "first", "why")
  T.eq(r.rain, 0.46, "rain 2 decimals")
  T.eq(r.snow, 0, "snow")
  T.eq(r.code, 61, "code")
  T.eq(r.tempC, 7.5, "tempC 1 decimal")
  T.eq(r.windMs, 3.1, "windMs")
  T.eq(r.gustMs, 8.9, "gustMs")
  T.eq(r.visM, 8124, "visM integer")
  T.eq(r.rainMmH, 2.3, "rainMmH")
  T.eq(r.snowCmH, 0, "snowCmH")
  a.weather = {rain = 0.5067, snow = 0, code = 61, tempC = 7.9, windMs = 9}
  period(game)
  T.eq(#wx(game), 1, "rain +0.05, temp +0.4 and wind do not log")
end)

T.test("weather: omits nil and non-finite fields", function()
  local a = fakeApi({weather = {rain = 0.2, snow = 0 / 0, code = 3}})
  local game = newGame(a)
  period(game)
  local r = wx(game)[1].rec
  T.eq(r.rain, 0.2, "rain")
  T.eq(r.code, 3, "code")
  T.eq(r.snow, nil, "NaN snow left out")
  T.eq(r.tempC, nil, "missing tempC left out")
end)

T.test("weather: rain/snow/temp steps, code change and on->off log a change row", function()
  local a = fakeApi({weather = {rain = 0.2, snow = 0, code = 61, tempC = 5}})
  local game = newGame(a)
  period(game)
  T.eq(#wx(game), 1, "first")
  a.weather = {rain = 0.3, snow = 0, code = 61, tempC = 5} -- +0.1 from the logged 0.2
  period(game)
  T.eq(#wx(game), 2, "rain +0.1")
  T.eq(wx(game)[2].rec.why, "change", "why change")
  a.weather = {rain = 0.3, snow = 0, code = 63, tempC = 5}
  period(game)
  T.eq(#wx(game), 3, "code change")
  a.weather = {rain = 0.3, snow = 0.1, code = 63, tempC = 5}
  period(game)
  T.eq(#wx(game), 4, "snow +0.1")
  a.weather = {rain = 0.3, snow = 0.1, code = 63, tempC = 3.9}
  period(game)
  T.eq(#wx(game), 5, "temperature -1.1")
  a.weather = nil
  period(game)
  T.eq(#wx(game), 6, "on -> off")
  T.eq(wx(game)[6].rec.on, 0, "off row")
  T.eq(wx(game)[6].rec.why, "change", "off why")
  period(game)
  T.eq(#wx(game), 6, "no repeat while off")
  a.weather = {rain = 0, code = 0}
  period(game)
  T.eq(#wx(game), 7, "off -> on")
  T.eq(wx(game)[7].rec.on, 1, "on again")
end)

T.test("weather: compares against the last logged values, not the last read", function()
  local a = fakeApi({weather = {rain = 0.2, code = 61}})
  local game = newGame(a)
  period(game)
  a.weather = {rain = 0.27, code = 61}
  period(game)
  a.weather = {rain = 0.34, code = 61}
  period(game)
  T.eq(#wx(game), 2, "drift of 0.14 from the logged 0.2 logs once")
end)

T.test("weather: read at most every 5 s of GE time", function()
  local a = fakeApi({weather = {rain = 0.2, code = 61}})
  local game = newGame(a)
  steps(game, math.floor(4.5 / FRAME_S))
  local early = a.reads
  T.ok(early <= 1, "at most the first read within 4.5 s: " .. early)
  steps(game, math.floor(20 / FRAME_S))
  T.ok(a.reads - early <= 5, "about one read per 5 s over 20 s: " .. (a.reads - early))
  T.ok(a.reads - early >= 3, "but it keeps polling: " .. (a.reads - early))
end)

T.test("weather: run start forces a wx row with why 'run'", function()
  local a = fakeApi({weather = {rain = 0.2, code = 61}})
  local game = newGame(a)
  period(game)
  T.eq(#wx(game), 1, "first row from the poll")
  local before = #wx(game)
  H.main(game).toggle()
  steps(game, 5)
  local rows = wx(game)
  T.ok(#rows > before, "a row at the run start")
  T.eq(rows[#rows].rec.why, "run", "why run")
  T.eq(rows[#rows].rec.on, 1, "on")
  T.eq(rows[#rows].rec.rain, 0.2, "same weather still logged")
end)

T.test("weather: a reopened log logs 'first' again", function()
  local a = fakeApi({weather = {rain = 0.2, code = 61}})
  local game = newGame(a)
  period(game)
  T.eq(#wx(game), 1, "first")
  E.hook(game.genv, "onClientStartMission")
  period(game)
  local rows = wx(game)
  T.eq(#rows, 2, "a second row after the reopen")
  T.eq(rows[2].rec.why, "first", "first again")
end)

T.test("weather: a throwing api is ignored", function()
  local a = fakeApi({weather = {rain = 0.2}})
  a.api.weather = function() error("boom") end
  local game = newGame(a)
  steps(game, PERIOD_FRAMES * 2)
  T.eq(#wx(game), 0, "no wx, no crash")
end)

return T
