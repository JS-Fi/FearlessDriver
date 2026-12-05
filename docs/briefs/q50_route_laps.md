# Brief: queue 50 — same Earth route again (route id + lap comparison)

Read HANDOFF.md first. Customer idea (docs/nn-research.md §2, "sama Earth-reitti uudelleen"): set a GPS
destination on BeamNG.Earth, drive (AI or by hand), reset the car to its start before reaching the goal, and drive
the same road again. We need (A) route identity in the log and (B) a lap comparison report.

## Facts
- Earth moves the world origin by ~10–15 km (rebase), so game x/y are NOT stable across laps. Use geo
  coordinates: `beamngEarth_api.pose()` → {lat, lon, ...}; `beamngEarth_api.gps()` → {lat, lon, name, remaining,
  eta, routeVersion, ...} or nil (destination lat/lon). See docs/api-notes.md §11b/§11c. Access via `G("beamngEarth_api")`
  like main.lua:349 (M.wx.poll); always pcall, API may be missing (non-Earth maps → log nothing).
- GE extension main.lua is at the Lua 5.1 200-locals limit: put new state/functions on a module table (pattern:
  `M.wx` in main.lua ~340–380, its poll is called from onUpdate on a period and from startRun with force).
- Vehicle reset already ends a watch: vehicle-side `w_stop` with why="reset" (main.lua ~2286). Runs end with `stopped`.

## Part A — Lua (do this first)
Add `M.route` (same pattern as M.wx): poll every ~2 s and on run start (force). When an Earth GPS destination
exists, log event `route` only when it changes (new destination, i.e. dest moved > 50 m or routeVersion changed with
a new dest) and also force-log at every run start and right after a vehicle reset is seen (so each lap has a start
row). Fields: `dest_lat`, `dest_lon` (6 decimals), `dest_name`, `start_lat`, `start_lon` (car pose at that moment),
`remaining` (m, from gps()), `why` ("run" | "dest" | "reset" | "first"). Reset openLog state like M.wx.last.
Tests: new tests/lua/test_ge_route.lua modelled on tests/lua/test_ge_weather.lua (fake api: no api, gps nil, new dest,
same dest no repeat, run start forces, reset forces, api error tolerated). Add it to tests/lua/run_tests.lua list.
Verify: `tools/run_lua_tests.sh -j 4 test_ge_route test_ge_weather test_ge_smoke test_ge_own test_link`
(this script has its own alarm; never run bare luajit without `perl -e 'alarm N; exec @ARGV'`).

## Part B — Python report (only if A is done and you are under ~25 commands; else stop and report)
`brain/acceptance/laps.py` + `python3 -m brain.acceptance.laps <log files|dirs>`: a lap = from a `route` row to the
next `route` row / reset / `stopped` / file end, in one vehicle log. Group laps by route: same destination within 150 m
(dest lat/lon) and start within 300 m. Per lap: file, start time, driver (own/ai/manual from ge_state/drv fields),
duration s, progress m (remaining at start − smallest remaining seen; use `goal_dist` from w_path/path rows if no later
`route` row), mean speed, passes (`pass` events / hand passes as brain.acceptance.overtakes counts them if easy),
stops (`stopped` reasons), completed (remaining < 50 m). Print per route a table sorted by start time plus best/median
lap time over the common progress distance. Look at brain/acceptance/score.py and log.py for the log reader to reuse.
Tests in tests/test_laps.py with small synthetic JSONL (two laps same route, one other route, rebase-shifted x/y must
not matter). Verify: `python3 -m pytest -q tests/test_laps.py` and full `python3 -m pytest -q tests`.

## Rules
English code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, do not
commit (sandbox) — leave changes in the work tree. ~40 commands max; if clearly more, stop and report what is left.
Report: changed files, test results, anything uncertain about the Earth API fields.
