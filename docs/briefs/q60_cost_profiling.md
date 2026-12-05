# Brief: queue 60 — where the frame time goes while our AI drives (measurement only)

Read HANDOFF.md first (queue item 60). Customer 2026-12-05, Homerange log data/pc/logs/homerange_20261205_122316.jsonl:
the game runs ~70 fps while driving by hand, ~45 fps while our AI drives, with dips to 12–17 fps. We cannot profile on
the PC right now, so the next game test must log where the time goes. This task adds measurement only: no behaviour
change, nothing switched off.

## Change
1. A small pure module `common/fearless/cost.lua` (testable without the game):
   - `COST.new(clock)` → a meter; `m:start(name)` / `m:stop(name)` (or `m:add(name, ms)`), `m:frame(realDt)`,
     `m:flush()` → a table for a log row or nil when there were no frames.
   - Clock: BeamNG's `hptimer` when it exists, otherwise `os.clock`; an injected clock in tests. Check which one
     the existing `path.ms` / `rec.rebuildMs` timings use (vown.lua ~6546, ~6827) and keep them consistent.
   - Per section, per window: calls, total ms, mean ms per frame, max ms and the number of frames over 8 ms. Per
     window: frames, real fps (frames / real seconds), mean and max real frame ms, frames over 33 ms (< 30 fps)
     and over 66 ms (< 15 fps).
   - Cheap: no allocation per frame (fixed tables reused, section names pre-registered), so the meter itself does
     not show up in what it measures.
2. Vehicle VM (`vehicle/extensions/fearless/vdrive.lua` `frame`, `vown.lua` `M.tick`): time the whole frame
   and these sections of `M.tick` (~13322): traffic (`VT().tick`), obstacle (`obstacleStep`), lane/pass planning
   (`laneStep`, `parkRound`, `passRound`, `passPicture`, `passGround`, `resPicture`), evasion (`evasionStep`),
   edge (`edgeStep`), turn/corner (`turnStep`, `cornerWaitStep`), the drive step (path follow / `driveStep`), and the
   debug drawing (`vdraw`). Put a section on whatever else looks heavy when you read the code (window rebuilds,
   ray casts in `vobstacle`, `probe`, `reserve`). vown.lua is near the Lua 5.1 200-locals limit: keep the meter
   on VEH / st, not in new locals of big functions.
3. GE side (`ge/extensions/fearless/main.lua` `M.onUpdate` ~2476): time the whole update and its main parts,
   and the log writer: rows and bytes written per second and the ms spent encoding/writing (the log had 21 000
   sample rows plus `mats`, `path`, `win_dump`, `tr_car` events in one session; logging may be a real cost).
4. Log one `cost` event every 10 s (and at the run's end) from each side (`side = "veh"` / `"ge"`), with the driver
   (`own`, `game AI`, `manual`) so hand driving and our AI can be compared in the same session. Round numbers
   (0.01 ms). Also while driving by hand (that is the 70 fps baseline), but no row when no frames ran.
5. Python: a `brain.acceptance.cost` report (follow the pattern of `brain.acceptance.laps` / `maneuvers`): per log
   and driver, the median fps, the share of frames under 30 / 15 fps, and the sections ranked by mean ms per frame,
   with max ms. A unittest with a small synthetic log.

## Tests
Lua: a new test file `tests/lua/test_cost.lua` (add it to tests/lua/run_tests.lua) for the meter with an injected
clock: sums, max, the over-8-ms count, fps, flush resets, no row without frames. The existing tests must stay green
(the smoke tests may need the new event name or module listed: update and say so).
Verify: `tools/run_lua_tests.sh -j 6 test_cost test_vown test_vdrive test_ge_smoke test_link` (use the file names that
exist; the script has its own alarm; never run bare luajit) and `python3 -m unittest discover -s tests`
.

## Rules
English code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits
(sandbox). ~40 commands max; if clearly more, stop and report what is left. Report: changed files, tests, which clock
the game side uses, doubts (e.g. sections that could not be timed without big changes).
