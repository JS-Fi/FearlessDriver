# Brief: 0.3.7 task 9.3 chunk B2 — profiler interruption tests (+ fixes they reveal)

**Goal:** the remaining 9.3 DoD: interruption tests for the GE profiling session, and any fixes in
`profiler.lua` / `main.lua` coupling they reveal.

**Context:** chunk B1 (committed) built `mod/fearless_driver/lua/ge/extensions/fearless/profiler.lua`, the
`fearless_main` coupling (`startProfileRun`, `endProfileRun`, `runInfo`, `trafficState`, message forwarding),
vehicle `priors`, fake-world teleport/handbrake/`addVehicle`, and `tests/lua/test_profiler.lua` (preconditions,
flat-field session, reduced room, first frames after reset). Design: `docs/briefs/task-9.3-design.md` §4 (stop
reasons) and §6 (test list). Plan: `docs/v0.3.7-profiling-plan.md` §3.7 and §10.1.

**Tests to add to `tests/lua/test_profiler.lua`** (each with partial results kept: earlier finished moves' results
remain in `fearless_profiler.state().results` and the saved profile (`fearless_profiles`) has M1's steer/g0 when M1
finished before the interruption):
1. player throttle between runs (car moves after the teleport, during `settling`) → stopped `player`, results of
   move 1 kept, no new run started.
2. steering held when the next run starts → car `refused input_held` → stopped `player`.
3. damage twice in a row → stopped `crash`; damage once then a clean move → the session continues.
4. leaving the area (car pushed sideways during a move) → stopped `area`, no teleport after it.
5. teleport that never arrives (`setWorld({teleport = no-op})`) → `return_failed` after 5 s.
6. Stop AI (`fearless_main.toggle()`) mid-run and between runs → stopped `button`, no new run, car released.
7. reset mid-run (`W.resetVehicle(game)`) → stopped `reset`.
8. vehicle switch / level end hooks → stopped `vehicle` / `level` (if cheap).

**B1's hints for injecting these:**
- Damage: `pf.onRunMessage("profile_frozen", {run_id = rawget(game.genv, "fearless_main").runInfo().id, ...})`
  while phase is `running`, or a `stopping` message with reason `crash`/`damage`; a hit counts when the move parks.
  Prefer the most realistic path the fake car supports (e.g. the vdrive damage freeze) if it is cheap.
- Push: `FC.place(game.car, x, y, heading, speed)` during `settling` (after `#game.teleports` grows) → `player`;
  sideways push during a move → vprofile's `area` abort.
- Teleport no-op: `pf.setWorld({teleport = function() return true end})`.
- Steering held: inject during `settling`; `refused input_held` maps to `player`.
- Shared session runs are cached in `sessions[name]` in `test_profiler.lua`; to run one file use a small `luajit`
  script that requires `testlib` and `test_profiler` (the runner takes no args).

**Constraints:** `main.lua` ~1 560 lines — grep + ranges, no whole-file read. Keep own/game run paths unchanged.
No menu/notices/log events/`profiled` stamp (task 9.4). Don't touch `reference/`, `.claude/`, modScript. No commits.
English code. If a test reveals a design flaw, fix it minimally and report the reasoning.

**Definition of Done:** tests 1–7 (8 optional) pass; whole suite green: `luajit tests/lua/run_tests.lua` (baseline
942/942; > 2 min → run in background) and `python3 -m unittest discover -s tests`; `test_vdrive_lifecycle` and
`test_ge_lifecycle` unchanged.

**Context limit:** ~80 tool calls; test commands without `| tail`/`| grep`. On a context warning return a baton
(done, next step, changed files, test status, open questions).

**Report (≤ 15 lines):** tests added, fixes made (file + why), test counts.
