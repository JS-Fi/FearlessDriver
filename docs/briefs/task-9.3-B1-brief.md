# Brief: 0.3.7 task 9.3 chunk B1 — profiler session, vehicle priors, main coupling, fake world

**Goal:** the GE profiling session works end to end in the fake world: `fearless_profiler.start()` → priors
query → space scan (`room.lua`, done in chunk A) → each manoeuvre as its own `kind = "profile"` run → return by
teleport → settle → next move → `done`. Interruption tests are chunk B2 (a later agent), but the code paths for
them (§4 of the design: stop reasons) are written now.

**Spec:** `docs/briefs/task-9.3-design.md` §2 (vehicle side), §3 (`fearless_main` coupling), §4 (`profiler.lua`),
§5 (fake world), and from §6 the `test_profiler.lua` tests: preconditions (car 250 m → `cars`, 350 m → starts;
traffic → `traffic`; moving → `moving`), flat-field session (each move its own run, teleport after each, `done`,
`stats.runs` unchanged — you may reduce plans for speed via `setWorld`/a reduced room), and **first frame after the
reset** (frame-by-frame after the teleport: `input.lastInputs.local.parkingbrake == 1`, next run starts, no
`override`/`refused` in its first 10 frames). API facts: `docs/api-notes.md` → section "0.3.7 profiler".
Plan background: `docs/v0.3.7-profiling-plan.md` §3.2, §3.7, §10.1. Chunk A result: `common/fearless/room.lua`
(API block at top; note `plansFor` returns only moves still to drive; M1 can fit where no circle fits).
Earlier work: `vprofile.lua` (results, `maneuver` message; add `g0` per design §2), `maneuver.lua`.
Existing GE tests to copy patterns from: `tests/lua/test_ge_run.lua`, `test_ge_lifecycle.lua`, `test_vprofile.lua`
(plan literal `lit()`), `tests/lua/fake_world.lua` (`W.gameLikeGE`, `W.resetVehicle`).

**Constraints:**
- `main.lua` is ~1 490 lines: do NOT read it whole. grep and read ranges; keep changes to the minimal coupling of
  design §3, guarded by `runDriver == "profile"` so own/game runs are unchanged.
- `W.resetVehicle` default behaviour must stay as is (old reset tests expect parkingbrake 0); the reset handbrake
  only via the option / teleport.
- No changes to `vdrive` takeover logic. No changes to the menu, notices texts, `profiled` stamp, log events — 9.4.
- Do not touch `mod/.../modScript.lua`, `.claude/`, anything under `reference/`. No new dependencies. No commits.
- English code/comments; game notices format "Fearless Driver: …" (but adding notices is 9.4).
- If a design detail proves wrong against the code, make a reasoned technical choice and report it.

**Definition of Done:** new `tests/lua/test_profiler.lua` (registered in `run_tests.lua`) with the tests above
passing; all old tests green, specifically `test_vdrive_lifecycle`, `test_ge_lifecycle` unchanged;
`cd <repo> && luajit tests/lua/run_tests.lua` (baseline 936/936) and
`python3 -m unittest discover -s tests` OK. The full Lua suite takes > 2 min: run it in the background
(`run_in_background`) and use single test files while iterating if the runner supports it (check `run_tests.lua`).

**Context limit:** ~100 tool calls. Run test commands without `| tail`/`| grep` (a log filter compacts output). On a
context warning finish the current step and return a baton: done, exact next step, changed files, test status, open
questions.

**Report (≤ 20 lines):** files changed (with what), test counts, deviations from the design, anything B2 must know
(how to inject damage, push the car, make a teleport no-op).
