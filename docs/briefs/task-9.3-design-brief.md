# Brief: 0.3.7 task 9.3 — design + API research (GE `profiler` session)

**Goal:** produce (1) a verified API section in `docs/api-notes.md` and (2) a concrete implementation
design `docs/briefs/task-9.3-design.md` that a separate implementation agent can follow without
re-researching. You do NOT write mod code or tests.

**Context:** BeamNG.drive 0.40.6 Lua mod "Fearless Driver", repo `<repo>`.
Plan: `docs/v0.3.7-profiling-plan.md` — read §3.1, §3.2, §3.7, §3.9, §4, §5, §8 item 3 and **§10 (overrides
§3–§8; esp. §10.1 "every manoeuvre is its own run", §10.7 corridor scan)**. Done so far: 9.1 `common/fearless/maneuver.lua`
(API at top of file; `maneuver.footprint`, steering right = +), 9.2 `vehicle/extensions/fearless/vprofile.lua`
(one manoeuvre per run via `vown`; results `fearless_vprofile.result()`, message `maneuver`). Decisions:
`PROGRESS.md` → "Päätökset" entries 9.1 and 9.2. Previous design note for format: `docs/briefs/task-9.2-design.md`.
Game source: `reference/beamng/lua/` (read-only reference). Existing API notes: `docs/api-notes.md`.

**Part 1 — API from game source (cite file:line), write a new section "0.3.7 profiler (tarkistettu pelin lähteestä
0.40.6, 2026-11-24)" in `docs/api-notes.md` (Finnish prose, code identifiers as-is):**
- Repair + move the player vehicle to a stored pose in ONE chosen way: `spawn.safeTeleport` (does it reset/repair?
  signature, does it need a ground-snap?) vs `be:getObjectByID(id):requestReset(RESET_PHYSICS)` +
  `setPositionRotation`/`setPosRot`. How many vehicle-side `onReset` calls does each cause? Pick one, justify.
- GE-side static raycast: `castRayStatic` signature and return (distance? max dist?), and whether
  `Engine.castRay` / `be:castRayStatic` exists in 0.40.6 GE. Fallback = vehicle `obj:castRayStatic` as used in
  `vobstacle.lua`.
- Reset handbrake: after a reset, does the game emit a parkingbrake input with no source (see `input.lua` ~694/723,
  `vehicleController.lua` ~951–952)? Does it reach our `vdrive` takeover check (`vdrive.lua` ~896–927) at the start of
  the NEXT run as `local`? What exactly must the next run's baseline do so it does not hand over?
- How GE lists vehicles and positions (`getAllVehicles`, `be:getObjectCount`/`getObject`, `getPosition`), traffic check
  already used in main (`trafficActive`) — confirm.

**Part 2 — design note `docs/briefs/task-9.3-design.md` (English or Finnish, ≤ ~250 lines):**
- New module `ge/extensions/fearless/profiler.lua`: state machine of the profiling SESSION (idle → checking (scan
  spread over frames, ≤ 300 rays/frame) → running move n → returning (repair+move) → settling (< 2 m, < 0.2 m/s, 0.5 s,
  max 5 s → `return_failed`) → next move … → done / stopped(reason)). Exact public API, what it needs injected
  (world/ray/vehicle accessors so tests can use `tests/lua/fake_world.lua` + `fake_rays.lua`), and how it starts a run
  `kind = "profile"` and learns that a run ended (which existing `main.lua`/`link.lua` paths: `refuse`,
  `applyRunMessage`, run-end messages). Keep `main.lua` (1 490 lines) changes to a minimal coupling.
- Space check per §3.2 + §10.7: footprints from `maneuver.footprint`, corridor scan spacing, flatness, obstacle rays,
  side choice for M3, move selection (M1 / M2a+M2b L and speed / M3 radii), "not enough room" refusal, 300 m car ban,
  traffic refusal.
- Interruptions: player input / *Stop AI* → session end; damage twice in a row → stop `crash`; leaving the area →
  `area`; stuck/unexpected reset → stop. Partial results kept (how — where results go in 9.3 vs 9.4).
- **Boundary 9.3 vs 9.4** explicitly: 9.4 = menu *Profile car*, notifications §3.9 text, `main.lua` wiring for menu,
  saving to profile/`profiled`, log events §4, profile status. 9.3 must still be testable end-to-end at session level
  (tests may drive the profiler directly with a fake run starter if that is cleaner — decide).
- Test list mapping each 9.3 DoD item to a test file/test name: §5 profiler tests (flat field → all moves; box on M3
  rim → radius dropped; 80 m strip → "not enough room" if no circle fits; slope → refuse; other car 250 m → refuse,
  350 m → ok), first-frame-after-reset test (next run does not hand over from the reset handbrake — test a frame, not
  just a callback; add the game's reset handbrake behaviour to the fake world's `resetVehicle`), player input between
  runs → session end with partial results, damage 2× → stop, leaving area → stop, stale return → `return_failed`,
  old reset tests `test_vdrive_lifecycle`, `test_ge_lifecycle` unchanged.
- Implementation split into ≤ 2 chunks each sized for one agent (~100 tool calls), if needed.

**Constraints:** read only; write only the two docs files. Do not read whole large files (`main.lua`, `vown.lua`,
`vdrive.lua`) — grep and read relevant ranges. Do not touch `.claude/`. No git commits.

**Done when:** both files written; api-notes cites game source lines; design names every new function, file, test.
**Report back (short):** chosen teleport/reset API + onReset count, GE raycast availability, reset-handbrake finding,
9.3/9.4 boundary, chunk split. ≤ 25 lines.
