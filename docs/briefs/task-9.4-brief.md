# Brief: 0.3.7 task 9.4 — profiling integration (menu, notices, log, `profiled`, status, M3 start gear)

**Goal:** the auto-profiling session built in 9.3 (`fearless_profiler`) becomes a player feature: menu entry
*Profile car*, all on-screen notices, log events, `profile.profiled` stamp, profile status line, and the M3 start gear.
End-to-end test in the fake world: menu → space check → M1–M3 → saved profile.

**Spec (read these first, in this order):**
- `docs/briefs/task-9.3-design.md` §7 (the 9.4 list) and §4 (profiler phases and stop/refusal codes).
- `docs/v0.3.7-profiling-plan.md` §3.9 (menu + notice texts), §3.2 lines with "Ilmoitus" (space result texts), §4
  (log), §3.8 (M3 start gear), §10 (overrides §3–§8: every move is its own run, return = teleport, not the token
  protocol of §3.6).
- `PROGRESS.md` → Päätökset entries "0.3.7 alatehtävä 9.2" and "9.3" (what 9.4 inherits: `maneuver` message
  `{move, why, void, gate, n, steer, brakeA}`, `fearless_vprofile.result()`, DoD4 r 86 note: at r 40 the limit
  speed 20.2 m/s hits 1st gear's over-rev → M3 start gear).
- Code: `ge/extensions/fearless/profiler.lua` (API at top), `menu.lua`, `profiles.lua`, `log.lua`, `main.lua`
  (notice functions around lines 160, 700, 1180–1260; profile-run coupling `startProfileRun`/`endProfileRun`),
  `common/fearless/profile.lua` (`profiled = {at, surf, moves}` already validated), `common/fearless/gear.lua`
  (start-gear rule), `vehicle/extensions/fearless/vprofile.lua`. Tests: `tests/lua/test_profiler.lua`,
  `test_menu.lua`, `test_profiles.lua`, `fake_world.lua`.

**Senior decisions (follow; if one proves wrong against the code, choose and report why):**
1. **Menu:** item *Profile car* next to the AI start item. Pressing it calls `fearless_profiler.start()`; while a
   session is active the item reads *Stop profiling* and calls `stop("button")`. Refusal codes → notices:
   `running`/`busy` → "Fearless Driver: stop the AI first - profiling needs the car standing still"; `moving` →
   "Fearless Driver: stop the car first"; `cars` → "Fearless Driver: other cars within 300 m - profiling not
   started"; `traffic` → "Fearless Driver: traffic is on - profiling not started"; `tilt` → "Fearless Driver: the
   car is not level - profiling not started"; `no_vehicle`, `no_raycast` → short "could not start (<code>)" text.
   One table of code → text in the profiler (or a small `fearless/pnotice` helper if the profiler grows past ~500
   lines); English, prefix "Fearless Driver: ".
2. **Session notices:** check start → "Fearless Driver: checking space for profiling"; check result ok → the §3.2
   text listing the planned moves ("profiling - steering, straight 180 m, circles 20/40/80 m", from the plans);
   `no_room` → the §3.2 "not enough room …" text; `slope`/`no_ground` → "… ground not flat enough …"; each move
   start → "profiling M1 steering" / "M2 braking 180 m" / "M3 circle 40 m"; return → "returning to the start";
   done → "profiling done - <SURFACE>, lateral limit <x.xx> g (confidence <n>%)" from the saved profile's bin for
   the start surface (use the same numbers the status line shows); stopped → "profiling stopped (<reason>) -
   results so far saved" (reason in plain words for player/crash/area/stuck/return_failed/button/reset/lost,
   code otherwise).
3. **Silence main's run notices for profile runs:** every run notice in `main.lua` (driving, parked/arrived, AI
   off, stopping, control returned, refused, edge unclear …) is skipped when `runDriver == "profile"`. Guard at
   the notice call sites or one guard in a helper; own and game runs must be byte-for-byte unchanged (old tests).
4. **`profiled` stamp:** GE stamps the stored profile at session end when ≥ 1 move finished non-void:
   `profiled = {at = os.time(), surf = <start surface>, moves = <finished moves>}` via `fearless_profiles`
   (save immediately). Verify the stamp survives the next run's vehicle → GE profile round trip (the car gets
   the profile at start and sends it back); if the car would drop it, make the car keep it (validate already
   accepts it). No stamp when nothing finished.
5. **Log (§4, adapted to §10):** `profile_check` {ok, why, plans (kinds/r/L), rays, dur}; `maneuver_start` {i, move,
   r or L, side, gear}; `maneuver_end` {i, move, why, void, gate, n, brakeA, steer summary}; `return_request`
   {i, dist}; `return_done` {i, dist, t}; `steer_check` {g0_prior, g0, ok} after M1 when the data exists;
   `profile_end` {reason, moves, results}. No `return_ack`/`return_reset`/`pb_skip` (token protocol not built —
   note it in the report). Vehicle sample fields `mv`/`ret` only if cheap in `vprofile`'s existing sample path;
   otherwise skip and report.
6. **Status line (`profiles.lua`, *Profile: …*):** add event counts own / game AI / profile
   (`stats.events.profile`), last profiling (`profiled.at` as date, `profiled.surf`), best confidence. Keep the
   existing fields' format so old tests hold (extend expectations where needed).
7. **M3 start gear:** realistic gear mode only (manual/sequential; arcade unchanged). Before M3 the car picks the
   start gear from the highest expected speed of the move (`sqrt(a_lat_max · r)` from the plan's top of ramp, with
   the plan's own a_max) using `gear`'s rule (the lowest gear whose over-rev speed is ≥ 1.1 × that speed, else the
   highest); the ramp is then driven in that gear (the existing "no shift at the limit in a turn" gate stays).
   Log it in `maneuver_start.gear`. Test: fake car with the gearbox, M3 r 40 starts in a gear ≥ 2 and does not
   over-rev / shift during the ramp; r 20 may start in 1.

**Definition of Done:**
- New e2e test (in `test_profiler.lua` or new `test_profile_e2e.lua`, registered in `run_tests.lua`): menu action
  → check → M1 → M2a → M2b → M3 runs (may limit plans for speed via `setWorld`) → saved profile has the side bin
  of the start surface with c = 1, `stats.events.profile > 0`, `profiled` stamp set; then the next own run's
  `f` ≈ the cap (`f = min(cap, 0.70 + 0.30·c)`).
- Tests for: refusal notices (running, moving, cars, traffic), main notices silenced on profile runs (no "AI
  driving"/"AI off" notice during a session), done and stopped notices, log events present with key fields,
  `profiled` stamped / not stamped, status line fields, M3 start gear (decision 7).
- `test_menu.lua` updated for the new item and its label switch.
- All old tests green: `cd <repo> && luajit tests/lua/run_tests.lua` (baseline
  950/950) and `python3 -m unittest discover -s tests` OK.

**Constraints:**
- `main.lua` ~1 560 and `vown.lua` ~1 950 lines: do NOT read them whole — grep and read ranges. New logic in the
  profiler / small modules, not in main.
- Do not touch `modScript.lua`, `.claude/`, `reference/`, the `vdrive` takeover logic. No new dependencies.
  **No commits** (the senior commits).
- English code, comments and game notices. Lua style as the surrounding files.
- If a design detail proves wrong, make a reasoned technical choice and report it.

**Verification:** the full Lua suite takes > 2 min: run it in the background (`run_in_background`) and use single
test files while iterating (see `run_tests.lua` for how to run one file). Run test commands without
`| tail`/`| grep` (a log filter compacts output).

**Context limit:** ~100 tool calls. On a context warning finish the current step and return a baton: done, exact
next step, changed files, test status, open questions.

**Report (≤ 25 lines):** files changed (with what), test counts, deviations from this brief, anything 9.5
(README, Codex review, acceptance test) must know, including in-game things the fake world cannot cover.
