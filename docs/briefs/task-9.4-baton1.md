# Task 9.4 baton 1 (first agent stopped at the context limit; code builds, 78/78 in 4 files)

## Done
- NEW `common/fearless/pnotice.lua` (pure): `refusal(code)`, `CHECKING`, `RETURNING`, `plansText(plans)`,
  `moveText(plan)`, `stopText(reason)` (no_room / slope / no_ground / "profiling stopped (<words>) - results so far
  saved"), `latLimit(profile, surf, mu)` → {surf, g = est·mu, c} (lat bin with data and highest c; ties lowest speed
  bin), `limitText(lim)`, `doneText(lim)`.
- `ge/extensions/fearless/profiler.lua` (541 lines): `M.start()` wraps `begin()`; refusal → notice + log
  `profile_refused`, else "checking space". `finishSession(reason)` inside `M.stop` (pcall): stamp
  `runner.stamp(S.veh, {at = os.time(), surf, moves, mu = priors.mu})` only when ≥ 1 move finished non-void (default
  stamp: `fearless_profiles.forVehicle` + `save`; surf = first finished result's `surf`; `mu` added so the status
  line shows the same g as the done notice); log `profile_end {reason, moves, results, surf, lat_g, conf, stamped}`;
  notice done → `doneText(latLimit(...))`, else `stopText`. Log events: `profile_check`, `maneuver_start` (at the
  run's `started` message; `gear` from the car's `gear_start` message — NOT BUILT YET, step a), `maneuver_end`,
  `steer_check {g0_prior, g0, ok, ratio}` after M1, `return_request` + "returning" notice, `return_done`;
  `moveText` notice in `startMove`.
- `ge/extensions/fearless/main.lua`: `runNotice(msg)` skips notices when `runDriver == "profile"` (all notices in
  `applyRunMessage`); `refuse(reason, source, extra, quiet)` — car `refused` and GE `no_ack` pass quiet for profile
  runs (start-path refusals unchanged); export `M.logEvent(name, fields)`.

## Next steps
a) `vehicle/extensions/fearless/vprofile.lua`: `report()` add `surf = mainSurf()` to the `maneuver` message (without
   it the done notice reads "no lateral limit measured"). `M.start()` after `VOWN().start`, M3 only:
   `vTop = sqrt(plan.mu * 9.81 * plan.r)`, `g = VG().startFor(r.id, vTop)`; if g → `c.send("gear_start", r.id,
   {gear = g, v = vTop})`.
b) `common/fearless/gear.lua`: `M.START_MARGIN = 1.1`, `M.startGear(s, k, v)` = lowest g with
   `UP_CAP*maxRPM/(k*ratios[g]) >= 1.1*v`, else `s.n`.
c) `vehicle/extensions/fearless/vgear.lua`: module-level `kSeen` set in `M.finish` from `st.s.k` (learned in the
   session's earlier M1/M2 runs; vehicle VM keeps it across resets); `M.startFor(runId, v)` mode "own" only, nil
   without `kSeen`, sets `st.startGear`; in `stepRun`: `launch = st.startGear or launch`. Limitation: if M3 is the
   car's first own-mode run there is no k → default launch gear.
d) `ge/extensions/fearless/profiles.lua`: `save()` keeps the cached `profiled` when the incoming profile has none or
   an older `at` (a late final `profile` message after `stop()` would wipe it); `forget` still clears. `status()` add
   `profile = ev.profile or 0`, `profiled` (copy), `lim = PN.latLimit(p, profiled.surf, profiled.mu)`.
e) `ge/extensions/fearless/menu.lua`: item after Start AI: "Profile car" (`pf.start()`) / "Stop profiling"
   (`pf.stop("button")`) while `fearless_profiler.active()`; result HIDE; read `rawget(_G, "fearless_profiler")`.
   Status notice: "learning events own AI %d / game AI %d / profile %d; <grip>" + when `profiled.at`:
   "; last profiling <os.date('%Y-%m-%d', at)> on <surf> (<PN.limitText(lim)>)".
f) Tests: `test_menu` add "Profile car" after "Start AI" in the 2 title lists (~163, ~193) + label switch test;
   `test_profiles` expectations (~478, ~494) "/ profile 0"; NEW `tests/lua/test_profile_e2e.lua` registered after
   test_profiler: `H = require("ge_drive")`, `H.newGame({car = {world = R.newWorld()}})`, load `fearless_menu` via
   `E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")`, select "Profile car" from `fearless_menu.items()`, step
   until `pf.active()` false; check saved profile `surfaces[surf].lat` bin c = 1, `stats.events.profile > 0`,
   `profiled` set; `game.screen` done text, no "AI driving"/"AI off"/"own AI driving"; `game.events` has
   profile_check, maneuver_start, maneuver_end, steer_check, return_request, return_done, profile_end; then
   `H.startOwn(game)`: car `fearless_vown.debugState().profile` has `profiled`, `GRIP.limit(profile, surf, "lat",
   v, cap).f ≈ cap`; after the run the stored profile still has `profiled`. Also: refusal notices (running via own
   run; moving; cars via `W.addVehicle`; traffic); stopped notice (`pf.stop("button")` mid-session → "stopped from
   the menu"); no stamp when stopped before any move finished. M3 gear test: `car = {gearbox = FC.MANUAL6, world =
   room}`, wall ahead 92 m (no M2), left ~100 m (r 20/40 fit, 80 not), right 30 m; expect `gear_start` ≥ 2 for r 40
   and 1 for r 20; r 40 run: no `shift` with reason ≠ "launch", `game.car.overRev` unchanged (fake car 1st gear
   over-rev 19.7 m/s).
g) Full suite in background (baseline 950) + python. Single files:
   `<scratch>/one.sh test_x test_y`.

## Notes for the report
- "lateral limit g" = est·priors.mu. M3 a_lat_max = plan.mu·g (plan has no a_max).
- Sample `mv` covered by `vprofile.plan()` `man`/`man_phase`; `ret` n/a. `return_ack`/`return_reset`/`pb_skip` not
  built (token protocol does not exist).
- GE `steer_check` event shares the name with the car's `steer_check` message (sent only on failed check); they
  differ by `g0_prior`.
