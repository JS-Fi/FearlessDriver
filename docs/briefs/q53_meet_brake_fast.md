# Brief: queue 53 — needless emergency braking when a very fast car meets an oncoming car

Read HANDOFF.md first (queue item 53). Customer 2026-12-05: with a 300–400 km/h car the AI brakes hard at every
oncoming car although nothing requires it. Log data/pc/logs/beamng_earth_20261205_115036.jsonl (75–85 m/s): five
meeting brakings 80 → 30–47 m/s and one stop; `meet_cap` rows show the body gap flapping 0.4 ↔ 0.6 m frame to frame.

## Facts (mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua; style in common/fearless/style.lua:125–136)
- `VEH.laneCapsStep` (~3405–3510): an oncoming meeting gets a cap `vm = VEH.meetCapV(gapB, sty, nm)` over the range
  `VEH.meetRange(m, vm)`; `free` (no cap) when `gapB >= sty.meetFreeGap` (0.6). The cap list goes to the speed profile.
- `VEH.meetCapV` (~3570): gap < 2·narrowSpare (0.3) → narrowMeet 12 m/s; 0.3..0.6 → linear 12 → meetFastV 30;
  ≥ 0.6 → no cap at all. So the cap jumps from 30 m/s to none at 0.6 m: a cliff, and the gap flaps across it.
- `VEH.meetRange(m, vr)` (~2827): `vr = min(vr, nm)` clamps the meeting speed to narrowMeet 12 even when the cap is
  30, so the cap's range starts at the meeting computed at 12 m/s — much closer to the car than the meeting at the cap
  speed — and the profile must brake from 80 to the cap within that short distance → brake 1.0 from ~250 m.
  `VEH.meetBodyGap` (~3614) uses the same nm-based range (its `a`).
- `VEH.narrowStopFor` (~7493): `need = 2·halfWidth + 2·meetSpare`; a stop is made when `room < need` (~7631). Log:
  room 2.52 vs need 2.53 → full stop for 1 cm.

## Change
1. `meetRange`: use the cap speed itself (clamped to [narrowMeet, the car's current speed]) for the near end, not
   min(vr, narrowMeet). Callers passing nothing keep narrowMeet. Make `meetBodyGap` use the same speed as its range
   (pass it in rather than nm).
2. `meetCapV`: no cliff. Between meetFreeGap (0.6) and a new `style.meetFreeGapHi` (0.8 m) the cap rises from meetFastV
   to "none" (return nil = no cap; treat as free in laneCapsStep). Below 0.6 unchanged.
3. Hysteresis on the gap: keep per meeting id (on st, e.g. `st.meetGapHold = {id, gap}`) a smoothed gap for the cap:
   a cap that is on is released only when the gap stays ≥ its release threshold for 0.3 s; it tightens at once when the
   gap falls (safety first). Keep the `meet_cap` log row rate low (MEET_CAP_LOG_DV still applies).
4. `narrowStopFor`: make a new stop only when `room < need - VEH.NARROW_STOP_TOL` (0.1 m); the release test stays
   `room >= need`.
Keep everything learnable-key friendly (constants on VEH/style). Do not change the lane entry / full-line gate
(`VEH.fullLineGate`, `meetEntryOffset`) from commit 14a8c6a.

## Tests
Add to the existing meeting tests (grep tests/lua for `meetCapV`, `meetRange`, `narrowStop`):
meetCapV at 0.25/0.45/0.6/0.7/0.85 m; meetRange near end at vr 30 vs 12 with v 80, vO 25, gap 500 (near end farther
with 30); hysteresis: gap 0.55→0.62→0.55 within 0.2 s keeps the cap, ≥0.8 for 0.3 s frees it; narrowStop with room
need−0.05 → no stop, need−0.15 → stop. Existing tests must stay green (some may assert the old cliff: update only those,
and list them in the report with the reason).
Verify: `tools/run_lua_tests.sh -j 6 test_vown test_vown_lane test_vown_meet test_vown_narrow test_vown_traffic`
(use the real file names that exist under tests/lua; the script has its own alarm; never run bare luajit).

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: keep new state/functions on VEH. English
code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits (sandbox).
~40 commands max; if clearly more, stop and report what is left. Report: changed files, tests, doubts.
