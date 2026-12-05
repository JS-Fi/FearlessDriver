# Brief: queue 57 — permanent standoff at a T-junction mouth

Read HANDOFF.md first (queue item 57). Customer 2026-12-05
12:05: a game car turned onto our road and stopped in the junction mouth facing us (track 27483: oncoming, v 0,
d −1.05, s 7.9). Log data/pc/logs/beamng_earth_20261205_115036.jsonl ge_t 2872–2911+: corner_wait → narrow_stop
(need 2.73, room 1.89 by the corridor) → evade reject "edge" → backoff start "faceoff" → the backoff ends after 0.6 s
because the other car moved (stop "other_moves") → it stops again → `backoff skip "used"` → we stand forever.

## Part B — implement: the standoff retry (vown.lua)
- `VEH.boDecide` (~8440): `if st.boFwdNeed then return VEH.boSkip(c, id, "used", face) end` — after one back-off the
  next needs `bo.back + BO.FWD_FREE` metres driven forwards (`VEH.backoffStep` ~8571, set ~8638 and in boStop).
  When both cars then stand still nobody ever drives forwards, so the lock is permanent.
- Change: also clear the lock when the own car has stood (st.boStand) and the face-off car has stood still
  (st.boOnc) for `BO.RETRY_S` (6 s) since the last back-off ended, at most `BO.RETRY_MAX` (3) back-offs per face-off car
  and generation (count on st, reset when the meeting car changes or we drive forwards FWD_FREE). Log the retry
  (`backoff` phase "start" with `retry = n`). `VEH.boSkip` logs once per car+reason: a retry must still be able to log
  its later skips (e.g. include the retry count in the key).
- Check that the "other_moves" stop path also sets the lock the same way (so the retry covers it).
Tests: extend the back-off tests (grep tests/lua for `boDecide` / `backoff`): one back-off, ends by other_moves, both
stand 6 s → second back-off starts with retry 1; after RETRY_MAX no more; driving forwards FWD_FREE resets the count.

## Part A — analysis only (no code): the junction mouth corridor is narrower than the asphalt
The narrow stop's room (VEH.narrowSpan / VEH.narrowStopFor ~7493) used the corridor (green dots in the debug view);
the pictures show it cutting the junction's widened corners while there is plenty of asphalt. Find where the corridor's
bounds come from at a junction mouth (route hw, edge probes / edge map, turn band `VEH.turnBandAt`, the L3b /
TURN_LANE_WIDE work that is switched off — grep `TURN_LANE_WIDE`) and report in ≤ 15 lines: why the widened corner is
not in the room, and the smallest safe change that would count it (which function, what data). Do not implement it.

## Verify
`tools/run_lua_tests.sh -j 6 test_vown test_vown_backoff test_vown_narrow` (use the file names that exist; the script
has its own alarm; never run bare luajit).

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: keep new state/functions on VEH. English
code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits (sandbox).
~35 commands max; if clearly more, stop and report what is left. Report: changed files, tests, Part A findings, doubts.
