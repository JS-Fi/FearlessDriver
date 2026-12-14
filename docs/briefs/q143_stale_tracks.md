# q143: a frozen traffic track held the car at a closed corner for 12+ s

Log: `data/pc/logs/beamng_earth_20261213_012516.jsonl` (mod 0.4.29, Earth, right-hand traffic, covet).
Fix on top of 0.4.32.

## Decision chain (ge_t)

- 838.7 car 24781 (oncoming, 23 m/s) passes the own car; 845 it is "behind" at s -29 and then jumps to d -145 (it
  left, then traffic respawned it: same id, a new track generation).
- 856.8 `meet` skip "wide" for 24781 (it is back, oncoming, ds +17).
- 857.5 `tr_car`: 24781 oncoming, s 17.14, v 10.7, d -3.46. The own car is at s 12.4, creeping to a stop at a junction
  mouth (`corner` events `junction: true, mouth: true`).
- 858.57 s 9.79, v 11.3. The own car's speed 0.19 m/s.
- 858.83 `veh_guard wait`, id 24781, reason `corner` (VEH.waitReason: `st.cornerWait`, the lane mode's closed corner,
  VEH.cornerWaitStep). Plan: `lim: corner_wait`, `trk_why: guard`, `veh_wait: 1`, v 0.
- 859.6 - 874.9: 24781's track reads **s 9.48 in every `tr_car` (once a second), 15 s**, while its reported speed is
  10.3 - 13.5 m/s (a smooth, plausible signal) and d creeps only -3.33 -> -1.89. The own car stands at s 9.91, so the
  track is 0.43 m behind the own centre (ds -0.43) and oncoming (cosPsi -1). A car doing 11 m/s moves 165 m in that
  time. Meanwhile the other cars (24156, 24662) move normally in the same reads (s -87 -> -60 ...), `traffic`
  events say `tracked 3, objects 4` all along: the reads were not bad, the track was refreshed (`w_pass picAge 0`).
  So it is not a stale track in the "not updated" sense: a fresh position that does not follow its fresh velocity.
- 870.56 the owner takes over (`override brake`): ~12 s of waiting, no `go`, no escalation.

## Why it never ended

- VEH.cornerClear (vown.lua) closes the corner for an oncoming track when its front, taking `vO = speed * -cosPsi`
  (11 m/s > CORNER_CLEAR_VMIN, so no "behind or beside" exemption: `lo = -inf`), reaches the conflict span within
  the clearing time. Position ds -0.43 and a speed of 11 m/s: always "arriving". It never clears while the speed
  is read as 11 m/s.
- The standstill escalation (VEH.escalate, q134b/q140) only runs for a standing blocker of the parked probe
  (`tr.speed < TR.STILL_V`, `obs.d <= ESCALATE_NEAR`). A corner wait is not that probe's, and the track "moved" at
  11 m/s, so `stillFor` stayed 0: no level, no clock. The guard's standing latch (GUARD_STAND_S) also reads
  `stoodFor`, which needs a still track. Nothing in the chain looked at the fact that the car had waited 12 s for
  a car that was not going anywhere.
- traffic.lua had no check of the velocity against the observed travel. 0.4.25's fix ("no phantom full stop for a
  far car just respawned by traffic") is the `spawn` / `vUnk` logic: a respawned track's first samples' speed is
  unknown until VUNK_S (0.9 s) or a faster sample. It covers the first second of a track, not a track whose
  position later stops following its velocity. 24781 passed that check (it was respawned at 845, well before 857).
  So this is a gap, not a regression of 0.4.25.
- Secondary: `opts.keep` (a read that missed a car: vtraffic's `bad`) retained every unseen track for ever
  (`not keep and ...` in M.track). Not what happened here (the reads were whole) but the same kind of hold: a
  track that is not refreshed would sit at its last place with its last velocity for as long as one object stays
  unreadable.

The GE side is not involved: the vehicle reads `mapmgr.getObjects` itself (vtraffic.readObjects); there is no `tr_car`
feed from GE. Whether the game really froze the object's position (a deactivated or pooled traffic car whose velocity
is still reported) cannot be told from the log; the tracker must not depend on it.

## Fix (traffic.lua, minimal)

1. Velocity vs travel: per track a window of STALL_S = 2 s accumulates the reported speed's travel and measures the
   position's progress from the window start. If the reported travel is at least STALL_MIN_M = 6 m and the progress
   is under STALL_RATIO = 0.15 of it, the track is `vStall`: its velocity and speed are the observed ones (0), so
   `stillFor` runs and everything that treats a standing car (class, cornerClear's standing branch, the standing
   waits, the escalation clocks, GUARD_STAND_S) now sees one. The flag is re-evaluated every window; a track whose
   position moves with its speed again gets its speed back within 2 s. A respawn or jump starts a new track and a
   new window. vtraffic's `tr_car` entries carry `stall = 1` for the next log.
2. `opts.keep` retains an unseen track at most KEEP_MAX_S = 8 s (LOST_S = 1 s otherwise): a track that is not
   refreshed cannot hold the car for ever.

With the ghost at ds -0.43 and speed 0, cornerClear's own standing exemption (`tr.ds + len/2 < max(dA, ownLen/2)`,
stop-047 L-M2) lets the corner clear (2.23 < 2.30 for the covet's dims, narrow but it is the existing rule for a
standing car beside the own). A standing blocker is then escalated by the existing q140 clock.

Not changed: the q142 lane tolerance, the swerve code, passnet weights, versions and docs.

## Tests

`tests/lua/test_traffic.lua` (q143): the frozen track gets speed 0 and `stillFor` after the window and its speed back
when it moves; a moving car at the same speed is never flagged; keep drops a track after 8 s; VEH.cornerClear is
closed for the fresh 11 m/s track and clear for the stalled one. All three fail on the old traffic.lua.

## Open risks

- The 2 s detection delay: a corner wait still lasts ~2 s longer than needed for such a ghost.
- A real car that is genuinely stuck while its wheels spin (reported speed high, position still) is now "standing",
  which is what it is.
- KEEP_MAX_S: a persistently unreadable object makes every other track age out after 8 s during a long bad read
  (they were kept for ever before).
