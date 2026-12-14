# q156o — the back-earlier case after q156n

## Case
q156n scene B's geometry (own front ~2.4 m behind the lead's rear, 24-25 vs 18 m/s, committed pass out past the
divider) with the lead 11 / 14 m ahead at the start (`q156nScene` s0 11/14, thr 6.91), an oncoming car 2.3-3.0 s away.
Main (q156n merged): s0 11 at ttc 2.3/2.6 contact out there; s0 14 at ttc 2.6 back only to x 0.14 at the meeting.

## Root causes (two)
1. `VEH.passSlackFits`: the way back was counted only with an exit speed >= 0.7 x the lead's. At s0 11 / ttc 2.6 it is
   out at tB 3.15 s, before the meeting while braking (tMB 3.80 s), but at v ~10 (< 12.6): refused, tBrake stayed
   huge, and way "a" won with a slack of -1.5 s. The car sped up alongside (24 -> 29 m/s), the gap return came 1.4 s
   later and the oncoming car met it at x -0.86.
2. `VEH.swerveStep` (q140A): with the way back taken (lock b, passEnd "back") the swerve started at once. Its "on its
   line" gate (|pr.lat| <= 0.6) passes because the return's line starts at the car; the line's offset at the meeting
   was still in the oncoming lane (-2.08), beyond the oncoming car's centre (-1.75), so the swerve went to that outer
   side (bound -4.27). The line held out there, the guard waited, the car stood at x -2.3 and was hit (the "lock b but
   no lateral return" of the q156n notes).

## Fix (branch q156o)
- passSlackFits: the way back also counts when it is out before the meeting (tB <= tMB) and the car does not stand
  before the exit (vX > 0; Codex P2).
- passEnd stores `st.passOutT` for a pass that crossed the divider; swerveStep starts no new record while
  `st.laneEntry` and within `VEH.LANE_AFTER_PASS` (6 s) of it; `VEH.laneBuilt` clears it once a build needs no shift
  (Codex P2: a car already back in its lane is not held off a needed swerve).

## Result
Scenes s0 11/14 x ttc 2.6/3.0 (new tests `vown pass q156o`): no contact, back in the own lane at the bumper gap 0
(x 1.40-2.26), min speed out there 5.8-7.8 m/s (no stand). A, B, C and edge as before. Without the fix 3 of the 4 fail.
Not reached: s0 11 at ttc 2.3 (tB 3.15 > tMB 3.11, way "a", contact as main). Without the 0.7 rule altogether scene B
stands and is hit, so it stays. Codex review (read-only): 2 x P2 + P3 fixed (above, and the min-speed assertion).
