# q115 review fixes (Codex 7.12.), the senior's decisions

Bold driving stays: no scenario of test_lanepick may get clearly slower (weave 14.3 s, 70 m/s past one car without lifting, shoulder at 70 m/s).
Paths under mod/fearless_driver/lua. Line numbers from commit 1d5b197.

1. A braking car outside both the leads and the guard (lanepick.lua lead ~293-349, vown.lua laneGuardSkip ~2839). A car in the car's present way
   (the bodies overlap sideways now) that brakes harder than 3 m/s^2 (tr.accel, passed on in lanePickCars) is never "skip", unless the change
   under way parts the bodies in time with its braking counted. laneGuardSkip: the distance counts the car's braking too:
   skip only when ds - bodies > T * (v - vq) + 0.5 * brake * T^2 + 2 with T = 1.2 s. A standing car seen far ahead is still passed without lifting.
   Test: own 30 m/s, the lead 14 m ahead at 20 m/s and braking at 7, the neighbour lane closed: guard or lead brake starts in that round.
2. line.lua laneCentres (~621-637): the index walk starts at the car's projection (forwards from there; backwards behind it), not at the window's
   first sample. Test: a window with 2 lanes behind the car and 3 from the car on, the middle lane picked: the line stays in the middle lane.
3. An urgent change (dwell 0) skips ego.may (lanepick.lua ~300-330): split it: the lanes must go on (lf >= 2 at least up to the target lane, lb 0,
   known) for EVERY change over its whole length; only the bend check may be skipped when urgent. The same for a "return" from the
   shoulder except that it may always go back into a lane. Test: the road turns two-way 60 m ahead, slow lead: no change.
   Also line.lua applyEntry (~788, ~1110): the old line is not kept on the oncoming side where the new samples are two-way.
4. Shoulder of unknown length (vown.lua ~2686, LANE_SH_M): keep the rule, but make the unknown part rare: GE's material range (main.lua
   M.materialExtents, matext RANGE 300) grows with the speed on known one-way roads: clamp(8 s x speed, 300, 600) m. Mind the lookup budget and
   the cache (measure lookups and ms in the test rig; a resent window must stay cheap). And a nil within the known range (a bridge
   mesh, a cut budget, a fade) ends the shoulder there: only a nil beyond the sent range counts as "goes on". If the car has no way to know the
   range, send it or use the last point with extents on either side.
5. vown.lua windowOpts / laneTag / laneBuiltFor (~2664, 2851, 4738, 7549, 7577): a lane line is built only from a pick that VEH.lanePickOn accepts (or
   one under STALE old in the same frame); the pick is dropped when the coordinates rebase; path.laneTag only when the lane solve succeeded.
6. speed.lua p.chg (~130, 249, 302): the 1.6 x counts for the corner speed only; the friction ellipse for braking uses the normal side limit.
   Check the scenarios: if the car then brakes or lifts in changes, report instead of forcing it.
7. The fallback pass on a one-way road may not use the median-side shoulder: after matext.unpack in the car, drop p.wl (right-hand traffic) or p.wr
   (left-hand). mxL / mxR stay as they are. Test both traffic sides.
8. lanePickCars built once per observation and shared by the pick, the leads and the guard; changeTime per lane pair once per plan.
