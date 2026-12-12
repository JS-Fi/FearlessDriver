# q134: standing car on the road, the own AI waits instead of going around

Diagnosis from three drives. Logs: `data/pc/logs/beamng_earth_20261212_002243.jsonl` (etki, gravel) and
`beamng_earth_20261211_222755.jsonl` (11.12. evening, 0.4.23).

## Case A: gravel, car 25395, GE 1666-1727 (evade `reject empty`)

Layout (tr_car 1664-1668): road hw 3 (6 m wide). Car 25395 stands at route lat -2.15 (left edge, width 2.04,
class "parked" from 1667.9), 13 m ahead. An obstacle "id 8" (h 0.5 m, route lat about +1.2, hit at
(2143.6, 3531.1)) stands right beside it on the right; the own car had started to evade it on its left side
(`evade start id=8 side=L` 1657.35). At 1666.9 the parked-car probe (src=traffic) starts and the active
constraint of obstacle 8 is still in `ctx.list`.

The `empty` info shows two cuts: the new squeeze cut (gap 1.41 = squeeze margin 0.25 + half width + track) on the
parked car's right face (-0.55) gives `lo` 0.86; the old obstacle-8 cut (gap 1.76 = default margin 0.6 + ...)
on its left face (2.14) gives `hi` 0.38. 0.86 > 0.38, so the corridor between the parked car and the obstacle
is 2.69 m wide where the car needs 3.17 m. All four candidates (R, Rq, Rs, Rsq) fail the same way, constant for
60 s (empty_s 14.01 every retry, same numbers), until `data_recover stuck` teleports.

At 1777 (second visit, same place) the shoulder candidate `Rsq` is rejected `step` (height_dz -0.1 at s 60.8,
a ground step on the right shoulder).

Conclusion: not a stale record or wrong width. A real squeeze (parked car + a 0.5 m object, 0.65 m of total
clearance for a 2.04 m car), made worse by a solve that keeps the old obstacle's passing side (left of it) when
the new line could pass it on the right/shoulder. Not fixed here (design decision, see proposal).

## Case B: gravel, cars 25395 + 25523 + 25509 + 25412, GE 1777-1844 (evade `reject edge` x6)

tr_car 1780: four cars stand in a jam, 25395 (right lane, d +1.49, same way) and 25523 (oncoming lane, d -2.12,
SAME s) side by side, 25509 (oncoming, d -1.49, +8 m), 25412 (right lane, +11 m). Both lanes are occupied, no
oncoming-lane pass exists. The only way is the right shoulder: `Rsq` fails validate `edge`: the car's corner
would be at lat 5.67 where the edge map allows 5.34 (`edge_allow`, constant over 120 retries, edge_s 12.36);
at 1778 it was 5.39 vs 5.34. 0.05..0.33 m short on a flat shoulder that is accepted by the owner's rule.

Conclusion: a true two-lane jam; the shoulder pass is rejected by the edge allowance by centimetres. Not fixed
(design decision, see proposal).

## Case C: 11.12. evening, crashed car 24567, GE 489-537 (`pass skip "standing"` x10, no evade at all)

tr_car: 24567 class "stopped" (still on the own half), d +1.76, 10 m ahead, road hw 3.8 (7.6 m), oncoming lane
empty between passes. The pass planner logged `skip horizon` (489.8) and from 489.9 on `skip standing` every
5 s: `VEH.passYields` hands a standing car to the parked probe. In 48 s there was no `evade` event of any kind:
the probe never took the car.

Cause (reproduced in tests/lua/test_parked.lua, "q134"): `fearless/parked.blocks` accepted a standing
own-side car only as "same" when it faces the own way within the lead cone (`c > SAME_COS`, 35 deg) or as
"other" when it faces the other way (`c < FACING_COS`, 145 deg). A crashed car yawed across the lane (35..145
deg) is class "stopped" but neither: the pass yields it, the probe ignores it, the own car waits at
`veh_guard wait` until the stuck recovery.

Fix (this branch): a standing own-side car that is not facing the other way is a "same" blocker
(`c >= FACING_COS`). Facing cars keep 9b's rule.

## Proposal for A and B (needs a decision)

Both are "the only way is a squeeze that the margins refuse" and the car then waits 60-70 s for the teleport.
A standstill escalation, only for a car standing since `stuckWait` + N s (so it never touches moving traffic):
1. After ~8 s of standstill behind the standing car: drop the per-obstacle default margin of an active old
   constraint to the squeeze gap, and let the new solve replace the old obstacle's passing side (case A).
2. After ~15 s: let the shoulder allowance (`allowance`, cons.lua) grow by up to 0.4 m when the ground probe
   passes (case B: 5.34 -> 5.67 needed).
3. After ~30 s: crawl (squeezeV) over a low (<= 0.5 m) obstacle if the rest fails.
Needs the owner's decision on the escalation timings and on driving over a 0.5 m obstacle.

Recovery teleport (item 3): after `data_recover` the `lane_entry` maneuver (aim_jump 2.59, v 2.8, full lock) was
seen to spin the car 3x (`lost_control`) and `ai_refused off_route` 2x. Not changed here; a start along the
route heading would need the GE's recover to reset the line entry, which is not a small change.
