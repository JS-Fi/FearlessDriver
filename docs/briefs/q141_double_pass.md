# q141 double pass, head-on at ge_t 981 (0.4.29 log 20261213_012516)

## Decision chain (log 965-981)
- 969.0 pass start (attempt 10 after 9 rejects: sight, divider, pass_long, lead_braking). The plan WAS a two-lead
  pass: ids 2 = lead 24662 (21.5 m/s, 35 m ahead) + 24754 (18 m/s, 85 m ahead, sLead 51 m), dPass 330, tPass 7.7 s,
  need 814 m, sight 265 m, sight_by "bold" (floor 69, hardMin 88 m, div 6.7 m: committed after 0.3 s).
- Own full throttle 24.5 -> 36.4 m/s (road speed, the pass profile has no lower cap). 24662 alongside 973.6, behind 974.6.
- 974.85: oncoming 24781 (15.6 m/s) first tracked at ~190-207 m (tracker reach), closing ~51 m/s = 3.7 s. Plan end was
  still ~140 m / 3.9 s away -> (a) refused, (b) refused "alongside" (24662), slot return refused "front" (24754 ~23 m
  bumpers ahead, closing 15 m/s, braking after the 0.5 s reaction), lock "none", noneWay "guard".
- Throttle stayed 1 until 975.4 (guard trigger tc 3.15), brake 975.7 at ~6.2 m/s^2. 24754 alongside 975.9-978.3, own then
  behind it but 24662 closing from behind (slot gone, "rear"); stood in the oncoming lane at 10 -> 0 m/s, 24781 hit it at
  981.1.

## Root cause
Not a missing id and not a sight misread: the sight (265 m) is more than the customer's clean bold passes (82-232 m of
needs 306-703, style.boldSightShare) and the plan did include both leads. The pass is bold by design: it trusts the
unseen road beyond the tracker reach (~200 m). With 36 m/s own + 15-25 m/s oncoming that is 3-4 s of warning, while a
2-lead pass has no way out for ~4-5 s once the first lead is passed (the slot between the leads shrinks 15 m/s; the way
back behind lead 1 is gone). At 974.85 neither way on nor back existed; any abort was already lost. Contributing: the
slot return judged the car as braking after a perception reaction although the pass itself decides to brake into a slot
it has followed for seconds (~8 m at 15 m/s closing); and the car kept full throttle 0.5 s into "none".

## Change (minimal)
1. `VEH.passGapNow` (vown.lua): a slot refused only on the front is judged once more with the braking starting this
   frame (no reaction); fits -> info.now, the existing back "gap" + gapEaseOn brake into the slot at stopCap.
   Flag `VEH.PASS_GAPNOW_NOW = false` restores the old rule (tests).
No sight/need change: raising the bold floor for platoon passes would contradict the customer's clean passes.

## Not done (options for the customer)
- (a) bold floor for >= 2 leads at ~0.4 x needSpawn (here 285 m > 265 -> refused); costs his clean platoon passes (0.10-0.15).
- (c) cap the pass speed: slows the pass, longer exposure; rejected.
- Brake at once on "none/guard" with an oncoming car ahead (VEH.passNoneCap deliberately never brakes below own speed).

## Tests (tests/lua/test_vown_pass.lua, "q141")
- unit: slot front gap 20 m, closing 15, stopCap 7: fits only with the braking from this frame; 14 m refused either way.
- scene (two leads, oncoming 190 m ahead at 15 m/s, 3 front gaps): no contact. The 104 (gap ~20 m, closing 18) scene is
  unrecoverable by design (contact), documented, not asserted.
