# q114: junctions read from both sides of the map, without fewer passes

Customer's line (29.11., 7.12.): bold passing everywhere, crashes acceptable; a rule must not make the AI timid.

## Background
- The game keeps an edge on ONE node, so isJunction / WIN.junctionLegs (main.lua, window.lua) miss many real junctions.
  Ready fix, not in use: docs/briefs/q112_junction_legs.patch.txt (line numbers are old; the tree has moved on).
- fearless/pass.lua finish (~line 785) refuses every pass over a point with junction = true, in every mode. With the fix that
  would refuse passes at each farm road and each motorway ramp.

## Task, in this order
1. List who consumes `junction`, the `junctions` list and `jlegs` (GE and vehicle) and what each does: slower approach, crossing
   yields, corner width, the pass rule. Which of them would act on a newly seen junction when the car drives straight through it?
2. The pass rule, bolder:
   - mode "lanes" (own direction's lanes): a junction never refuses.
   - mode "oncoming": only a main crossing refuses: a crossing leg at least as wide as the own road (the map's radius; a margin
     for noise). Side roads, farm roads, ramps: free. A junction whose legs are unknown: as today (refused).
   - A tracked crossing or turning car still stops a pass through the existing checks (reserve, watch): do not loosen those.
   - The leg data must reach the planner through what is already sent to the car; no new wire field if jlegs is enough.
3. Apply the patch. Driving straight over a minor junction with nobody there must not slow the car down compared with today.
   If a consumer from item 1 would do that, limit it to main crossings or to tracked cars, and say so.
4. Log: the refusal keeps why "junction"; add the leg's width so the next logs can judge the limit.

## Tests
Single-sided fake maps: the patch's T test; a lanes pass over a ramp's junction goes; an oncoming pass over a narrow side road goes;
over an equally wide crossing it is refused; unknown legs refused; straight over a side road at the same speed as without it; a
crossing car tracked at the side road still stops or delays the pass.
