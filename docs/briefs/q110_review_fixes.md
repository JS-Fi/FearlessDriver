# q110 / q111 / q112: fixes from the Codex review of 7.12.

Each with a test that fails before the fix. Verify the scenario first; if it cannot happen, say why and leave it.
1. farroute.lua ~478 (legBad's end): `nearest` may take a LATER pass of a looping route for a leg's end, and a good straight
   becomes a loop. Take the first pass: the candidate along the driving direction nearest to the expected progress (leg length).
2. roadline.lua ~97: beside a gravel road, an asphalt road 7 m away (its edge 4 m off) is taken for the road. A paved run that
   does not hold the point needs its near edge within 3 m of it, or continuity with the previous accepted section. A
   run found only by continuity must not walk away from the line (OFF_MAX stays).
3. farroute.lua ~512 (rejoin): a point of the parallel carriageway 7 m away is taken as the rejoin. The rejoin also needs the local path's
   direction there and its next ~30 m (short legs too) to follow the polyline, with no growing offset; offset > 4 m: only if it stays constant
   and is the local map road's own known offset before the bad leg, else not.
4. window.lua ~95 (fillLanes): a repaired stretch between two one-way points is filled one-way; it may be a two-way road. Earth points of
   a repaired run carry a mark (as hwNone does) that leaves their lanes unknown. Other gaps as they are.
5. farroute.lua ~549: the 10 m grid cuts sharp corners. Keep the polyline's own vertices where it turns >= 15 deg (stable s values: the same
   in every window), through the centring too.
8. vown.lua ~1287 / control.lua noAbsStep: the forward speed falls in a slide without any braking. Measure with the car's whole
   speed and drop a window with a slip angle over 8 deg.
Not now: 6 (a right U-turn held up to 8 s: accepted), 7 (the last 4 m to a goal on a side street: accepted).
