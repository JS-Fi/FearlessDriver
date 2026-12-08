# q120: dodge a car that suddenly turns or stands across the road, also onto the shoulder (after q115 and q117)

Customer 7.12. 18:00: "in at least one case Fearless would have had room to dodge a little to the left of such a surprise U-turner".
- Most likely case: 174851, ge_t 454.4-458.6 (Covet). The own car at the end of a pass in the left lane (d -1.8 .. -2.0), the passed car beside it on the
  right (d 2), car 24974 first across the road 150 m ahead, then coming slowly (24 -> 9 m/s) at d -2. The AI braked 37 -> 7 m/s for 3.5 s in
  a straight line and hit it: no evade event at all. Free: the left shoulder (and, once braked, the gap behind the passed car).
- Today: cross.lua only yields (brakes), veh_guard brakes and picks an offset within blo .. bhi (the road), the evader dodges standing obstacles.
- Wanted (the customer's order, 7.12.): FIRST dodge, without braking, when a step aside alone clears the car; only when that does not look
  like enough, brake WITH the dodge (brake and steer together within the grip); braking alone only when no side is free.
  So decide early: the dodge is weighed as soon as the conflict is seen, not when braking has failed. Sides: the other lane when free, the
  paved or level shoulder (surveyed ground; q113 room, edge probe), behind the passed car. The smallest step that clears the car and
  where it will be (a U-turner keeps moving: pass behind it when that is shorter). At speed the step is gentle enough not to lose the car.
  Never over a median, never into a nearer oncoming car.
- Log the options and the choice (q109: obstacle dodges are to be learned later).
- Tests: the case above with and without a free shoulder; a U-turner from the right kerb, from the oncoming lane; one that stops half way. Each: speed kept when the dodge alone is enough.
- Also (7.12. 19:40-19:46, the owner hit fences from the shoulder at about 140 km/h): test that the radar / edge probe sees a narrow fence end pointing at the
  car on the shoulder early enough at 40 m/s before a shoulder lane, a shoulder pass or a dodge uses it; rays may pass it on both sides.
