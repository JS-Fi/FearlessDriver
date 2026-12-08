# q127: the owner's flat-out drive on the two-way road (benchmark)

Log `beamng_earth_20261207_221929.jsonl`, ge_t 620-798, shadow drive, Covet, asphalt, half-width 3.8 m, data-mode traffic.

- Median 245 km/h, max 253, throttle over 0.95 for 95 % of the time, no braking. Fearless on the same road just before
  (ge_t 178-619): median 100 km/h, max 201, brake 17 % of the time. The road itself needs no braking; traffic does it.
- 24 cars of our direction passed in 165 s, three ways:
  1. the oncoming lane when it is free (own d about -2.5);
  2. the middle of the road, also with an oncoming car 1-2 s away (own d -0.2 ... -1.0 beside a lead at d 1.9);
  3. the right shoulder (own d 4.3 ... 6.5, 0.5-2.7 m beyond the asphalt edge) at 200-250 km/h, mostly with an oncoming
     car near: ge_t 646, 716, 743, 744, 760, 765, 766.
- It ended at ge_t 798.8 in a crash at 249 km/h behind a lead at 60 km/h with two more cars and an oncoming one close.

## What it asks of Fearless

1. The shoulder pass (q124) with no low speed cap of its own where the shoulder is level and wide: the owner's speed there
   is the road's.
2. Choice by time, as the owner does: left if free, else right, else the middle, and the brake only when none fits.
3. At 68 m/s a pass of a lead 390 m away fails with "horizon" (the return lies beyond the 600 m window); it is planned once
   nearer. Check that this leaves enough time (q122a item 3).
4. These passes are training rows for the later model that chooses the side and the moment.
