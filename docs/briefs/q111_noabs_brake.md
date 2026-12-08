# q111: a car without ABS brakes far better than the plan believes

## Evidence (data/pc/logs/beamng_earth_20261207_141346.jsonl, _142838.jsonl, the bx rally)
- stopCap of a car without ABS is fixed at NOABS_STOP_SHARE 0.35 of the emergency base (2.9 m/s^2 on asphalt, 1.8 on dirt).
  Telemetry over 0.5 s windows without damage: 8-9 m/s^2 at brake inputs 0.4-0.9 from 11-40 m/s. The plan drives such a car too
  carefully, and the pass model's input aBrk is wrong.
- The share is low on purpose (common/fearless/control.lua ~450): the Junker gives 0.41-0.49 of the base, a fake car 0.37.

## Task (vown.lua stopCap / stopCapStep, control.lua, common/fearless/profile.lua)
1. A measured value may raise the share of THIS car: from the braking windows stopCapStep already keeps (tyre deceleration less
   the slope, settled surface), also moderate brakings whose measured deceleration is above the present cap. The share =
   KEEP 0.85 x measured / the emergency base of that surface, taken from the median of at least 3 windows in separate
   brakings, never from one. Limits: 0.35 .. 0.85 of the base. Never from a crash, airborne, a steep or changing surface.
2. Kept in the car's profile (`brake.noabs`, with its sanity range), so the next run starts with it. A measured deficit lowers it
   at once as today, and also lowers the stored share.
3. Cars with ABS: unchanged to the last float. A car without ABS and without a measurement: unchanged.
4. Logged: the stop_cap event with why "noabs_up" and the share.
## Tests
A no-ABS fake that really brakes at 0.8 of the base: the cap rises after three brakings, is stored and loaded; the weak fake
(0.37) never rises above what it can do and still stops for the box 120 m ahead; a single freak window changes nothing.
