# q134c: level-3 crawl over a low static obstacle

Owner decision 12.12. ("Yes, all 3"): after ~30 s of standstill behind a standing car (escalation level 3), the car may
crawl (squeezeV, 3 m/s) over a low (<= 0.5 m) obstacle when nothing else works. Never over a vehicle.

## Measurement (s35 mapping)
- Class: the radar (`vobstacle`, `obstacle.lua`) casts `castRayStatic` only: static rays ignore vehicles, so every radar
  constraint is static geometry. Vehicles reach the evader only as parked ("veh:n") or pass ("pass:n") records;
  `VEH.escalateMovable` already accepts only constraints whose id is neither. Dropping only movable constraints can
  never drop a vehicle.
- Height: the swept ground probe casts one downward ray per line (lines <= 0.5 m apart, samples every 0.5 m); an
  obstacle top under a line reads as ground, `dz = g - zRef` is the measured top. The scan chords at a height above the
  measured chord-boundary ground catch anything taller (incl. narrow posts between the downward rays).

## Design
Probe (probe.lua, vobstacle.lua): opts `over = <max top m>` (only with the swept crawl probe). A positive dz up to `over`
passes the height / step / slope checks (a box edge is a step of its height); negative dz (ditch) keeps the crawl limits.
The scan uses `OVER_HEIGHTS = {0.6, 1.2}` instead of the crawl's {0.35, 0.7, 1.2}. The result reports `top` (largest dz
seen). Whole probed line, positive side only (hobby project: simplest).

Evader (evader.lua, cons.lua): at `escLevel >= 3`, a candidate whose solve failed (TWIN_FAIL) gets an "over" twin
(`c.over`, reason suffix "o"). Its solve list carries every movable active constraint as a copy with `over = true`:
cons.lua's solve / validate ignore it for clearance, `CN.caps` still applies its `vCap = squeezeV` over its range. The
solution's `escNeed = 3`; its ground probe is the swept crawl probe with `over = EV.OVER_MAX` (0.5) and `ctx.sweep(line)`.

## Implemented (s35)
probe.lua `M.OVER_HEIGHTS`, `M.OVER_KERB`, `M.overPass`, result `top`; vobstacle forwards `over`; evader `M.OVER_MAX`,
over twin (`addTwins`, `overable`, `planSolve`), over solutions sort after every other pass, never cached/shifted, probe from
the rear axle; cons `clearing(list)` in apply / validate / cutStart. Log: evade start `over`, `esc_need`, `over_top`.

Codex review (5 serious):
- 2 FIXED: the over probe accepts low obstacles along the whole line, so the whole over run is capped at the squeeze speed
  (solution caps `{-1e9, 1e9, v}`, committed `rec.overV`, vown's driving caps).
- 3 FIXED: an over candidate needs level 3 even if no movable constraint is left when it is solved (`need = 3`).
- 4 FIXED: a committed over copy in the next decision's list is a plain constraint again for a non-over solve.
- 1 ACCEPTED: an obstacle 0.5-0.6 m tall and shorter than the 0.5 m sample spacing can slip between the downward rays and
  under the 0.6 m chord (tolerance 0.1 m).
- 5 ACCEPTED: a drop off a raised slab into a shallow ditch passes in over mode; driving off a 0.5 m box is the same drop
  by design.
