# q136: why the AI never passes on the near-side shoulder (analysis of the 11.12. logs)

Read-only analysis; nothing in code was changed. Marked: [M] measured in the logs, [C] read in code, [I] inferred.
Logs: `data/pc/logs/beamng_earth_20261211_*.jsonl`. Scripts were throw-away (python3 streaming over `w_pass`, `w_tr_car`, `pass`).

## 1. How the owner's drives are marked, and which files hold shoulder passes
- [M] A shadow drive = `ge_state` "manual" with the `w_*` records (`w_pass`, `w_tr_car`, `w_path`, ...; `brain/acceptance/overtakes.py:read_shadow`).
  The AI's own near-side planner is NOT run in shadow: all 169 `pass` events with side "near" (phase "skip", `why` near_*) have `ge_state` "driving"
  (also in 231117: 0 near events in "manual"). So there is no AI verdict for the owner's passes; only the geometry can be compared.
- [M] `drv` "player" rows (the older telemetry marker) are only parked/crawling rows (speed <= 8 m/s), no passes.
- [M] 233319_2 has no `w_*` records at all (the car drove in "driving" for 11908 rows, "manual" 372 rows, no pass beyond hw): no owner pass there.
  234117 has one clean shoulder pass (ge 581-584). Tonight's other shadow data with shoulder passes: 222755 (3) and 231117 (the first 8 episodes
  are mostly junk: off-road crashes at hw 3/7.6, ge 130/214/348/372; only ge 73.5-75.2 is a plausible one).
- Detection: `w_pass.dOwn` (own lateral from the route centre line, right +) > `hw` + 0.2 with v > 8 m/s. `analyse()`'s side "near" (231117: 5 of them)
  is NOT a shoulder test: those have own d 2.6-2.8 with hw 7.6 (a 4-lane road, the "near" lane), not beyond hw.

## 2. The owner's shoulder passes (hw = the map's given half width, d = body centre from the route centre line)
| file, ge_t | v own | passed car (v, lane d) | peak d / hw / beyond hw (centre; outer side +0.95) | body gap to car | start gap | ground |
|---|---|---|---|---|---|---|
| 222755, 705-707 | 36-38 | 8-10 m/s, d 1.9 (id 24674) | 6.5 / 3.8 / 2.7 | 2.7 | 19 m at first out sample (dsmin 4) | asphalt then grass |
| 222755, 719-723 | 79-88 | 17-24 m/s, d 1.9-2.0, 3 cars in one go | 8.9 / 3.8 / 5.1 | 1.7 -> 5.0 | 113 m (first car), out to 8.9 while beside | grass |
| 222755, 806-808 | 14-16 | stopped car 24567, v 0-1, d 2.72 | 6.3 / 3.8 / 2.5 | 1.7 -> 0.4 | 17.8 m | grass |
| 234117, 581-584 | 14-18 | 7-13 m/s, d 1.4, 3 cars (43820, 43638, 43611) | 9.3 (8.9 at 582.7) / 2.8 / 6.5 (6.1) | 3.9 -> 5.5 -> 1.4 | 88 m | grass, dirt_dusty |
| 231117, 73.5-75.2 | 10-20 | 15-17 m/s, d 2.1-3.9 | 5.1 / 3.8 / 1.3 | 0.8 -> -1.2 (touching) | 52 m | asphalt (a wide 3-car go, not a real shoulder) |
- [M] Out beyond hw: 2.5, 5.1, 2.5, 6.1 m (centre), i.e. the car's outer side 3.5-7 m beyond hw. This is more than the q124 median (1.4 m centre).
  Gap to the passed car is often large (3-5 m): the owner takes more room than the planner asks (side 0.5).
- [M] The lane centre of the passed cars is d 1.4 (hw 2.8) and 1.9 (hw 3.8); oncoming -1.9 (hw 3.8, median over 104 samples) and -1.38 (hw 2.8):
  symmetric. The route centre line on these two roads is NOT offset by ~1.2 m [M, 222755 and 234117]. No evidence for suspect (a) here.
- Shadow verdicts at the same time are only the far-side `w_pass` verdicts (pass / divider / sight / horizon / lead / oncoming), no near_* reason.

## 3. What the planner needs in these exact cases [C + arithmetic]
`shoulder.lua:190-193`: in every 2 m step the room e must satisfy `e >= u + ego.hw + edge` (u = uOut = leadOuter + side 0.5 + 0.95; so e >= leadOuter + 2.7)
and, while held beside the car, `e - uCar >= strip 2.8` (uCar = lead lat + lead half width, :126; so e >= leadOuter + 2.8).
| case | leadOuter (d + ~1.0) | e needed | beyond hw needed | e the probe gives, flat only (hw + 1.0) | e with widening (hw + 3.0 - FLAT_PAD 0.3) |
|---|---|---|---|---|---|
| 222755 (hw 3.8, lane d 1.9) | 2.9 | 5.7 | +1.9 | 4.8 -> "narrow" | 6.5 -> fits |
| 234117 (hw 2.8, lane d 1.4) | 2.4 | 5.2 | +2.4 | 3.8 -> "narrow" | 5.5 -> fits, barely |
| 222755, lead d 2.72 stopped car | 3.7 | 6.5 | +2.7 | 4.8 -> "narrow" | 6.5 -> borderline |
- [C] `VEH.nearRoom` (vown.lua:12712-12740): `e = max(f, p.hw)` with `f = wide[i] or flat[i]`. `wide` = `outerLaterals.xR/xL` exists only when the material
  proof `p.mxR` reaches beyond the outer survey (`edge.lua:1590-1595`, needs FLAT_MIN 3 flat records within +-5 m, mxCap by the material extent, and no bad record).
  `matext.lua:1-12`: the proof is "ground carrying the route point's OWN groundmodel". Shoulders here are grass / loose / dirt (w_pass.surf GRASS, DIRT, DIRT_DUSTY,
  GRAVEL; `w_path.mat`: i = bngEarthGroundAsphalt, o = Asphalt|Loose, f = Asphalt|Lawn|Loose|Dirt) so the proof rarely holds and `fR` stays at the outer survey's
  flat reach hwE + OUTER_REACH = **hw + 1.0** (`edge.lua:212`, `:540`). Then e = hw + 1.0 < needed hw + 1.9..2.7: "narrow" by construction.
- [C] Even with a full proof the cap is hwE + EXT_MAX 3.0 minus FLAT_PAD 0.3 (`line.lua:138,142`; `line.lua:320`), i.e. +2.7: marginal for the owner's cases and
  below what he drove (outer side 3.5-7 m beyond hw).
- [M] `near_narrow` is the largest group (74 of 169 in 222755; 177 over four files, `at` median 94 m ahead, min 24, max 368) and `near_unknown` 53 (median 322 m, i.e.
  the survey does not reach that far: edge reach 200-300 m, `nearRoom` asks up to 450 m). near_late (38), near_drift (28) and near_speed (14) are real
  but secondary: near_speed needs v >= lead + 10 (the 234117 pass at 14-18 m/s beside 13 m/s cars had a surplus of 1-5, so that planner would say "speed" for the
  later cars; the owner's surplus there was far below the module's ABS 4).

## 4. Which suspect
- (a) centre line off by ~1.2 m: not seen on these roads. Lane centres are symmetric (+-1.4 / +-1.9). Cannot be excluded elsewhere (screenshot), but it is not what
  makes 74 "narrow".
- (b) HW_MAX = 6: applies only where hwE >= 6 (edge.lua:539-540 skips the outer survey; vown.lua:12730). Here hw is 2.8-3.8, so not the cause. (hw 7.6 roads exist in 231117 and are
  outside the model: the 6 m cap makes e = hw there; the shoulder is simply not surveyed.)
- Most likely cause: **the surveyed room beside the road is hw + 1.0 m (no material proof on grass/dirt shoulders), while a pass needs hw + 1.9 .. 2.7 m** (strip 2.8 and
  lead outer edge). Contributing: `strip` 2.8 vs `side + body + edge` 2.7 (:192 is stricter than the track check), `surplus` 10 (the owner's passes at 14-18 m/s beside 7-13 m/s cars
  are refused as "speed"), and the survey reach (near_unknown). [I: no e / hw / fR / xR is logged, so this is derived from the probe's code and `w_*` geometry, not measured.]

## 5. What the logs cannot show
- The AI near-side verdicts only exist in driving state and carry no numbers (`pass` events: `why`, `at`, sometimes `vNeed`; vown.lua:12843 returns `"near_"..res.why`).
  Not logged: room e / eP / hw / fR / xR / mxR per sample, the required e (needOut), uCar, the failing sample, whether the sample was widened, `nearRoom` sample count.
- Shadow rows do not run the planner, so owner passes and planner verdicts at the same place cannot be compared at all.
- The AI-driven near skips have no position (only `at` = distance), so they cannot be matched to the road places where the owner passed.

## 6. Smallest change that proves the cause (for the next drive)
1. Logging only, in `vown.lua` where a near plan fails (:12843 and the `passLog` near skip): add to the `pass` event `eFail` (room e at the failing sample), `need` (needOut), `uCar`,
   `hwF` (hw at the fail), `wide` (bool: the sample was widened), `fR` (flat extent), `mxR`, `rn` (room sample count), `s` and the own world `x,y` (so it can be matched to the road).
2. Run the near plan also in shadow ("manual", no control) once per second beside a lead, and log it as `w_near` (+ the same fields and the owner's actual `dOwn`, `hw`): a
   direct plan vs owner comparison with e at the owner's real positions.
3. Log in `w_pass` (4 Hz) the room at the own s: `e`, `eP`, `hw`, `wide`; it shows whether the probe reports hw+1.0 where the owner drove 4-7 m out.
After one drive with (1)-(3): if `wide` is false and e = hw + 1.0 at the owner's passes, the cause is confirmed; the fix is then a different matter (accept a flat outer survey
without the material proof out to hw+EXT_MAX when the surface is a drivable material, and/or loosen strip to side+body+edge) and needs its own brief.

## Not done
- No numeric replay of `shoulder.plan` over the logged passes (no luajit by limits); the table in section 3 is hand arithmetic.
- 231117's other episodes (ge 130-140, 214, 348, 372) were not read in detail (they look like off-road crashes at 3-28 m beyond hw, not shoulder passes).
