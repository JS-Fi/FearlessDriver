# Brief q78: narrow meetings — slow past instead of stopping dead

Repo root (main). Vehicle Lua
`mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` (~13.7k lines; grep, read ranges; at Lua's 200
top-level-local limit: new helpers/constants in VEH.*), `common/fearless/line.lua`, `meet.lua`, `style.lua`.
Customer line (HANDOFF 69, 78): bold; squeeze past when it physically fits, a scrape is allowed; no needless
waiting. Code, comments, test names English. Left-hand traffic (rhd) and right-hand traffic both supported.

## Diagnosis (0.4.19 log 20261206_122824; 5 of 12 customer "bad" marks)
The car had physical room in every case (road edge to the oncoming body's near side minus own width:
0.64–1.75 m spare), yet stopped dead from 20–30 m/s:
- need = 2·hw + 2·meetSpare (vown ~8112; meetSpare ~10035 = style.narrowSpare 0.15 when meetHolds, else
  NARROW_SPARE 0.3 ~1445) → 2.53 / 2.83; room = narrowSpan/narrowRoom (~9767, ~9871) measured from the own
  outer side at the road edge to meetEnv's near side (meet.lua ~134-168), which adds 0.44–1.58 m of envelope
  (corner term, rate·t up to guardHorizon 4 s, non-holding pad 0.2 + rate 0.15) — larger than every shortfall
  (0.10–0.42 m).
- Stop made at room < need − NARROW_STOP_TOL 0.1 (~8042, ~8182), released "fits" at room ≥ need at once
  (~8134-8144) → flapping every ~0.5 s, speed pumping 36 → 8 → 25.
- Drift to the centre: a narrow sample's inner bound opens to LANE_NARROW_CROSS − hw = −0.82 (line.lua
  ~909-915; a normal lane −1.42 ~917); the hug (line.lua ~935) needs VEH.narrowHug() (~2650), which is false
  until a stop is made → line and car move 0.4–1.3 m toward the centre while braking.
- Self-lock after stopping: blockEntry samples (line.lua ~647-707: the slide from own d to the hug corridor
  does not fit in 2 m) read room 0 in narrowRoom (~9893, ~9907-9909) → the guard's "go" lasts 0.05 s, the stop
  is re-made (7× at 1683–1699).
- Item 69 squeeze dropped when the meeting pick moved to a car queued behind (~8062: a squeeze lives only while
  m.id/ns.id = sq.id; narrowPassId cleared ~8052).

## Fixes (in this order; each with a test)
1. Slow band instead of a stop: VEH.NARROW_SLOW_TOL = 0.4; slowNeed = 2·hw + 2·style.narrowSpare (always,
   the non-holding envelope already counts the extra risk). Physical check: the oncoming body's near side at
   t = 0 (as squeezeHardRoom ~8435) to the road edge ≥ 2·hw + SQUEEZE_HARD_GAP 0.1. If room ≥ slowNeed − 0.4
   and the check passes: no stop; sticky st.narrowSlow = {id, gen} until the meeting has passed; cap
   v ≤ style.narrowSlowV = 8 m/s over the meeting range (the squeezeV path ~2835/~2883). Otherwise stop as now.
   Release a held stop at room ≥ slowNeed − 0.3 held for 0.5 s (hysteresis).
2. Hug the outer edge while slowing: VEH.narrowHug() also true when st.narrowSlow; line.lua ~935 hug on
   p.narrow samples within the oncoming car's stretch, inner bound clamped to the divider side
   (rhd: hi = min(hi, max(lo + LANE_MIN_W, dv − hw − LANE_DIV_MARGIN)), mirrored for right-hand traffic).
3. Break the room-0 self-lock: in narrowRoom (~9893) read p.blockEntry with the fit (blkFit = true, as for
   blockMargin) when own speed < ~2 m/s or narrowSlow / a squeeze is active.
4. Keep the squeeze across a pick switch (~8062, ~8052): keep sq and narrowPassId while sq's car is unpassed
   and stood for > 0, even if the live meeting moves to a car queued behind it.

## Tests likely affected
Fix 1: test_vown_meet5e.lua ~563/575 ("Q53 … tolerates 0.1 m"), scenarios B ~225, B-still ~302, C ~311,
D ~349; test_vown_meet10.lua (1) ~195, (1x) ~260, (3) ~352. Fix 4: test_vown_meet10.lua ~386, ~919;
test_vown_meet5e.lua ~1459, ~1607, ~1682. Fix 3: test_vown_lane.lua ~730-767 (~767 "the way in's block: 0").
Fix 2: test_line_lane.lua ~171 and NIN users ~16; test_meet.lua ~18; test_line_track.lua ~1183.
An old test may change ONLY where its outcome now matches the intended behaviour (slow pass instead of a
stop when the body physically fits); keep tests where the body does not fit (they must still stop/wait).
Explain every changed assertion in the report.

## New tests (fake car, as in test_vown_meet10.lua)
(a) 5.8 m road, oncoming car at d +1.45 width 2.04 standing or slow: own passes at ≤ 8 m/s without a stop and
without contact; own stays within ~0.3 m of its outer edge through the meeting. (b) The same with the oncoming
car cutting in to d +0.95 (still physically fits): slow pass. (c) Physically not fitting (near side 0.6 m into
own lane on a 5.8 m road): stop/wait as today. (d) Standoff where own stopped at d −0.1 with the room
physically there: it moves out and passes (no room-0 relock). (e) A queued second oncoming car does not drop the
squeeze of the first.

## Rules
Tests only via `tools/run_lua_tests.sh [-j 6] [files]`; never luajit directly; never `pkill -f`. Run the
affected files, then the whole suite (`-j 6`, ~10 min; currently 2352+ passed, 0 failed). Do not commit. No
docs/version changes. Budget ~80 tool calls; if more is clearly needed, stop and report what is left.
Report ≤ 50 lines: changes per fix (file:line), new tests, changed old tests and why, suite TOTAL.
