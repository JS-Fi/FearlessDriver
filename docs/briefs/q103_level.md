# q103 — one driving level (30–150 %) instead of limit cap and aggression

Status: plan ready, 7.12.2026 (Codex critique read in, 8 findings). **No code before the next pass model is trained from the
0.4.21 drives**, so the model's own gain is seen first. Numbers are starting values, tuned in game.

## Goal (the owner's decisions, 7.12.)
One setting, 30–150 % in 10 % steps, default 100 %.
- **100 %** = the learned Fearless: drives at the limit it has learned and avoids hitting obstacles and traffic.
- **30 %** = goes with the traffic and never overtakes a moving car. Not a fixed low top speed. It still goes round a standing
  car or an obstacle when there is room. Between 30 and 100 % it gets steadily quicker and bolder.
- **Above 100 %** = takes risks on purpose, tries to exceed its limits and learns from it, which raises what 100 % can do.

## Today
- `aggression` (0.3–1.0): only the game's AI. `cap` (0.5–1.0): only the own AI's grip share; not traffic.
- Experiments (`st.explore`, p = 0.2: pass sight scale k 0.5–0.85, meeting room up to 0.4 m less) come only with data mode.

## Design
`common/fearless/level.lua` (new, pure): `level.of(L)` → one parameter table; no other module compares L itself.
**L = 100 gives exactly today's driving with data mode off** (pinned by a test). `st.cap` stays 1.0 at every level: it also feeds
the evader, the obstacle reach and the pass prediction (vown 513, 2313, 4056, 7060), so it is not the calm setting.

### Below 100 %: comfort limits on top of today's drive
Applied only when the ordinary drive's speed profile is built. Guard, obstacle reach, evader, braking and an accepted pass (its
prediction and its execution) keep the 100 % numbers.

| What | 30 % | 50 % | 70 % | 90 % | 100 % |
|---|---|---|---|---|---|
| Speed ceiling = road pace x | 1.0 | 1.15 | 1.4 | 2.0 | none |
| Bend grip share (after prior and surface minimum, grip.minLimit) | 0.40 | 0.55 | 0.72 | 0.90 | 1.0 |
| Acceleration request share | 0.4 | 0.55 | 0.7 | 0.9 | 1.0 |
| Headway, s | 1.8 | 1.3 | 0.9 | 0.6 | 0.5 |
| Extra sight for a NEW pass, x | no passes | 1.6 | 1.3 | 1.1 | 1.0 |

- **Road pace** = the higher of the road's speed limit and the traffic's: the median speed of moving tracked cars over the last
  60 s; 80 km/h when neither is known. The speed limit (GE edge `speedLimit`, m/s) is not in the window today: phase A first checks
  what Earth gives, then sends it with the window.
- Braking is not softened by a grip share (0.25 would mean ~1.4 m/s^2 and late hard stops).
- The acceleration share limits the positive request, not `aAccel` (the pedal sum's divisor, control.lua 254: less gives MORE throttle).
- The extra sight applies only to choosing and accepting a pass, never to the re-checks of an accepted one; the model's release
  (`pmK`) and `plainFirst` are off below 100 %.
- Side gaps and meeting room do not grow: a calm driver slows down, it does not stop where 100 % fits.
- No new limit search below 100 % (`searching`, `probeOk`). Ordinary grip observations stay: they are true at any level.

### Above 100 %: experiments tied to one decision or one bend
| What | 110 % | 130 % | 150 % |
|---|---|---|---|
| Share of leads, meetings and bends with an experiment (p) | 0.2 (today's data mode) | 0.4 | 0.6 |
| Pass: soft sight margins scaled by k from | 0.50–0.85 | 0.40–0.78 | 0.30–0.70 |
| Bend: lateral grip asked over the learned value | +2 % | +6 % | +10 % |

- The hard minimum sight (`boldMin`, from the braking ability) is never scaled below 0.5, today's boldest experiment.
- Never relaxed: a tracked oncoming car's reservation, the body widths, the obstacle stop, braking points.
- The percentage is a scale of risk, not of physics: +10 % lateral grip is already over the edge in most bends.
- **A deliberate overshoot must not make 100 % slower.** The extra lives only in the drive plan, marked from its start. A lateral loss
  while the extra was really asked is used for car control, the log and the experiment's own pause, and is dropped before
  `GRIP.apply` (a late `slide_lost` too): capping est at the onset is not enough (loss lowers ok, cuts est 20 %, halves the
  search step). A clean bend raises ok / est through today's `steady` path; no speculative search raise in the same bend.
  A loss at or under the 100 % request is learned as today.

### Data mode becomes "auto recovery"
Restart after a stop, repair and teleport after a crash, new destinations. It no longer turns experiments on: the level does.
The pass model's learning mode = L > 100, learned mode = L <= 100.

### Changing the level while driving: one update
Run's headway (`st.traffic.style`, not only `st.style`), profile marked dirty, pass candidates not yet accepted dropped, experiments
drawn again, line bounds rebuilt by the anchored update when `searching` changes. An accepted pass keeps its level to its end.

### Menu, keys, settings, log
- Radial menu `Level - / + (100%)` for both drivers; limit cap and aggression entries go away. The aggression +/- actions keep their
  ids (bindings survive) and change the level.
- Game AI: 30 % → 0.3, 100 % → 0.6 (today's default), 150 % → 1.0, linear between.
- settings.json `level`. From an old file: 110 when data mode was on, else 100 * cap (own AI) or the game AI's inverse, rounded to 10.
- `level` in the run start, on change, in `dec` rows and with the accepted pass. Dataset column. Training: AI rows with a level under 100
  are left out; rows without a level (0.4.21 and older) are kept; hand shadow rows are level 100; a level change cuts the wait chain.

## Phases (each its own commit, ~40–60 calls)
A. level.lua, menu, keys, settings, log, game AI; road pace; the calm side's ceiling, bends, acceleration, headway; level change.
B. Calm passes; the model's modes; data mode split; dataset column and training.
C. Above 100 %: experiments by level, bend overshoot and its learning rule. Codex review before the PC.

## Definition of Done
L = 100 equals today (pinned run) · 30 % follows a 60 km/h car without a pass and goes round a parked one · emergency braking and
evasion at 30 % equal 100 % · a level change during an accepted pass does not change it · a slide from an overshoot leaves the grip
profile unchanged, a clean one raises it · full Lua suite and Python green · README, CHANGELOG, acceptance tests.

## Acceptance test (owner)
Same car and road, 5 min each. 30 %: goes with the traffic, no overtakes. 60 %: calm, passes only with plenty of room. 100 %: as now.
120 %: visibly on the edge, now and then a slide or a tight pass.

## Phase 3 (calm side) done — 13.12.2026
Done (level < 100, ordinary drive only; `VEH.calmOf` in vown, pure helpers in `common/fearless/level.lua`):
- Speed ceiling = road pace x table factor, as `vMax` of the profile (plan limit name "level"). Road pace = the traffic's median
  (a 1 Hz sample of the median speed of moving, non-parked tracked cars, kept 60 s: `level.paceAdd` / `roadPace`), 80 km/h when
  there is none. **The speed limit is not in the GE window yet** (no window field added in this task), so `roadPace(buf, limit)`
  is called with limit nil; phase A's "send the limit with the window" is still open.
- Bend grip share and acceleration share scale `dirLimit` (lat / accel) inside `rebuildProfile` after the prior and the surface
  minimum; braking is untouched, `aAccel` of the pedal sum untouched. Both are `x 1` at 100 % (exact no-op).
- Headway: `VEH.followT` and the lead step's style (`VEH.calmStyle`, a cached copy of the traffic style) take the level's headway as
  a minimum (`headway`, `followT`). `guard.FOLLOW_T_MAX` 1.2 -> 2.0 so 1.8 s fits (no style asks over 1.2, 100 % unchanged).
- Not applied when: a pass is live (`st.pass` not done), the pass's wish profile (`g.race`), a profiling move, an evasion is
  active; guard, obstacle reach, braking and the evader read the 100 % numbers. A level change marks the profile dirty.
- Tests: `test_level` (pace/median/ceiling helpers; 30 % follows a 16.7 m/s lead at its speed with ~1.8 s; 30 % alone holds 80 km/h;
  100 % with a lead is frame-identical with and without the level; a hard lead stop: no contact at 30 %, same stop capability as
  100 %), `test_guard` (followGap clamp).
Codex review fixes (13.12.2026):
- The grip share scales the bend speed only: the friction ellipse (braking / acceleration capability in a bend) gets the real
  lateral limit (`latR`; `aLatEllipse` in both `SP.profile` calls of `rebuildProfile`), so braking in a bend equals 100 %.
- The calm headway is the comfort target's only: `leadStop` (the protective stop point, `ego.followT`) gets the base style and
  `VEH.followT(base, true)`; `VEH.calmLv(g)` is nil also during an active evasion, a profiling move or `g.race`, as `calmOf`.
- Road pace is sampled at 1 Hz from the car's step (`VEH.paceStep`), not from the profile build; `level.roadPace(buf, limit, now)`
  drops samples older than 60 s even with no new sample (an empty road falls back to 80 km/h); the plan is marked dirty when the
  ceiling moves by more than `VEH.PACE_DIRTY` (0.5 m/s) from the one it was built with.
Not done (phase B or later): calm passes / extra sight (`sightX`), the pass model's modes, data mode split, dataset column and
training; the speed limit from the window; "no new limit search below 100 %" (`searching`, `probeOk`) was not touched; a ceiling
for the evasion / pass profiles is deliberately absent.

## Phase B (calm passes) done — 13.12.2026 (the Lua driving side only)
Done (level < 100; `VEH.passCalm`, `VEH.passSightScale(plan, committed)` in vown):
- Extra sight for a NEW pass: `LV.of(L).sightX` (50 % 1.6, 70 % 1.3, 90 % 1.1, linear between) is the sight scale on the need
  for choosing, holding and accepting a new pass (`passSightScale(plan)`: the sight hold, `passClean`, the acceptance's `R.by`, the
  start's log). The re-checks of an accepted pass (`passStep`'s committed sight rounds, their grace and abort log) call
  `passSightScale(plan, true)` and keep the plan's own (100 %) scale. The scale is > 1, so `VEH.passSightOk` applies its
  "shortening" checks (hard minimum, divider, sight ray) and `plainFirst` only to a scale < 1.
- 30 and 40 % (`passes` false): `VEH.passRound` takes no pass of a moving lead (class "lead"): no plan, no probe, no log row; it is
  followed (a standing car is gone round as before).
- The model's release is off below 100 %: `VEH.passModel` returns the rules' choice untouched (no `pmK`, so no `plainFirst`);
  data mode's experiments are above 100 anyway. L = 100 takes exactly today's path (`passCalm` false).
- A level change during an accepted pass already waits for its end (`st.levelPend`, `VEH.setLevel`), so the pass keeps its level.
- Tests (`test_level`): the scale per level / committed / plainFirst, 100 % start record equal with and without a level in the
  run start, 50 / 70 / 90 % pass a free road, 30 / 40 % follow a 60 km/h car with no pass logged, a level change during a live
  pass.
Left: data mode split ("auto recovery"), the pass model's learning / learned mode by level, the dataset column and training
(Python, rows under 100 left out); the speed limit in the window; "no new limit search below 100 %" (`searching`, `probeOk`).

### Phase B review fixes (Codex review, 13.12.2026)
- 30 / 40 % group pass: `VEH.passNoMoving()` (= `passCalm` and not `LV.passes`); `VEH.passRound` runs the plan through
  `VEH.passStillOnly(plan, tracks)`: the plan, or the first of its gap-return fallbacks (`plan.alts`) whose passed cars all
  stand (v < STILL_V, or class stopped / parked as `fearless/pass` `still()`), else no plan (skip reason "moving", unwanted
  as "standing"). A standing car with a moving one 18 m ahead is gone round alone or not at all.
- 30 / 40 % lane change: `VEH.lanePickEgo` hands `ego.calm`; `fearless/lanepick` `step` drops a "through" / "gain" change while
  the own lane's lead moves (v >= STILL_V) and sets `P.clear` false so the guard follows the lead (no skipped braking). A standing
  lead, a lane end ("lanes") and the change under way are as before.
- Side choice: `VEH.nearClear` asks the level's scaled need (`need * passSightScale`, below 100 % only) so the near-side
  option is evaluated when the oncoming lane would be refused for the extra sight. Unchanged at 100 % and at 30 / 40 %.
- Tests (`test_level`): plan filter unit, 30 / 40 % standing + moving car (no pass takes 2 cars, the moving car stays ahead),
  one-way two-lane road with a 5 m/s car 70 m ahead (30 / 40 %: no lane change, 100 % changes), a standing car is still gone
  round by a lane change at 30 %, `nearClear` per level (70 / 90 / 100 / 30 %).
