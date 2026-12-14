# Changelog

Semantic versioning; newest first. Development versions are marked with their in-game test status.

## 0.4.39 — 2026-12-14 (alpha, not yet tested in game)

- q165b: smoother lane changes. While a lane change eases in, the change of steering per frame is limited (lateral jerk 6 m/s³ at 100 %, scaled with the driving level), measured from what the car was already doing; a freshly chosen lane line is held for a moment instead of flipping to the full-width line and back. Urgent moves (evasion, guard, close oncoming car) stay quick.
- q156n: when an oncoming car blocks both the way on and the way back during a pass, the car leaves the oncoming lane by whichever way ends earlier (on ahead or back behind the passed car) instead of braking to a stop out there.
- q156o: the way back behind the passed car is taken when it is out of the oncoming lane before the meeting, even at a low exit speed, and no swerve to the outer side starts while the car is returning from a pass.

## 0.4.38 — 2026-12-14 (alpha, not yet tested in game)

- q164c/q164d: no throttle/brake pumping behind a slow or standing car. Once the car has been freed to follow a lead it stays freed while a wanted pass is blocked, the held comfort gate applies only above 3 m/s, and there is no held comfort target when creeping or standing.
- q164d: a pass no longer stops in the oncoming lane. When an oncoming car refuses the way on past every passed car, the car returns into its start lane (also the rear-only return when the car to go round is oncoming); the guard waits only while the way on still beats the meeting.
- q164d: in a blind bend the car does not start a pass it would have to abort: the bold sight share is required at the moment of crossing the centre line.
- q166: no lane change into the lane of a car that is just ahead and being closed up on.
- q167: a slow crossing car turning out of the corridor is no stopping lead, so the car does not stop for it (also when the stop was already held).

## 0.4.37 — 2026-12-13 (alpha, not yet tested in game)

- q160: the steering ignores the rear axle's slip angle below 6 m/s, so the wheel no longer wobbles at crawl speed (stopping at a junction).
- q159: a confirmed obstacle that briefly drops out of the scan keeps its stop for 2.5 s instead of the car speeding up toward it. Review fixes: a farther obstacle coming into view does not erase the nearer one's stop, and a car standing at such a stop is not parked; it drives on when the stop ends.
- q158: a slow car drifting into the own lane counts as the lead, so the car brakes for it.
- q162: above 100 % driving level the car corners faster (grip share up to 1.15 at 150 %, about 7 % faster); the experiment share at 110 / 130 / 150 % is 0.5 / 0.7 / 0.85.
- q161: no pedal pumping when meeting an oncoming car on a narrow road (hysteresis on the meeting step).
- q163: overtaking boldness scales with the driving level from 30 to 150 % (sight needed, a bold floor, the near-side strip, how long a learned model's hold lasts); the following distance is unchanged.
- q165: every non-urgent lane change limits its curvature, and the sharpness scales with the driving level, so lane changes are smoother. Review fix: an aborted pass's way back stays immediate.

## 0.4.36 — 2026-12-13 (alpha, not yet tested in game)

- q155: the encounter summary logs near-miss surrogates (min gap, min time to reach the lead, hardest braking, min oncoming time).
- q134c: escalation level 3 crawls over a low static obstacle (<= 0.5 m) at 3 m/s when nothing else frees a 30 s standstill.
- q137b: three crash knobs (evade margin, squeeze gap, lead confirmation) learn in shadow from `knob_sample` events: logged and tuned, not applied yet.
- q137c: the learner's encounter cost takes a continuous near-miss severity from the q155 surrogates instead of a yes/no near flag (dataset builder 17).
- q103 calm side: below 100 % driving level the car keeps to the road pace (traffic median, 80 km/h without traffic) times the level factor, softer bends and acceleration, a longer comfort headway; braking, guard, evader and an accepted pass keep the 100 % numbers. Passes below 100 % ask for more sight (50 % 1.6x, 70 % 1.3x, 90 % 1.1x) and 30-40 % never overtake a moving car (also no group pass or lane change past one); a standing car is still gone round. Level 100 drives as before.
- q132b: after a lost pass the car returns at once behind the passed car when the speed-match way back would be too late for the oncoming car; an encounter keeps the arm of its first plan.
- q132c: on the way back behind a moving lead with an oncoming car near, the late slow cap no longer treats that lead as a standing car, and the return starts before braking would take the car under the lead's speed, so it leaves the oncoming lane at the lead's pace.

## 0.4.35 — 2026-12-13 (alpha, not yet tested in game)

- After a long wait behind a standing car, the third escalation step now lets a shoulder pass's corners go up to 1.0 m beyond the shoulder allowance (q156; the second step allows 0.4 m). In the 0.4.33 drive the car stood 60 s behind a queue on a narrow road although its corners were only 0.12 m over the second step's allowance. The ground probe still decides whether the shoulder is drivable.
- A yield to a slow crossing car (under 3 m/s) holds for 1 s when the car briefly drops out of the predicted conflict zone (q157). Before, the yield was released for one round, and when the car came back the stop no longer fitted, so the car drove on and crashed into it (0.4.33 drive). Crossing stops also move onto a new driving path when the path is rebuilt.

## 0.4.34 — 2026-12-13 (alpha, not yet tested in game)

- The length of a long pass is drawn only among the lengths that fit (q151). Before, the draw picked a length blindly and fell back to 10 m silently in most cases (25 of 27); now it draws only when more than one length fits, and the row records why a draw did not happen (`void` `no_fit` / `lost`) and why the pass was not free (`freeWhy`).
- An oncoming car far enough away keeps a pass free (q151, `passOncFar`): the car must still be short of the own car when the longer line ends, timed from the pass's own speed profile, plus 3 s. A track older than 0.3 s, with an unreliable speed or heading, or a car beside the own car counts as not far; a car fully behind is skipped. This also applies in rule driving, for bolder passes.

## 0.4.33 — 2026-12-13 (alpha, not yet tested in game)

- The oncoming swerve is on by default (q140 A). When an oncoming car is too close laterally, the line moves aside within the lane before the bodies meet: a steeper bound slope, the guard envelope in the free side's pad, and a speed cap only where the shift would not fit. Review fixes: the side the car moves to is checked for traffic, also while the swerve is held; the cap distance is computed per speed; the margin only grows.
- A car whose reported speed is not matched by its position (frozen, yet reporting 10–13 m/s) is treated as standing (q143), so the corner wait no longer holds forever. Review fix: an observation gap restarts the window without dropping a stall.
- The route is kept on a backwards reset (q146, log event `route_keep`).
- The k gate counts draws by bin: k >= 0.625 is upper (q148).
- A side-flip draw that cannot happen on its first round is redrawn as the k knob, and the row records why (`voidWhy`) (q153).
- The learn report shows calibration: Brier score, reliability bins and ECE (q154). Report only; nothing in driving changes.
- The experiment share is higher at levels above 100 % (q150): 0.4 / 0.6 / 0.7 at 110 / 130 / 150 % (was 0.25 / 0.4 / 0.6).

## 0.4.32 — 2026-12-13 (alpha, not yet tested in game)

- No more brake chatter for a steady wide oncoming car (q142). A wide car keeping its own lane, with its body up to 0.3 m over the centre line, made the guard sweep its full uncertainty box and brake, release and brake again (one log: 69 brakes, near-stops from 12 m/s, with 0.46 m between the bodies). Such a car now gets the narrow lane-keeping envelope when it is settled, freshly seen, moving 2–16 m/s, not braking hard, calm sideways for 3 s with no gap in the observations, not drifting towards us at all, and its predicted body keeps 0.35 m to ours. Anything else keeps the full envelope. The oncoming swerve (q140 A) is in the code but switched off (`VEH.SWERVE_ON = false`).
- A pass of two cars can drop into the gap between them when an oncoming car appears (q141). The slot return was refused when its front was short under a reaction delay; the pass is the car's own decision, so a return refused only on the front is judged again with braking from this frame and taken if that fits, instead of staying alongside in the oncoming lane.

## 0.4.31 — 2026-12-13 (alpha, not yet tested in game)

- Data mode keeps the route after a backward reset (q144). Before, a reset that moved the car back picked a random destination 400–4000 m ahead, which replaced the owner's long Earth route; once that goal was reached, Earth planned again from wherever the car was, sometimes the long way round (one log: 67 km to the goal became 90 km). Now the route is left as it is when the car is still on it, and only the original goal is set again when the reset dropped the route. A random destination remains the last resort. A log event `route_keep` (kept / goal / fallback) records each case.

## 0.4.30 — 2026-12-13 (alpha, not yet tested in game)

- The standstill escalation (0.4.29) now keeps its clock while the car stands (q140). In the first 0.4.29 drive the clock restarted whenever the overtake planner and the parked-car check handed the standing car between them, or the check briefly looked at a car further ahead. So the first step came after about 22 s instead of 10, and the second step was lost again. The clock now belongs to the own car: it ends when the own car moves, when the car it waits behind moves or drives off, or on a recovery.
- A `crash_knobs` log event at the start of each run records the main crash-related settings (gaps, delays, margins, waits) for the later learning of those settings (q137). Logging only, no change in driving.

## 0.4.29 — 2026-12-12 (alpha, driven once in game 2026-12-13)

- Standstill escalation behind a standing car (q134b). When the car has waited behind a standing car for the usual wait plus 8 s, it may pass an obstacle it was already avoiding with the tighter squeeze margin and squeeze speed, or on that obstacle's other side if that side was measured clear and the line stays on the own half of the road. After the wait plus 15 s a shoulder pass may use up to 0.4 m more of the shoulder, where the ground probe still finds level ground. Everything resets as soon as either car moves. A log event `evade_escalate` marks each step.
- Not yet: crawling over a low obstacle after a longer wait. The sensors cannot yet tell an obstacle's height, so this waits for a height measurement.

## 0.4.28 — 2026-12-12 (alpha, not yet tested in game)

- A car standing across the lane (q134), e.g. after a crash and turned sideways, is now passed like a parked car once it has stood still for the usual wait. Before, it fit neither the "same way" nor the "facing" rule, and the own car waited behind it for good. A car the crossing logic is yielding to at a junction is left to the crossing wait.

## 0.4.27 — 2026-12-12 (alpha, not yet tested in game)

- Wide multi-lane roads (q135): where the map gives the road's lane counts, the line's half-width cap follows them (lanes x 3.6 m / 2 + 0.4 m, at least the old 6 m, at most 9 m) instead of a fixed 6 m. On a 2+2 road (half-width 7.6 m) the car can use its whole own side. Outside passes the oncoming side of a two-way road keeps the old 6 m cap, so the car does not drift into oncoming lanes; passes use the wider room on both sides as before. Without lane counts nothing changes.

## 0.4.26 — 2026-12-12 (alpha, not yet tested in game)

- Gravel and dirt grip learning (q138): the lateral grip estimate can now rise from evidence, not only from steady driving at the plan's limit. A lateral slide the own AI recovers from raises the estimate toward 90 % of the acceleration it held just before the slide (the median over the last 0.25 s, so a one-frame spike counts for nothing), at most 20 % per bend. A lost slide still cuts it as before; a slide born in a bend overshoot raises nothing. Before, on gravel the plan stayed at about 35–40 % of the grip all night because nothing ever showed it more.
- ABS on loose ground (q138): with the car's own ABS working while the own AI brakes on gravel or dirt, a clean ABS episode (no slip, countersteer or yaw sign, one surface throughout) is learned as the braking the tyres gave instead of cutting the brake estimate by 20 %. Cars without ABS, the game AI and paved roads keep the old handling.
- Learning after a drive (q139): the wait estimate's mean correction is kept only when it improves the cross-validated error (it had doubled the predicted waits); a crash comparison with no crashes in the held-out drives is inconclusive instead of rejecting the candidate; a candidate whose crash head is a constant (too few crashes to fit) never replaces a fitted one; the current model is remembered between runs. The report names the wait metric (log-scale squared error) and shows mean predicted and actual waits.

## 0.4.25 — 2026-12-12 (alpha, not yet tested in game)

- One driving level, 30–150 % in 10 % steps (default 100 %), replaces the limit cap and the aggression setting: radial menu *Level − / +* for both drivers, the old aggression key actions keep their ids and change the level, settings.json `level` (an old file becomes 110 when data mode was on; else with the game AI as its driver the level its aggression stands for (0.3 = 30 %, 0.6 = 100 %, 1.0 = 150 %); else a limit cap below 100 % becomes that level, else 100). Changeable while driving. The game AI's aggression follows the level (30 % = 0.3, 100 % = 0.6, 150 % = 1.0).
- The experiments (pass sight scales, side flips, meeting draws) now come from the level, not from data mode: above 100 % the share of leads with an experiment is 0.25 at 110 % (exactly the old data mode), 0.4 at 130 % and 0.6 at 150 %, with the pass sight scales lowered further as the level rises. At 100 % and below there are none. The hard minimum sight is never scaled. Data mode keeps the auto recovery only.
- Changing the level while driving draws the experiments again for candidates not yet accepted; an accepted pass keeps its level to its end.
- Logs: `level` in the run start (`ai_start_sent`, `passnet`), a `level` event on change (GE) and `level_apply` (the car), and `level` on `dec` / `dec_out` rows; the dataset gets a `level` column (builder version 16).
Levels below 100 % still drive as 100 % (the calm side is not wired yet).
- Bend overshoot above 100 %: at 110 / 130 / 150 % a drawn share of bends (the level's experiment share) plans its bend speed with 2 / 6 / 10 % more lateral grip than learned. Only the bend speed is raised; braking, acceleration, the obstacle stop and the traffic guard keep the learned limits. A lateral loss that starts in such a bend (also a slide told later) and the steady samples of its recovery are not learned, so a deliberate overshoot never makes 100 % slower; a clean overshoot bend raises the grip estimate as any clean bend does. After a loss the bend experiments pause for 30 s. No grip search runs in an overshoot bend. A level change down ends a running overshoot; each bend gets its own draw. Log: `bend_over` events (start / end with clean or loss, late_loss), `learn_obs` rows with `skip = "bend_over"`.
- Near-side passes on a flat grass, gravel or dirt shoulder: the game's material lookup now also measures a shoulder of grass / gravel / dirt beside the road (GRASS, GRASS2, DIRT, DIRT_DUSTY, GRAVEL; not mud, sand, rock, ice or snow) up to 3 m beyond the road's given width, and the edge survey checks it is flat (a ditch, step, kerb, wall or pole ends it). Only the near-side pass planner uses that room, with the shoulder's lower lateral grip; the normal driving line is unchanged. Before, the pass planner saw only 1 m beyond the road and refused every shoulder pass the owner drove as "narrow".
- Log: near-side pass skips (`pass` phase "skip", side "near") now carry the room numbers (e, eP, need, uCar, hw, wide, fR, mx, sx, rn); the GE `mats` event counts shoulder points.
- Fix (q133a): a far car that traffic just respawned no longer triggers a full stop as the car ahead before about 0.3 s of samples confirm its speed and heading (the "phantom brakes" on long straights); a car really on the road ahead still brakes the car at once.

## 0.4.24 — 2026-12-11 (alpha, not yet tested in game)

- The car being passed no longer causes a guard brake while the own car moves out behind it on a committed pass line, as long as it holds its lane and does not brake hard. Before, two such brakes cost a pass 8 m/s of its surplus at 50 m/s; the pass could then not finish before an oncoming car and the car slowed to walking pace in the oncoming lane (the owner's drive of 11.12., a near miss at 0.9 s). A drift toward the pass line, or the own car off its line toward the passed car, still brakes as before.

## 0.4.23 — 2026-12-11 (alpha, not yet tested in game)

- The pass model now learns the whole overtake step by step, starting with which side (the oncoming lane "far" or the near-side shoulder "near") and how boldly to start (sight scale k). Later openings (reserve margin at the return, lateral gap, run time) are planned; the learned file can open them once the code supports them.
- Learning after a drive: `tools/learn_after_drive.sh` (`--dry-run` makes no PC contact) processes closed logs only, builds the dataset, trains a candidate, and writes a report in `data/learn/reports/` plus one line in `data/learn/learn_after_drive.log`. Exit 0 = changed, 10 = unchanged, other = error.
- Champion and challenger: a new model never drives in learned mode (data mode off) until it has won. A candidate that passes an offline check becomes the challenger; in data mode the model's leads go 50/50 to champion and challenger. Promotion needs, from per-encounter summaries: lower mean seconds lost per encounter (time behind + 30 per crash + 5 per near miss + 3 per abort) with probability at least 0.8, a crash share not higher by more than 0.03 (90 % upper bound), at least 150 encounters per arm and at least 3 sessions. A challenger that is clearly worse, or still undecided after 8 sessions, is dropped.
- Only the learned file reaches the PC automatically: `tools/deploy_learned.sh FILE | --rollback` checks the file with the PC's own Lua loader, refuses if the PC's file is not the one last deployed or fetched, writes atomically, reads it back, and restores the previous file on failure. Code syncs (`tools/sync_mod.sh`) no longer overwrite the learned file `lua/common/fearless/passnet_weights.lua` on the PC (it is installed only when the PC has none).
- Learned file format 2: `{format = 2, champ, chall, open}`. Format 1 (a single model, as in 0.4.21/0.4.22) still loads as a lone champion. A file the car refuses means driving by the rules; the reason is in the `passnet` log event, which now also shows `chall` and `format`.
- Fix: the hard minimum sight of a bold pass and the check for crossing a divider are never scaled down by the boldness k, on every path (rules, model, experiment). Before, data mode's sight-scale draw also lowered the hard minimum.
- Data mode experiments: in data mode, 25 % of leads (was 20 %) try one option off its default: the other side (only where both sides' plans hold; otherwise the experiment is void and logged as such), or k 0.8 / 0.6. 10 % drive by the rules alone; the rest by the model. The flipped side is kept for the rest of that car's pass attempts. The old continuous sight-scale draw is gone.
- A model of feature version 3 (trained once at least 40 experiment encounters exist for each opening-1 value) chooses the side and k itself among the options whose hard checks hold, and keeps its chosen side for that car. With today's model (feature version 1/2) the car drives as in 0.4.22. Today's model gives no verdict on near-side or lane passes, because it was trained on oncoming passes only.
- Logs: `dec` rows add `x.mode`, `arm` (champ / chall / rule / draw), `mid` (model id), `opt` (side, k, tail, gapS, runT, src, p, knob, void) and `cand` (the sides whose plans held). `dec_out` adds `side`, `gapS_min`, `tail_pred`, `dv0`, `dvDec`. A new `enc` event summarises each encounter with a slower car (arm, option, time behind, starts, aborts, crash, near miss, how it ended). The dataset drops whole decision episodes inside known fault windows (for example the pass-line probe that ran out of time at motorway speed before 0.4.22) and reports how many.
- Review fixes: a pass for which the model chose a side stays tied to that car's track; a locked far side that can no longer start is chosen afresh; a run-stopping crash is counted in the encounter.

## 0.4.22 — 2026-12-11 (alpha, not yet tested in game)

- Overtaking at motorway speed: the ground check of a pass line now gets more rays the faster the car goes (above 30 m/s), so the line is ready in about 0.3 s instead of 1.5–2 s. Before, the car covered 60–170 m while it waited, the line went stale and the pass was given up; at 86 m/s a car the game had placed 197 m ahead was hit. In the simulation, a car met at 80 m/s 200 m ahead is now passed starting 163 m behind it (before: 32 m, after braking from 80 to 31 m/s).
- The car being passed no longer causes a short needless brake when the pass goes by it at about 0.5 m: once the own car is beside it, its sideways uncertainty grows as slowly as an oncoming car's that holds its lane, as long as it does not drift. While the own car is still behind it, the guard keeps its full margin.

## 0.4.21 — 2026-12-08 (alpha, partly tested in game: not yet the near-side pass, the junction fix, less needless braking and backing up behind a standing car)

- A trained pass model helps decide when to overtake. It weighs crash, near miss and unfinished pass against the time spent behind a slower car. It can start a pass with less sight than the soft margins ask, or hold one for about 6 s at most; the hard minimum sight, the oncoming-car check and the way back stay in the rules.
- Two modes: with data mode off the car drives as the model has learned; with data mode on it also experiments, and drives a share of passes by the rules alone for comparison.
- `python3 -m brain.learn` trains the model from the logs (Python only, no extra packages).
- A committed pass on a free road is finished when the car being passed speeds up a little, and a briefly unclear car no longer ends it.
- Data mode recovers the car after a hard crash: the game's own crash brake is no longer taken for the owner's handbrake.
- Data mode repairs a car that was wrecked after its run ended, and one that refuses to start (off the road), instead of giving up. A driver error in an evasion is fixed.
- An overtake on a road with no oncoming car is finished even when the passed car speeds up a lot: its line is planned 35 m longer, and the car returns to its lane as soon as it is clear.
- Sharp turns: the car measures its real full-lock turning radius once (a short steering sweep at its first standing start). Stopped at a turn its route says is too tight, it fits its own arc, checks the ground and obstacles under it and crawls round at 2.5 m/s instead of giving up. A kerb beside the car no longer counts as one under the wheels.
- Data mode tries three ways at narrow meetings (the rules, no stop, no slowing), as long as the cars fit, and logs the time lost and real hits for later training.
- The pass model can use the car's acceleration, braking and grip on the current surface once enough new drives are logged.
- Motorways are known as one-way roads: lanes were read from one end of the map's road links only, so a one-way road driven the right way looked like a two-way road of unknown lanes. The car now passes in the next lane there without waiting for oncoming sight.
- On BeamNG.Earth the car stays on its road when the local GPS line cuts across country or jumps to the road beside: it follows Earth's full route, centred on the paved surface, or keeps its last route for up to 8 s. A new destination is taken at once.
- A car without ABS learns how well it really brakes (kept in its profile) instead of always planning with a weak value.
- Data mode varies how much longer an overtake may run (10, 35 or 60 m) when the passed car speeds up, and logs the outcome.
- Motorway lanes: on a road with several lanes its own way the car picks its lane 8 s ahead and goes by slower cars without lifting. The outer shoulder counts as one more lane when it is clear; the median side and the other carriageway never do.
- It follows much closer, about 0.5 s behind the car ahead (at least 5 m), and can start a pass from there. A conflict more than 3 s away with the passed car no longer aborts a pass.
- Two-way roads: only a main crossing ahead stops a pass into the oncoming lane, not every side road.
- A car without ABS follows closer too, and learns its braking from short brake pulses.
- The car keeps its speed up to a slower car it means to pass, on two-way roads and in motorway lanes, and brakes only at the last point where it still fits.
- A pass goes on when the passed car speeds up: the return moves further on instead of the car braking back into the queue, as long as no oncoming car or short sight stands against it.
- A start that does not move the car (uphill on dirt in 2nd) drops to 1st, and the car remembers it. Behind a standing car with no oncoming car seen for 4 s it goes with less sight.
- Less needless braking: a traffic car the game has just moved ahead of us (its speed reads 0 or the wrong way for up to a second) counts as driving on; a pass of a queue goes on past the whole queue; after a pass the car keeps its speed for the next one and back into its lane.
- Too close behind a standing car to pull out, it backs up 3-5 m and plans again, unless the lane beside is taken.
- Passing on the near side over the shoulder: when the oncoming lane is not clearly free and the surveyed shoulder is wide and long enough, the car goes by at speed on that side with about 0.5 m between the cars. Unknown ground never counts as room. In the simulation only so far.
- Motorway junctions: a short narrow stretch in the map's data between two wide ones (a ramp's edge) no longer makes the car slow down or jump sideways.
- Training: hitting a car that suddenly turns round in the road counts for little, and the owner's own passes carry the car's acceleration, grip and braking where the log has them.

## 0.4.20 — 2026-12-06 (alpha, not yet tested in game)

- Cambered roads: a bend on a road with a side slope is read on its real height difference, so the car no longer brakes for a false "bend" on a sloped straight and reads bends correctly on cambered roads.
- Data mode picks its next target ahead of the car and swaps a route that would start backwards.
- The overtakes report recognises left-hand traffic.
- Bolder passing: a committed pass's return is no longer aborted at once by a respawned or freshly seen same-direction car (0.65 s grace), nor by a car ahead of the gap's front car in the return lane; a bold group pass wins over a gap pass when no oncoming car is tracked.
- Narrow meetings: when the oncoming car physically fits, the car drives past slowly (about 8 m/s) at the road's edge instead of stopping dead; the slow pass lasts until the oncoming car is fully past; a squeeze past a standing car survives the pick moving to a car queued behind it and keeps its low speed cap; a car queued behind that does not fit still gets a stop.
- Data mode exploration: in about one case in five, data mode tries a bolder pass (needs less sight) or a tighter narrow meeting, logged per decision (new `explore` column, dataset builder version 7) so the neural-network dataset covers bolder choices. Normal driving is unchanged.

## 0.4.19 — 2026-12-06 (alpha, not yet tested in game)

- Data-collection mode: a new key "Fearless Driver: data-collection mode on/off" (unbound by default, saved setting, default off) keeps the own AI driving unattended. After a stop it starts again; a car that is stuck for 60 s, parks three times at the same place or gets damaged is repaired at a free road point of its own earlier driving at least 30 m back and drives on to a new random destination (at most 6 recoveries in 10 min, then the mode gives up). The AI key or the owner taking over cancels any pending restart. Recoveries are logged as `data_recover`, and the dataset drops decisions whose outcome overlaps a recovery.
- Narrow-road standoff: on a narrow road between walls the car squeezes past on the hard road bound, keeps waiting for a parked facing car, and otherwise reverses (at most 40 m) to a wider spot; the reverse gets time for its distance and checks the whole body.
- Full steering lock beyond the grip caps the speed, and the throttle is cut while the car is in the air (airborne is judged from the total wheel load).
- Overtaking: a pass with no way left to choose holds the plan's end speed instead of accelerating; a pass plan's small growth is learned so the same pass is not refused again and again; a pass waits while the lead brakes, aborts on lead drift only when the exit closes, and a return conflict with a same-direction car is logged as `return_car`. A standing lead that starts moving opens the comfortable entry again.
- Sharp turns are judged by the road's own arc across both legs, a refused probe is retried before parking, and the full-width line holds through a wide arc.
- Slow acceleration on fast roads (seen in Italy): the speed loop unwinds a negative integrator while the car lags the planned acceleration, and acceleration is planned from at least 0.35 of the grip; the log carries the loop's I term and command.

## 0.4.18 — 2026-12-06 (alpha, not yet tested in game)

- Sharp blind turn on an empty road: the car keeps the accepted full-width arc and takes the turn slowly instead of switching to a lane line it cannot drive; a refused entry ("sharp turn does not fit") retries from standing or backs up a little (at most twice) before it parks; the lane hold ends once the oncoming car has passed.
- Overtaking with less hesitation: a rebuilt driving window no longer throws away a prepared pass, and a started pass goes back only for an urgent oncoming car or an exit that is closing (lead drift alone no longer sends it back); every return logs its trigger.
- Learning data: two new keys, "Fearless Driver: mark moment good" and "... bad" (unbound by default), log a `mark` that the dataset links to the ~20 s before it; the shadow log records the owner's own meetings (`w_meet`, dataset source `hand_meet`); the dataset's train/val split is stratified per source.
- Measurements: `cost` rows count frames over 8/16/33 ms per section and log the worst frame's context (sections, situation tag); the drive section is split into sub-sections. New report `python3 -m brain.acceptance.episodes` lists stops and slowdowns with their cause and time lost.

## 0.4.17 — 2026-12-05 (alpha, partly tested in game: the sharp-turn stop, pass hesitation and narrow-road standoffs came from its test)

- No more waiting behind a standing car that pokes into the own lane beside a full oncoming queue: the car creeps past inside its own lane, trying a wider line on the right when the first is blocked; a blocked evasion logs the nearest scan hit.
- Standoff on a narrow dirt road: a standing or crawling car starts its sidestep from where it stands, and level, clear ground beside a narrow dirt road counts as room (the swept body is still probed for kerbs, ditches and posts).
- No false loss-of-control stop in a slow hairpin: a late lane switch that would jump the aim more than 1 m brakes on the current line instead, and a heading error caused by our own line change does not count.
- Recovery: after a loss-of-control stop the car drives on when it stands on the road facing the right way (at most twice a minute, logged as `recover`); off-road, crash, damage and the AI-off key still end the run.

## 0.4.16 — 2026-12-05 (alpha, partly tested in game: the stops below came from its test)

- Per-frame cost profiling: `cost` log rows every 10 s from the GE and vehicle Lua VMs (frame time, fps, per-section ms, log volume); report `python3 -m brain.acceptance.cost`.
- Gentler pass return: a calm return limits its curvature request like the lane entry when the oncoming lane is clear or the meeting is at least 3 s away; urgent returns stay immediate.

## 0.4.15 — 2026-12-05 (development version, not yet tested in game)

- The Earth route gets an identifier: the log records `route` rows, and the lap report `python3 -m brain.acceptance.laps data/pc/logs` groups laps by route (time, progress, best and median over the shared distance).
- Lane changes are logged as `maneuver` rows (moving into the lane, starting a pass, return, evasion, peak lateral acceleration), and `python3 -m brain.acceptance.maneuvers data/pc/logs` lists the 10 sharpest.
- The coordinate system shift (`rebase`) preserves the traffic clock, so passes continue after the shift.
- A full-road-width line is used only when the clear view is enough to return to the own lane at driving speed; when entering the lane, the meeting is measured from the car's current lateral position.
- The speed cap for meeting a fast car relaxes between a hull gap of 0.6 and 0.8 m, is placed at the meeting point matching the cap's speed, and loosens only after the wider gap has held. The tolerance of the narrow-spot stop is 0.1 m.
- Grazing the shoulder during a pass or an evasion waits before the `off_road` stop, so a loose surface no longer stops the car over a few centimetres.
- A dead end at an intersection tries reversing again once both cars have stood still for about 6 s, at most three times per car.
- Moving to the own lane because of an oncoming car is gentler when the meeting is at least 3 s away: the steering curvature is limited (in simulation the peak lateral acceleration 4.2 → 2.8 m/s² at 60 fps). The outward and return movement of a pass is not yet softened.

## 0.4.14 — 2026-12-05 (development version, not yet tested in game)

- Earth 1.11.0 (API 1.13) has been checked for compatibility. [API notes, section 11c](docs/api-notes.md#11c-beamngearth-1110-beta-2026-12-04-api-113-tarkistettu-2026-12-05).
- The weather log records a `wx` event at the start of the log, at the start of every AI run, and when rain, snow, temperature or weather code changes. `on = 0` means the weather is off. The experimental Winter setting cannot be read through the API. The training data gets `wx_*` columns (`c47db0b`).
- Shifting Earth's coordinate origin (`rebase`, a coordinate jump of about 15 km) no longer ends the AI run with the reason `off_road`. The car brakes without steering for a moment until the route window arrives in the new coordinate system. The game engine (GE) side sends a new window immediately on the shift notice and logs a `rebase` event. The bug was found in Junker's run on 5 Dec on a dirt road (log `_095313`, fix `828e7f8`).
- The own manual-gearbox control opens the clutch when slowing to a stop, when waiting still with the handbrake on, or when revs fall toward idle. This leaves more margin in hard braking when the wheels lock without ABS. When braking to a stop the gear does not shift up, and the car starts moving again in first gear. The stall fallback remains the last resort. Junker stalled twice in the run on 5 Dec (`6e2973f`, `ad024bc`).

## 0.4.13 — 2026-12-05 (development version, not yet tested in game)

- The closed corridor of a narrow road is measured from the real space: from the road edge (hard limit) to the nearest side of the oncoming car. Previously the centre limit closed the corridor by calculation (0.23 m on a 3.8 m road) and the car stopped needlessly from 37 m/s for 5.6 s.
- The tracking p95 window: stop, pass and return frames are not logged, old samples expire (window + 1 s), and a return ends only after the car has stayed within 0.5 s of the line (previously the value froze for 70 s of standing, and on a 7.6 m road there was a stop from 35 m/s).
- Truly closed gaps (kerb, island kerb between the car and the oncoming car) still stop the car; verified by Codex review over three rounds.
- A car respawned with the same identifier is no longer marked as crossing (generation).
- The price of hanging behind: 2 s free, then 0.5 s/s per continuous stretch; `brain.acceptance.score` shows the raw figure and the price.
- `brain.acceptance.meets` flags a needless stop (`needless_stop`): decision stop/slow, v_min < 5 m/s, no contact, and gap ≥ 0.8 m or the meeting fitted.
- Decision log for the neural network: pass and meeting decisions are logged as `dec` rows (features, binding limit, action) and the outcome of passes as a `dec_out` row with the same identifier; does not change driving.
- Dataset builder `python3 -m brain.dataset <logs> --out data/learn`: logs → training rows (AI decisions, shadow manual passes), session/car split, manifest.

## 0.4.12 — 2026-12-04 (development version, not yet tested in game)

- Meeting in the lane: the hull gap is measured from the driving route, with no fall back to the `narrowMeet` fallback cap (12 m/s); in the test about 30 m/s (previously 11 m/s). Meeting on the edge strip of a truly narrow road (own hull more than 0.5 m over the edge, `MEET_STRIP_OVER`) stays at 12 m/s.
- The drive-safety guard's release for a standing nose-to-nose car is tied to the live meeting and the car's generation (previously ~3 s of lingering persistence, inherited again by a respawned car; finding from Codex review).
- Self-tuning (c): the GE classifies `meet_sample`/`stand_sample` into the tuning store and sends the values in the start command (fixed for the duration of the run). `stand_wait_s` (1–6 s) and `standoff_s` (0.8–5 s) are in use; `meet_free_gap` only in shadow (`k_fgap_t`).
- Only runs of the own AI tune; an interruption of the queue is counted only after the cycle has started; the safety layers do not tune.
- Report `brain.acceptance.tune`; reset from the menu with "Forget tuning".

## 0.4.11 — 2026-12-04 (development version, not yet tested in game)

- Meeting on a wide two-lane road: the corridor opens within the hard limit and the edge-probing limit, and the car meets at speed (previously a needless stop "room 0", 133 → 55 km/h on a 7.6 m road). A truly narrow road stops as before.
- Return of a pass into a gap: the braking of the car ahead is included in the speed target of the return gap, so the car brakes earlier (previously a 1.9 m gap). Boldness does not change.
- Starting passes gets faster: the measured decision time carries over from one leader to another, and the first preparation is no longer rejected almost always ("rebuild").
- Learning: the shadow log of 4 Dec (22 manual passes, 41 meetings) was analysed.
- Self-tuning plan: `docs/self-tune-plan.md`.

## 0.4.10 — 2026-12-04 (development version, not yet tested in game)

- Stopped queue: in bold mode a standing queue is passed or circumvented after 3 s (including cars queuing at an intersection); the safety limits for oncoming and crossing traffic remain.
- Narrow road: the meeting is driven in the road's own space, with no needless stop ("room 0").
- The nose-to-nose situation is resolved: both have stood still for ~2 s → a slow pass past the own edge or reversing (0.4.4).
- Obstacle: a confirmed obstacle stops the car for certain; accelerating toward the obstacle after an evasion has been rejected is prevented.
- A sharp turn is planned as soon as traffic is visible; the car waits where needed at a spot from which a wide arc succeeds. The wide arc of the lane state and L3b (cutting the intersection corner) are off (`TURN_LANE_WIDE`, `L3B_CUT`).
- The parking message gives the reason ("sharp turn does not fit …", "stopped (<reason>)"); "arrived" only when at the destination.
- L2b learning: new log samples `stand_sample`, `meet_sample`, `turn_sample`, `obstacle_sample`; meeting report `brain.acceptance.meets`.
- Codex reviews: every package, with fix rounds; L3b and the lane-state wide arc were left out because of critical findings.

## 0.4.9 — 2026-12-04 (development version, not yet tested in game)

- L1 metrics: raw run figures from the log (`brain.acceptance.score`): time, average speed, slides and the time lost to them, spins, near misses (`near_n`), time spent in the opposite lane (`opp_s`, new log `opp`).
- The full-throttle acceleration curve is stored in the car's profile (learned while driving, "forget car" resets it).
- L4a bend shadow log `bend` and report `brain.acceptance.bends`; does not change driving.
- L3a road width: on an empty road the line may widen by up to about 3 m beyond the given width, only onto the same terrain material as the road (the game proves it) and onto probed flat ground; no bridges, no mesh, and not in lane state.
- L3a: a hit in the widened area or a pole in the lane is marked and the line narrows; if the rebuild fails, the car brakes and moves to the centre line (`edge_unclear`). The new `mats` log reports the load of the material lookup.
- Tests: Lua 2108/0, Python 84/84. L3a received Codex's critical review and 4 fix rounds.

## 0.4.8 — 2026-11-30 (development version, not yet tested in game)

- After a failed pass the car returns immediately behind the car being passed; a car left in the opposite lane returns to its own lane when it is clear and waits for a fast car coming from behind (29 Nov 23:15 the car was left standing in the opposite lane in front of an oncoming car).
- Passing more readily: the acceleration estimate does not extrapolate from the launch acceleration alone, but the real power of a weak car is still taken into account.
- The first zero speed of a respawning car is not a standing car; a really stopped car is taken into account according to the own braking ability.
- No needless full braking when a slow car comes into view far away: braking of about 4 m/s² to the following gap (29 Nov 23:15:12 full braking for about 2 s).
- On a road without lanes, the return of a bold pass to the own lane; no full braking because of the car ahead after returning between cars.
- The return from the opposite lane predicts the own speed behind the car ahead (no free acceleration); the longer the car stands, the harder braking it assumes from the car behind (3 → 8 m/s², reaction 0.5 s: the game AI slows readily; for a car coming at 140 km/h, after 8 s of standing a gap of about 100 m is enough, previously about 125 m; the reaction of a car noticed only during the escape is computed from the observation, and from a stop the car continues after two free observations), and the return is checked again all the way to the centre line: if a fast car appears from behind, the car stops immediately before the centre line and continues when it has passed.
- If the car ahead brakes while the car brakes behind it, braking tightens smoothly and there is no full braking (in test drives the leader brakes at 2–4 m/s²: peak braking 9.2–9.8 → 6.0–6.7 m/s²).
- Review fixes: a hard return does not drive into an oncoming car on the lane boundary, and a car that reappears does not inherit the old exception.
- A bold pass allows 160 m of reduced visibility (was 100 m; passing a standing car or a queue keeps 40 m) according to the owner's clean shadow passes (30 Nov); the reason for a visibility hold (`boldWhy`) is logged and the hold is repeated in the log at 2 s intervals.
- Handing over the steering at speed no longer narrows the lane in meetings; when blocked in the middle of a pass, the car returns to the gap when the gap behind grows and does not stay in the opposite lane, also when the car ahead of the gap is close (the gap estimate counts the car's own hard braking).
- Visibility probing continues between cars: at high speed, consecutive passes do not wait for the measurement (30 Nov shadow run 46–86 m/s).
- The ground check of the passing line follows a hilly road: crests and dips no longer prevent a pass (the road height is measured from the line every 10 m; a ditch or a step still prevents it); on a two-lane road a pass does not move to the target lane in front of a faster car coming from behind with a gap under 0.5 s; before a hill crest a bold pass can start already before the crest when the measured visibility is enough for the bold pass.
- A pass no longer aborts when the car being passed accelerates from a crawl (the prediction takes its acceleration into account up to the speed of the platoon; 30 Nov 15:56:20); the next pass of the same car does not inherit old probing reservations (they are reset when the pass starts and ends), and when the reservation of a long decision is already at its maximum, the measured shortfall is added to the next probing so the rebuild does not stall.
- The visibility limit of a bold pass according to the owner's clean passes (30 Nov): the minimum visibility is 1.6 s at the current speed (no longer the stopping distance from top speed; weak grip or a downhill lengthens it, on sand about 2.4 s), and the visibility requirement of a long pass (platoon, small speed difference) is at most 10 % of the need; of his clean passes held for visibility, 8/9 on asphalt and 4/7 on sand are now accepted (previously 0).
- Shadow-run pass analysis: a pass no longer originated from a reset or from a car on another road, the crossing time is measured from the own car's crossing of the centre line, the nearest oncoming car is really the nearest, and crashes, passes on the right and passes of a standing car are marked as their own categories (the summary counts clean passes and the AI's attempts among them).
- On a dirt road a pass is driven in a racing-driver style: the plan of the pass and the pass itself use about 0.8 × the surface grip on a loose surface (the owner's clean gravel passes 30 Nov: lateral acceleration about 0.9 × grip), not the 0.7 × cautious estimate, so a slower car is passed and no longer trailed; a pass is driven in a racing style on asphalt too, at about 0.7 × the surface grip (the owner's clean asphalt passes 30 Nov: braking 0.65–0.71 × grip), so gravel never plans faster bends than asphalt; the pass entries of the log (`horizon`, `gain`) record the reach of the own desired speed and the minimum speed (`trkD`, `trkV`, `trkMin`, `trkMinD`).
- The narrow-road stop does not fire in a lane the car fits into with the road's own space past an oncoming car, even if the extra edge margin would close the lane (30 Nov 18:50:09 3.2 m lane, on sand 18:57:46–50).
- Review fixes: when some tyres are on sand and some on asphalt, the racing-style grip of a pass is computed per surface before choosing the minimum, so the limiting asphalt stays the limit (the sand boost no longer raises braking above the asphalt limit); the fit check of the narrow-road stop reads the road's own space only in a lane closed by the edge margin, not one closed by a kerb or another hard limit (the hard limit keeps the stop).
- After giving up a pass, the return behind a moving car ahead no longer brakes to a crawl in the opposite lane when no oncoming car is near: the return speed stays at the speed of the car ahead (30 Nov 18:50:01–07 the car braked in the opposite lane 22 → 12 m/s).
- The return of a standing-car pass from the opposite lane to the own lane creeps along the arc the car actually drives (the steering turns more sharply at crawl speed than the planned line), so stopping for a car that unexpectedly appears from behind ends before the centre line.

## 0.4.7 — 2026-11-29 (development version, game-tested 29 Nov)

- Bold passing at the owner's level: smaller margins, a pass reach of 600 m and full throttle for the whole pass until the car returns to its own lane.
- Shoulder on probed ground: on a narrow road the passing line may go on flat, checked ground up to about 0.5 m beyond the road edge; a ditch or a kerb is not entered.
- Group passing of a platoon comes first; returning between cars is the fallback when the platoon is long, an oncoming car approaches or the passing line is not clean.
- No needless stops in an open lane: in a free lane an oncoming car does not stop the car, and the vehicle guard does not brake fully without cause.
- Intersections and bends are cut in good time; the wait for a closed bend is done outside the cross roads, and a side road joining at an angle is taken into account correctly.
- Sand learning: slides are classified as controlled and uncontrolled, acceleration is measured per surface class and confidence grows faster; the menu shows confirmed limits per surface class.

## 0.4.6 — 2026-11-29 (development version, not yet tested in game)

- Bolder driving according to the owner's feedback: on a dirt road an oncoming car is met at speed along the own edge, and the narrow-road stop does not flicker between two oncoming cars.
- Bolder passing: the opposite lane is reserved for 1 s after the pass (was 2 s), a bold pass allows 100 m of reduced visibility (was 40 m) and a speed difference of 1 m/s is enough (was 2 m/s).
- A pass starts faster: a waiting pass is checked every cycle and the probed passing line is reused (delay about 1.1 s → 0.2–0.8 s); the start is confirmed with two cycles and the line is probed to the end in the background.
- The passing line leaves the same 0.35 m at the road edge as the fit check; a car far away on a side road does not prevent a bold pass, but one soon joining the road does.
- When the situation picture breaks, the car does not stay on the centre line next to the last observation of the car being passed.

## 0.4.5 — 2026-11-29 (development version, not yet tested in game)

- Bolder passing: starting is allowed even if the return stretch is not fully visible when no oncoming car has been seen (the lower limit is the own stopping distance); in a long platoon, returning between two cars when the gap is enough (at least 0.8 s behind).
- An electric car does not switch to the arcade gearbox needlessly; the start of an intersection route does not stop without cause; a roadside stop does not fire from a single narrow estimate; a sharp turn does not look like a slide.
- Sharp intersection (~110°): a wide turn onto the probed flat ground next to the road at about 4 m/s, or a controlled stop (`turn_room`) if the ground is not suitable.
- Marker of a traffic island's nose (Junker without ABS): evasion via a flat shoulder; learning of the braking estimate; stopping for an obstacle at 80 % of the braking estimate; a confirmed obstacle does not disappear from tracking; a short patch of ice does not lower the braking estimate for a long time.

## 0.4.4 — 2026-11-28 (development version, partly game-tested 28 Nov)

- On a narrow road an oncoming car is met first via the probed shoulder; if the shoulder is not suitable, the car stops once in good time and far away.
- Reversing as the last resort in a nose-to-nose situation: at most about 10 m and 1.5 m/s, only when the space behind has been verified empty.
- On a wide road an oncoming or respawning car no longer stops the car needlessly.
- A new bindable *shadow log* button records in manual driving what the own AI would see and decide about passes, without touching the steering.

## 0.4.3 — 2026-11-28 (development version, not yet fully tested in game)

- Narrow roads and kerbs:
  - A narrow kerbed street no longer stops the car: the driving line stays within the road's own space (width minus half the car, the kerb bounds the last point), and speed is limited by the side clearance: clearance 0.25 m → 3 m/s, 1.5 m → 53 m/s, linear in between (e.g. clearance 0.45 m → about 11 m/s). The log gets `passage_cap`, `plan.pcap`/`pgap`.
  - A bad edge (kerb, ditch, step) limits the side to the recorded spot; the face of a kerb is located with rays. A low kerb is not a step.
  - Mapping the road edge beyond the width: a kerb next to the road (e.g. a roundabout) widens the allowed space up to the face of the kerb, at most a metre per side. A flat shoulder does not widen the line (it may be sand or grass → grip), but only gives a speed limit for the clearance (at most the space + 1 m). A narrow road with a sand shoulder therefore no longer crawls at about 40 km/h, and `road edge unclear` does not fire from a legal line (the guard takes the sweep of the bend into account).
  - The lane state stays within the road's own space: widening for a meeting, the entry and the minimum lane width do not cross a kerb.
  - Width missing from the map (`hw_missing`): when the map anchoring of the route fails, the width for each point is looked up from the radius of the map road running alongside (at most radius + 1 m, direction within 20°, not another level). Bends no longer go slowly onto the centre line. The log gets `hw_near`.
- Meetings:
  - Like the game AI, the own car meets an oncoming car in its own lane without stopping; slowing is limited by the gap between the bodies and does not step (no more 1.01 m → no cap, 0.99 m → 43 km/h). On a 6.6 m road the car no longer slows to about 11 m/s at an oncoming car.
  - A stopped car on a narrow road is circumvented by squeezing past (side margin 0.25 m, at most 3 m/s) or via a flat shoulder, not waited for 121 s.
  - On a narrow road an oncoming car is met on the carriageway in the meeting zone: in reconstructions of the stops of 27 Nov three out of four do not stop (5.9 → no stop, 9.8–10.5 s → no stop), and on a 4.6 m road standing 3.5 → 1.8 s.
- Passing:
  - Bold passer on all roads: a pass starts as soon as the benefit is clear (on an empty road about 1.1 s after it becomes worthwhile), a side gap in all passes, divider wait 0.3 s (previously 1 s). The hard condition remains: the pass must fit before the oncoming car, and the car being passed must not be hit.
  - Passing succeeds without lane data: the old rule "road half-width at least 5 m" was removed, and the car passes when there is space on the passing side (on a 5.8 m road it starts after about 1 s, previously never).
  - The car's power is taken into account: the car learns its own full-throttle acceleration while driving and plans the pass with it; a strong car passes earlier, a weak one later. Learning is slow because only full throttle teaches.
  - Visibility trust: known traffic is trusted, and a car respawning out of sight is assumed to start from rest (the owner's choice 28 Nov, the bold model). When visibility is not enough for the whole pass (e.g. 330 m), a pass on an empty road starts after about 1 s (with the cautious model about 14 s). Unreliable respawn speeds (e.g. 26471 m/s) are filtered out.
  - A stopped queue (at most 8 cars) is passed as a single pass when the opposite lane is free and visible.
  - Safety during traffic-data disturbances: if the traffic data is more than 0.5 s old or incomplete (a car without a position, a game hitch), a pass or the circumvention of a parked car is not started and known traffic is not trusted. A started pass is aborted before the centre line and a circumvention before coming alongside a parked car, if stopping still fits; alongside or past the centre line the movement is carried to the end. A car whose speed reading was rejected or whose direction has not yet been measured prevents a pass until a valid reading is obtained.
  - A stopped car going the same direction is circumvented after 2 s instead of waiting, unless the car is completely boxed in; on a wide road the circumvention succeeds by passing on the left or right, whichever is free.
- Bends and intersections:
  - A sharp corner is driven as an arc: a corner over 45° is replaced by a fitted arc, so the normals of the driving line no longer pile up. In model cases the line's R min 5.3 → 10.0 m and 11.8 → 14.6 m, a 90° corner 6.3 → 8.5 m/s. The `lost_control` check looks at the path's own turning.
  - The branches of an intersection and a corner keep their own widths; no extra searching near a corner.
  - Tight bends faster: default grip 0.6 · μ·g for unconfirmed bins laterally at ≤ 20 m/s (fading out at 30 m/s), braking only into the bend (not on loose surfaces); R 30 peak 12.4 → 15.2 m/s, braking distance 70 → 40 m. A gentle highway does not change.
  - Window seams: the tail of a new route window is joined to the old route, so the car no longer brakes at the seam. Entering a roundabout: previously 20 → 5.5 m/s for no reason.
  - A slide on a road that did not require lateral grip (a straight or a gentle bend) no longer lowers the learned lateral grip; a power slide is recorded in the acceleration direction, so later launches ask for less throttle.
- Gears and pedals:
  - The manual and sequential gearbox shifts as needed like the automatic's shift map: a calm gear when load is not needed (not first gear behind slow traffic). Automatic and DCT cars are driven in the game's realistic D or S mode.
  - Synchro wear removed: a manual shift is done with the lever held so the synchro has time; the `shift` event gets the synchro wear (`sw`), plus `synchro_wear` and `gear_summary`.
  - Throttle and brake sawing removed when the car brakes toward the end of the window; low peaks are kept flat. On a rear-wheel-drive car the oscillation of a full-throttle launch (±11° on a straight) is damped.
- Car centre: driving and all lateral measures (kerbs, clearances, the pass gap) are computed from the centre of the car's body, not from the reference node (which on many cars is ~0.3 m to the side). The log gets `centre_lat` in the `geometry` event.
- Highway and radar: the radar no longer confirms the road itself or overpasses as an obstacle (wrong navZ, thin ground area, z 0 tails); previously about 10 needless brakings from 200 km/h in 5 min. The route height is corrected only at a step, not at a real crest.
- Game AI mode: "Route done" no longer ends the run before the GPS goal; when the game AI's route ends far from the goal, it gets the next route (a limited number of attempts).
- Driving line view: edge probe spheres half the size; shows the road edges, the lane, candidate lines and the limiter: the limiting car or obstacle highlighted with a short reason, every confirmed obstacle (within 100 m) as a small sphere on the ground.
- Other: fixes from the 0.4.2 game test included (Earth's GPS route is snapped to the map road network, the route height continues unbroken, the visibility need of a pass).

## 0.4.2 — 2026-11-25 (development version, not yet tested in game)

- The driving line does not jump: a short gap in the road width is filled from memory and from neighbours, a failed solution continues on the previous path, and loss of grip is not learned for 2 s after a path jump. The `path` event of the log gets the counts of route, points and widths.
- The pedals do not oscillate: a coasting band and brake hysteresis in speed control, the target speed of following smoothed (rises slowly, falls immediately). Safety gaps and emergency braking unchanged.
- Controlled slide and wheelspin on all surfaces: a rear slide of the own AI is classified as controlled (no effect on grip), costly (speed deficit over 5 % or angle at least 15° → loss) or runaway (angle 20°, growth 30°/s, line error over 1.5 m, long duration or a stop → a safety cut of at least 20 % immediately). The loose-surface TCS allows work slip of 0.8 + 0.2·v. With a dummy car on sand the second run 46.3 → 43.4 s, asphalt unchanged.
- Narrow meeting: a road without lane data is assumed to be two-way and the lane boundaries are computed from the middle; in a narrow meeting the own edge moves outward and the car slows to at most 8 m/s (`narrowMeet`). A stopped oncoming car is circumvented via the probed shoulder, and with a moving oncoming car the car drives at speed onto the ground-probed strip of shoulder if the terrain is flat and clear. Does not fit → a stop at the right edge.
- After circumventing a parked car the car no longer brakes into the opposite lane with a slowing cap that is not even enough (`lane_slow skip "across"`); at 25 fps an oncoming car was hit.
- The vehicle guard's own track no longer loops when the car stands a rounding error short of the end of its profile.

## 0.4.1 — 2026-11-24 (development version, not yet tested in game)

- Returning to the lane at high speed: the limits slide into the lane with a soft start, lateral acceleration at most LANE_ALAT 4 m/s², and the 1:15 angle no longer exists. At 45 m/s the speed drops 55 → 53 m/s (0.4.0: 55 → 22).
- Line solver: when the active set is cut off by the cap, the line is finalised with a projected Gauss–Seidel, so no individual sample spikes remain. The worst value of path_ms in tests fell 26 → 15 ms.
- Passing: if the car approaches the leader more than 3 m/s faster, a pass requires at least 1 s of driving time to the divider so that aborting before the divider succeeds (skip "divider" in the log).
- Parked car:
  - Stopping behind a parked car is done only when the body of the driving line really hits it. The hit is computed with the car's box along the path, and the sweep of the nose in a bend is taken into account.
  - The evasion probe is measured again when the window changes.
  - A line that takes the body into a parked car is rejected (reserve "blocked").
  - If a committed evasion gets stuck in its own parked group for 1 s, it is undone and tried again.
- Grip learning (found in the game test): a loss that began below half of the learned limit (a0 < 0.5 · est · mu · g) does not cut the learned grip. It only lowers confidence and does not cancel the bend search (`loss_low`). On a dirt road a false loss on a straight lowered grip 0.46 → 0.37.

## 0.4.0 — 2026-11-24 (development version, not yet tested in game)

- Traffic observations: the own AI tracks all cars from the game (also parked ones and ones behind a truck) and classifies them: leading, oncoming, crossing and parked; for each a prediction against the road centre line is computed.
- Following: the own AI keeps a safety gap to the car ahead according to the leader's stopping point. The vehicle guard brakes hard as the last resort if contact threatens.
- Lane state: traffic visible → own lane (into the lane before the meeting, or slowing), on an empty road the full width as in 0.3.6. Left-hand traffic is taken from the map's rules.
- Circumventing parked cars; slowing or waiting at an oncoming car. The lane of oncoming traffic is reserved for the duration of the circumvention.
- Passing: visibility is checked with rays also from the crest, the lane of oncoming traffic is reserved from departure to return, there are two return paths and the abort is locked so the decision does not oscillate. No passing in a blind bend or on a crest.
- Crossing cars: the own AI goes clearly before, brakes and goes behind, or evades; no right of way and no traffic rules.
- A run stopped because of a car (`TRAFFIC_WAIT`) does not park or end, but continues when the road clears.
- The driving line drawing shows tracked cars as boxes and the state of the pass.
- To the log: events `traffic`, `veh_guard`, `lane`, `pass` and `cross`. The own AI no longer refuses traffic and parked cars; profiling still refuses.

## 0.3.7 — 2026-11-24 (development version, not yet tested in game)

- Car profiling: the menu's *Profile car* measures the car's grip with test manoeuvres in an open, flat area before driving. The mod checks the space with rays (terrain and obstacles), drives the manoeuvres that fit (M1 steering, M2 acceleration–braking, M3 grip circles 20–150 m) and corrects and moves the car to the starting spot between them.
- The measured lateral grip, braking and steering calibration (G0, K) are stored in the car's profile with the source `profile`: the own AI drives a profiled car close to the limit right away (in 0.3.5 it started at 70 %). Stopping ability does not rise.
- Profiling is interrupted when the player takes control, the car moves from the checked starting spot, the car is reset, is damaged in two consecutive manoeuvres, gets stuck or leaves the area; results up to that point are kept. It refuses because of traffic, nearby cars, slope and too little space.
- The circle manoeuvre starts in a gear that is enough for the circle's limit speed (no shifting during the ramp).
- The menu's *Profile* state shows the latest profiling; during profiling the items are *Stop profiling* and *Stop AI*.
- The measured limit also lowers a previously learned, higher grip (like a slide in driving).
- To the log: events `profile_check`, `maneuver_start`, `maneuver_end`, `steer_check`, `return_request`, `return_done` and `profile_end`; `mv` in the sample.

## 0.3.6 — 2026-11-24 (development version, not yet tested in game)

- The own AI drives the full width of the road on an empty road: bends are straightened within the road edges (the line of least curvature, at most 6 m from the centre line). The menu gets *Line choice: full road / road centre*.
- More accurate line tracking: the steering takes the rear-end slide in a bend into account, and the tracking error decreases from about 0.5 m to about 0.1 m; the margin grows according to the error measured during the run.
- Verifying the road edge with rays (ditch, kerb, step, no ground) before the line widens; a different material under the wheels grows the margin; an unclear edge → the centre line to the end of the run (*"road edge unclear"*). The limit search also works in the bends of the full road line.
- Obstacles are constraints of the driving line: the line goes around the obstacle with the learned grip and without needless braking, consecutive obstacles are circumvented in the same solution, and the side of the circumvention is chosen according to driving time. The drivable path is checked before taking it into use (rejected solution → the previous path continues), and the circumvention is accepted only if stopping ability is enough; a stop only when the circumvention does not fit. The separate evasion manoeuvre of 0.3.3 was removed.
- Long obstacles (up to 40 m) are measured stepwise and circumvented if there is space alongside; a side without a limit is never passed.
- Gearbox fix: in the frame where a gear engages, the revs of the old gear are not read, so the overrev guard no longer shifts up needlessly.
- To the log: the `dev` and `track` fields of the `plan` sample; events `edge`, `line` and `line_summary`; `reasons`, `keep`, `last_resort`, `returned`, `len` and `steps` in `evade` events.

## 0.3.5 — 2026-11-23 (development version, not yet tested in game)

- The own AI learns the car's grip while driving: per car and per surface (asphalt, sand etc.), in bends, brakings and accelerations. The limit rises when the car holds and falls immediately after a slide; runs of the game AI teach only the measured ability.
- Bold limit search: in slow bends the limit rises in 10 % steps without waiting, and an early abort and recovery (throttle off, light brake) limit slides; slides can still occur.
- The profile is stored across game sessions (every 30 s and at the end of a run) in the folder `fearless/profiles/`; the steering calibration (G0, K) is kept as the starting value. Damage freezes learning.
- Stopping ability does not rise by learning but falls immediately if the brakes heat up or deceleration falls short; the radar and obstacle stopping use it.
- The own AI shifts gears in manual and sequential cars (realistic gearbox for the duration of the run, the game's auto clutch); no shifting in a hard bend or emergency braking; the starting gear is learned per surface (higher on sand). In an automatic car, an electric car and with the auto clutch off → arcade; a fault → arcade.
- The menu gets *Profile: …* (runs and kilometres; selecting shows the learned surfaces and confidence) and *Forget this car's learning*.
- The models of brake, driving resistance and sand slide are only measured and logged, they do not steer.
- To the log: new fields `surf`, `kl`, `c`, `probe`, `stopA`, `bte`, `gear`, `rpm`, `gmode` in the `plan` sample; events `learn`, `learn_skip`, `profile`, `stop_cap`, `shift`, `gear_mode`, `gear_fallback`, `tcs` and `pedal_model`; at the end of a run a summary (profile runs, km, learning events of the own AI).

## 0.3.4 — 2026-11-23 (development version, not yet tested in game)

- On straights the own AI drives the car's own top speed: the technical speed cap 70 → 150 m/s, and the engine, air drag, bends and braking distance limit it.
- Obstacle detection reaches up to 1.5 km ahead (previously 300 m) according to the emergency braking distance. The timing of confirmation is guaranteed: every point is checked often enough, and if the ray budget (200 frames each) is not enough, the reach and speed fall. If the radar fails, the own AI stops (*"Fearless Driver: obstacle scan failed, stopping"*).
- The route window is at most 2.6 km (previously 1.5 km); distant points are thinned so that the message to the car stays small. The car still stops before the end of the window if the mod's GE side goes silent.
- The steering looks further at high speed (up to 90 m) and learns the car's understeer in bends also at very small steering angles; the yaw-rate damping grows at 60–90 m/s.
- The noise of route points is smoothed also in the height direction, and the lateral smoothing no longer flattens real bends; noise no longer limits the speed on a straight to about 120 km/h.
- BeamNG.Earth: the game's route of about 1 km is extended with Earth's full GPS route, and the end of the local route is not the goal if the real destination is farther.
- To the log: in the `plan` sample `plan.lim` (what limits speed: curve, crest, window, reach, obstacle, vmax, end or none = engine), `plan.steer_k` and `plan.g0` (steering calibration), `path.route_source` and `path.far_m`; events `win_dump` (the points of every 20th window for studying noise) and `route_source` (the source and reason of the route: covered, goal, no_api, old_api, no_route, no_join, error); in the `scan` statistics the reach, revisit interval and the frames shortened by the budget.

## 0.3.3 — 2026-11-22 (development version, not yet tested in game)

- Grip fixes of the evening of 22 Nov (the owner's dirt-road test: the rear wheels spun and the rear end let go):
  - The own AI's traction control: when the driven wheels spin, the throttle eases (like the game's own AI). Works with the car's own traction control and without it.
  - Countersteer: when the rear starts to slide (rear-tyre lateral slip over 4°), the front wheels are turned according to the car's real direction of travel and the throttle eases; the car returns to its line.
  - A light bump no longer stops the run: a stop only in a clear crash (damage +15,000 in a second) or a hard impact (damage +1,000 and speed −8 m/s in half a second). Applies to the game AI too.
  - To the log sample `plan.tcs`, `plan.slide` and `plan.beta_r`.
- The own AI circumvents a short static obstacle on the road if there is room to pass: rays measure the free space next to the obstacle and the obstacle's length, and the terrain of the shoulder is checked before it is used. The car circumvents calmly (road before shoulder, smallest lateral shift) and returns to its line. If there is no room to pass or the obstacle is long, the car stops as in 0.3.2.
- The menu gets *Obstacle evasion: on/off* (own AI, from the next run, default on); the setting is saved.
- The driving line shows the evasion, and the log gets an `evade` event (probe, plan, start, done, reject, stop).
- Fix: the own AI no longer brakes for a "phantom bend" when the route points wobble within the road (the driving path is smoothed within a ±0.75 m corridor).

## 0.3.2 — 2026-11-22 (development version, not yet tested in game)

- With obstacle detection the own AI drives about 210 km/h (previously 160). An obstacle stops the car with emergency braking when a calm stop no longer fits.
- The obstacle scan reaches farther by the confirmation distance (also with the game AI).

## 0.3.1 — 2026-11-22 (development version, not yet tested in game)

- Own AI driver (default): drives the centre line of the GPS route with the game's friction estimate and at most 70 % of the grip limit. Speed slows for bends and crests and falls to zero at the end of the route window, so the car stops if the mod's GE side goes silent. The steering is calibrated at the start of the run, stopping does not engage the handbrake, and the brake does not lock the wheels without ABS. For the duration of the run the gearbox is in arcade mode like the game AI's, and the player's own gearbox mode (e.g. realistic) is restored on handover.
- The own AI stops in a controlled way if it loses control, drives off the road, crashes or some other AI takes the car. It refuses if traffic or parked cars are on.
- Driver choice: own AI or game AI (the driver of 0.2).
- Obstacle detection for both drivers: rays along the route, an obstacle is confirmed with two hits. The own AI stops about 5 m before the obstacle, the game AI switches to stopping ("obstacle on the road, stopping").
- A menu in the game's quick menu (new button *Fearless Driver: menu*): driver, limit cap or aggression, driving line display, obstacle detection, profile state. Settings are saved in the file `fearless/settings.json`.
- New fields in the log: the driver (`drv`), the route plan (`plan`) and the obstacle search (`scan`).
- Review fixes: the own AI hands over the car and releases the throttle if some other system requests the game AI's stop state; the player's gearbox mode is restored when a foreign AI that took the car is switched off; an error at the start of stopping returns the steering immediately; the own AI does not drive faster than the reach of obstacle detection; route tracking stays at the right level when the route passes over its earlier part on a bridge.

## 0.3.0 — 2026-11-22 (development version, game test in progress)

- New name Fearless Driver (also the internal identifiers: folders, extension names, the paths of logs and settings `fearless/`). The buttons are re-bound. The old `rajalla/config.json` is read as a fallback path.
- The diagnostic mode was removed.
- The log was lightened (~200 MB/h → under 60 MB/h): samples at 20 Hz, the route every 5th sample, 3 decimals, no events of traffic cars, no double released.
- Fixed: the game AI froze (throttle or brake stayed on) when the map's road network was rebuilt during a run (BeamNG.Earth). The route is now sent to the AI again after every map update (event `map_update`).
- Stuck guard: if the AI does not steer for 0.4 seconds, the route is requested again; if steering does not return within 1.2 seconds, the car is stopped ("AI lost its route, stopping"). If the AI does not steer even during the stop for 0.5 seconds, control is returned to the player.
- Reverse guard: if the car reverses over 4 m/s for over 1.5 seconds (in a run or during a stop), the AI is switched off and control is returned to the player ("AI was reversing - control returned to you").
- Crash guard: the AI is stopped if damage grows by at least 1000 units per second ("crash detected, stopping").

## 0.2.1 — 2026-11-22 (development version, retest in game OK)

- Fixed: the AI did not start ("release the controls first") when the handbrake had been released with the handbrake button after a reset or spawn.
- Fixed: a handover can no longer engage the handbrake at speed. If the AI did not get to drive, the handbrake returns to the state before the run.
- The detection of a fallback-path override reacts only to changed values, so a stale input value from the game does not trigger a false handover or release a parked car.

## 0.2.0 — 2026-11-22 (development version, acceptance test in game: items 1–10 OK)

- Bindable actions: AI on/off and aggressiveness +/− (default 0.6, range 0.3–1.0).
- The game's own AI drives the GPS route to the destination across the full road width and avoids other cars, with no speed cap. At the destination the car stops and the handbrake engages.
- Any steering or pedal movement by the player returns control immediately, and the player's gearbox mode is restored.
- The watchdog stops the car in a controlled way if the mod's GE side stops responding. Reset and reloads (Ctrl+L, Ctrl+R) are handled.
- All driving (player and AI) is logged to a JSONL file (`rajalla/logs/`).
- Optional brain link: the brain on another computer follows the run and prints a status line once a second, but does not steer. The address is in the file `rajalla/config.json`.
- The diagnostic mode (0.1.0) remains for Earth driving. It and an AI run are not active at the same time.

## 0.1.0 — 2026-11-21 (development version, not yet tested in game)

- Diagnostic mode: a UDP connection to the brain, the road graph, the GPS route, sensors, listening to the player's input and a separate steering test. Results to a JSON file.
- Brain skeleton: a UDP server that answers according to protocol v0, measures latency and saves logs.
