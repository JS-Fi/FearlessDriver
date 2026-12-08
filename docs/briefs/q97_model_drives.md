# q97 — the pass model decides (customer 7.12.: take it into use at once after the first training)

Builds on q96 (docs/briefs/q96_pass_model.md). Off until the weights table has `drive = true`; without it, or without a
weights file, every decision is exactly as before. vown.lua `VEH.passRound`, right after the sight hold is decided.

1. Per lead (id + generation), once: a draw from the run's rng; 20 % of leads ignore the model (`pm = "rule"`), so data
   on the rules' choice keeps coming. A lead with a data-mode explore policy ({k}) also ignores it.
2. Verdict from the same raw inputs as the `dec` row's x (v, vL, tPass, ids, hw, st.sightDist, need, needSpawn, gapMode),
   only for plans with mode "oncoming". No verdict -> the rules.
3. hold == "sight" and model go: the same check again with the existing sight scale k = VEH.PM_K = 0.6
   (`plan.explore = {k = , pm = 1}`, also used by the acceptance and the committed rounds, as explore's). Holds then ->
   no hold. All other checks stay: oncoming reservation, validate, way back, free track, picture, divider, the seen
   ray. A scaled sight is never applied to a plan the unscaled check accepts (it adds conditions).
4. No hold and model wait: hold "model", at most VEH.PM_HOLD_S = 6 s in total per lead, then the rules decide. Never
   for a standing lead, never after the pass is committed.
5. Log: `pm` ("go" | "wait" | "rule" | "spent") in the `dec` row. The dataset keeps it (new column, builder 9).
   Wait rows with why "model" are normal wait rows.
6. Exporter: `--drive` writes `drive = true` only if ready AND the cross-validated "go" starts have a higher done share and a
   lower realised cost than the "wait" starts; otherwise it says why and exports without it.

Tests: drive off = identical trace; go releases a sight hold only at scaled sight, not with an oncoming car in the way or a
blind crest before the divider; wait holds at most 6 s; standing lead; the 20 % draw; explore leads; both languages' loader.
Rules as in q96 (tests only via tools/run_lua_tests.sh, helpers into VEH.*, no commits, no HANDOFF/PROGRESS/README).

## Two modes (customer 7.12.: a learned mode drives within what it has learned, a learning mode tries its limits on purpose)
- **Learned** (data mode off): no draws, no experiments. Every lead follows the model (item 1 does not apply).
- **Learning** (data mode on, st.explore present): one draw per lead. `EXPLORE_P` (20 %) of leads are experiments as now
  (the sight scale k 0.5-0.85), a further 10 % follow the rules alone (`pm = "rule"`), the rest the model.
  An experiment at a limit: for an explore lead the model's "wait" does not hold the pass (`pm = "try"`), so the outcome
  of what the model would refuse is measured. The other checks (item 3) hold in both modes.
- The `passnet` run event says `mode = "learned" | "learning"` (only with drive on).

## Added by the senior after the implementation
- A go plan the rules accept also carries the scale (the acceptance asks more sight on the real line than the plan's check).
- The model shortens the soft margins only: the bold sight's hard minimum (reserve boldNeed) is never scaled for it.
- Tests never load the shipped weights (tests/lua/env.lua).
